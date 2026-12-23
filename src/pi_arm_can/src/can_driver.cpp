#include "pi_arm_can/can_driver.hpp"
#include "poll_schedule.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace pi_arm_can
{
namespace
{

bool hold_acknowledged(
  const MotorState & state, const std::chrono::steady_clock::time_point since,
  std::ostream * detail = nullptr)
{
  if (state.position_ack_update <= since) {
    if (detail) {*detail << "missing A4 hold ACK";}
  } else if (state.angle_update <= since) {
    if (detail) {*detail << "missing 0x92 angle feedback after A4";}
  } else if (state.status1_update <= since) {
    if (detail) {*detail << "missing 0x9A motor status after A4";}
  } else if (state.status2_update <= since) {
    if (detail) {*detail << "missing speed feedback after A4";}
  } else if (state.error_state != 0 || (state.motor_state != 0x00 && state.motor_state != 0x30)) {
    if (detail) {
      *detail << "motor state " << static_cast<unsigned>(state.motor_state)
              << ", error " << static_cast<unsigned>(state.error_state);
    }
  } else {
    return true;
  }
  return false;
}

bool hold_feedback_confirmed(
  const MotorState & state, const PositionCommand & target,
  const std::chrono::steady_clock::time_point since, std::ostream * detail = nullptr)
{
  constexpr double tolerance_deg = 0.1;
  constexpr std::size_t required_samples = 3;
  if (!hold_acknowledged(state, since, detail)) {return false;}
  if (state.protocol_speed_dps != 0 || state.stationary_samples < required_samples) {
    if (detail) {
      *detail << "protocol speed " << state.protocol_speed_dps << " deg/s, stationary samples "
              << state.stationary_samples << "/" << required_samples;
    }
  } else if (std::abs(state.protocol_angle_deg - target.protocol_angle_deg) > tolerance_deg) {
    if (detail) {
      *detail << std::fixed << std::setprecision(2) << "protocol angle " << state.protocol_angle_deg
              << " deg, target " << target.protocol_angle_deg << " deg, error "
              << std::abs(state.protocol_angle_deg - target.protocol_angle_deg)
              << " deg (limit " << tolerance_deg << " deg)";
    }
  } else {
    return true;
  }
  return false;
}

Opcode management_opcode(const ManagementOperation operation)
{
  switch (operation) {
    case ManagementOperation::NONE:
      break;
    case ManagementOperation::MOTOR_OFF:
      return Opcode::MOTOR_OFF;
    case ManagementOperation::MOTOR_RUN:
      return Opcode::MOTOR_RUN;
    case ManagementOperation::CLEAR_ERROR_FLAGS:
      return Opcode::CLEAR_ERROR_FLAGS;
    case ManagementOperation::MOTOR_REBOOT:
      return Opcode::MOTOR_REBOOT;
    case ManagementOperation::SET_CURRENT_POSITION_ZERO:
      return Opcode::SET_CURRENT_POSITION_ZERO;
  }
  throw std::invalid_argument("unknown management operation");
}

}  // namespace

const char * to_string(const DriverMode mode) noexcept
{
  switch (mode) {
    case DriverMode::OFFLINE: return "OFFLINE";
    case DriverMode::MONITORING: return "MONITORING";
    case DriverMode::CONTROL: return "CONTROL";
    case DriverMode::EXCLUSIVE_MANAGEMENT: return "EXCLUSIVE_MANAGEMENT";
    case DriverMode::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

const char * to_string(const ManagementOperation operation) noexcept
{
  switch (operation) {
    case ManagementOperation::NONE: return "NONE";
    case ManagementOperation::MOTOR_OFF: return "MOTOR_OFF";
    case ManagementOperation::MOTOR_RUN: return "MOTOR_RUN";
    case ManagementOperation::CLEAR_ERROR_FLAGS: return "CLEAR_ERROR_FLAGS";
    case ManagementOperation::MOTOR_REBOOT: return "MOTOR_REBOOT";
    case ManagementOperation::SET_CURRENT_POSITION_ZERO: return "SET_CURRENT_POSITION_ZERO";
  }
  return "UNKNOWN";
}

CanDriver::CanDriver(DriverConfig config)
: config_(std::move(config))
{
  if (config_.interface_name.empty() || config_.interface_name.size() >= 16U) {
    throw std::invalid_argument("SocketCAN interface name is empty or too long");
  }
  if (!std::all_of(
      config_.interface_name.begin(), config_.interface_name.end(),
      [](const unsigned char value) {
        return std::isalnum(value) != 0 || value == '_' || value == '-';
      }))
  {
    throw std::invalid_argument(
            "SocketCAN interface name may contain only letters, digits, '_' and '-'");
  }
  if (config_.motor_ids.empty()) {
    throw std::invalid_argument("at least one motor ID is required");
  }
  if (config_.state_poll_interval.count() <= 0 || config_.status1_poll_divider == 0U ||
    config_.max_pending_batches == 0U)
  {
    throw std::invalid_argument("polling and queue configuration values must be positive");
  }

  std::unordered_set<std::uint8_t> unique_ids;
  for (const auto id : config_.motor_ids) {
    if (id == 0U || kCanIdBase + id > 0x7FFU || !unique_ids.insert(id).second) {
      throw std::invalid_argument("motor IDs must be unique valid standard CAN IDs");
    }
    MotorState state;
    state.motor_id = id;
    states_.emplace(id, state);
  }
}

CanDriver::~CanDriver()
{
  stop();
}

void CanDriver::start()
{
  if (running_.load()) {
    return;
  }
  stop_requested_.store(false);
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_.clear();
  }

  const std::string lease_path = "/run/lock/pi_arm_can_" + config_.interface_name + ".lock";
  lease_fd_ = ::open(lease_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0660);
  if (lease_fd_ < 0) {
    throw std::runtime_error(
            "failed to open SocketCAN interface lease '" + lease_path + "': " +
            std::strerror(errno));
  }
  if (::flock(lease_fd_, LOCK_EX | LOCK_NB) < 0) {
    const std::string detail = std::strerror(errno);
    release_interface_lease();
    throw std::runtime_error(
            "SocketCAN interface '" + config_.interface_name +
            "' is already owned by another Pi Arm process: " + detail);
  }

  wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (wake_fd_ < 0) {
    const auto message = std::string("cannot create CAN wake event: ") + std::strerror(errno);
    release_interface_lease();
    throw std::runtime_error(message);
  }
  mode_.store(DriverMode::FAULT);
  running_.store(true);
  try {
    io_thread_ = std::thread(&CanDriver::io_loop, this);
  } catch (...) {
    stop();
    throw;
  }
}

void CanDriver::open_socket()
{
  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    throw std::runtime_error("failed to create SocketCAN socket: " + std::string(std::strerror(errno)));
  }

  try {
    // 发送最多等待 100 ms，使总线断开时 I/O 线程仍能处理心跳超时和进程退出。
    const struct timeval send_timeout {0, 100000};
    if (::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout)) < 0) {
      throw std::runtime_error("failed to configure bounded SocketCAN transmit timeout");
    }
    struct ifreq request {};
    std::strncpy(request.ifr_name, config_.interface_name.c_str(), IFNAMSIZ - 1U);
    if (::ioctl(fd, SIOCGIFINDEX, &request) < 0) {
      throw std::runtime_error(
              "SocketCAN interface '" + config_.interface_name + "' is unavailable: " +
              std::strerror(errno));
    }

    std::vector<struct can_filter> filters;
    filters.reserve(config_.motor_ids.size());
    for (const auto id : config_.motor_ids) {
      filters.push_back(can_filter{kCanIdBase + id, CAN_SFF_MASK});
    }
    if (::setsockopt(
        fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
        static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0)
    {
      throw std::runtime_error("failed to install SocketCAN filters: " + std::string(std::strerror(errno)));
    }

    struct sockaddr_can address {};
    address.can_family = AF_CAN;
    address.can_ifindex = request.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&address), sizeof(address)) < 0) {
      throw std::runtime_error("failed to bind SocketCAN socket: " + std::string(std::strerror(errno)));
    }
  } catch (...) {
    ::close(fd);
    throw;
  }

  socket_fd_ = fd;
}

void CanDriver::stop() noexcept
{
  std::vector<std::uint8_t> torque_ids;
  {
    std::lock_guard<std::mutex> lock(control_tx_mutex_);
    for (const auto & t : torque_stream_) {torque_ids.push_back(t.motor_id);}
  }
  if (!torque_ids.empty()) {stop_motors(torque_ids);}
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    stop_requested_.store(true);
    wake_io();
  }
  tx_cv_.notify_all();
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  if (wake_fd_ >= 0) {
    ::close(wake_fd_);
    wake_fd_ = -1;
  }
  release_interface_lease();
  discard_pending_batches();
  running_.store(false);
  mode_.store(DriverMode::OFFLINE);
  operation_.store(ManagementOperation::NONE);
}

void CanDriver::discard_pending_batches() noexcept
{
  std::deque<TxBatch> abandoned;
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    abandoned.swap(tx_queue_);
  }
  for (auto & batch : abandoned) {
    if (batch.completion) {
      try {batch.completion->set_value(false);} catch (...) {}
    }
  }
}

bool CanDriver::set_mode(const DriverMode requested)
{
  std::lock_guard<std::mutex> control_lock(control_tx_mutex_);
  if (requested == DriverMode::MONITORING && !torque_stream_.empty()) {
    if (motion_stop_status_.load() != MotionStopStatus::PENDING) {return false;}
    torque_stream_.clear();
  }
  if (requested == DriverMode::CONTROL &&
    (motion_stop_status_.load() == MotionStopStatus::PENDING ||
    motion_stop_status_.load() == MotionStopStatus::FAILED)) {return false;}
  const DriverMode current = mode_.load();
  if (requested == current) {
    if (requested == DriverMode::MONITORING) {
      discard_pending_control_batches();
    }
    return true;
  }
  if (!running_.load() || current == DriverMode::FAULT ||
    current == DriverMode::EXCLUSIVE_MANAGEMENT)
  {
    return false;
  }
  if (requested != DriverMode::MONITORING && requested != DriverMode::CONTROL) {
    return false;
  }
  if (config_.read_only && requested == DriverMode::CONTROL) {
    return false;
  }
  auto expected = current;
  if (!mode_.compare_exchange_strong(expected, requested)) {return false;}
  if (requested == DriverMode::MONITORING) {
    discard_pending_control_batches();
  }
  return true;
}

void CanDriver::discard_pending_control_batches() noexcept
{
  std::deque<TxBatch> discarded;
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    auto iterator = tx_queue_.begin();
    while (iterator != tx_queue_.end()) {
      if (iterator->requires_control) {
        discarded.push_back(std::move(*iterator));
        iterator = tx_queue_.erase(iterator);
      } else {
        ++iterator;
      }
    }
  }
  for (auto & batch : discarded) {
    if (batch.completion) {
      try {batch.completion->set_value(false);} catch (...) {}
    }
  }
}

std::string CanDriver::last_error() const
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  return last_error_;
}

bool CanDriver::validate_motor_id(const std::uint8_t motor_id) const noexcept
{
  return states_.find(motor_id) != states_.end();
}

void CanDriver::wake_io() noexcept
{
  // Called under tx_mutex_. A full nonblocking counter is already readable.
  if (wake_fd_ >= 0) {
    while (::eventfd_write(wake_fd_, 1) < 0 && errno == EINTR) {}
  }
}

bool CanDriver::enqueue_batch(TxBatch batch, const bool high_priority)
{
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!running_.load() || stop_requested_.load() || mode_.load() == DriverMode::FAULT ||
      batch.generation != connection_generation_.load() ||
      tx_queue_.size() >= config_.max_pending_batches) {
      return false;
    }
    if (high_priority) {
      tx_queue_.push_front(std::move(batch));
    } else {
      tx_queue_.push_back(std::move(batch));
    }
    if (tx_queue_.size() == 1U) {wake_io();}
  }
  return true;
}

bool CanDriver::enqueue_position_batch(
  const std::vector<PositionCommand> & commands, const std::uint64_t generation)
{
  if (motion_stop_status_.load() == MotionStopStatus::PENDING ||
    motion_stop_status_.load() == MotionStopStatus::FAILED) {return false;}
  std::lock_guard<std::mutex> control_lock(control_tx_mutex_);
  if (mode_.load() != DriverMode::CONTROL || !torque_stream_.empty() || commands.empty()) {
    return false;
  }
  TxBatch batch;
  batch.generation = generation;
  batch.requires_control = true;
  batch.frames.reserve(commands.size());
  try {
    for (const auto & command : commands) {
      if (!validate_motor_id(command.motor_id)) {
        return false;
      }
      batch.frames.push_back(
        make_position_command(
          command.motor_id, command.protocol_angle_deg, command.max_protocol_speed_dps));
    }
  } catch (const std::exception & error) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = error.what();
    return false;
  }
  return enqueue_batch(std::move(batch));
}

bool CanDriver::hold_positions(
  const std::vector<PositionCommand> & commands, const std::uint64_t generation, std::string & detail)
{
  // 示教退出和初次建立位置闭环沿用原有失败处理。操作员停止单独处理已应答的超时。
  const auto status = hold_for_stop(commands, generation, detail);
  if (status == HoldStatus::SETTLING_TIMEOUT) {
    std::vector<std::uint8_t> ids;
    for (const auto & command : commands) {ids.push_back(command.motor_id);}
    stop_motors(ids);
  }
  return status == HoldStatus::CONFIRMED;
}

HoldStatus CanDriver::hold_for_stop(
  const std::vector<PositionCommand> & commands, const std::uint64_t generation, std::string & detail)
{
  std::unique_lock<std::mutex> operation_lock(management_mutex_);
  detail.clear();
  if (config_.read_only || commands.empty()) {detail = "hold requires writable CAN and a target"; return HoldStatus::FAILED;}
  if (generation != connection_generation_.load()) {detail = "CAN connection changed before hold"; return HoldStatus::FAILED;}
  const auto stop_status = motion_stop_status();
  if (stop_status == MotionStopStatus::PENDING || stop_status == MotionStopStatus::FAILED) {
    detail = "previous motor stop is pending or unconfirmed";
    return HoldStatus::FAILED;
  }
  TxBatch batch;
  batch.generation = generation;
  batch.completion = std::make_shared<std::promise<bool>>();
  auto sent = batch.completion->get_future();
  for (const auto & command : commands) {
    if (!validate_motor_id(command.motor_id)) {
      detail = "unknown CAN ID " + std::to_string(command.motor_id);
      return HoldStatus::FAILED;
    }
    try {
      batch.frames.push_back(make_position_command(command.motor_id,
        command.protocol_angle_deg, command.max_protocol_speed_dps));
    } catch (const std::exception & error) {
      detail = "CAN " + std::to_string(command.motor_id) + ": " + error.what();
      return HoldStatus::FAILED;
    }
  }
  // 位置保持与管理操作串行执行，直接提交刚采集的位置目标。
  auto expected = DriverMode::MONITORING;
  if (!mode_.compare_exchange_strong(expected, DriverMode::EXCLUSIVE_MANAGEMENT)) {
    detail = std::string("cannot send hold in CAN mode ") + to_string(expected);
    return HoldStatus::FAILED;
  }
  const auto since = std::chrono::steady_clock::now();
  if (!enqueue_batch(std::move(batch), true)) {
    detail = "A4 hold batch could not be queued";
  } else if (sent.wait_for(std::chrono::seconds(1)) != std::future_status::ready) {
    detail = "A4 hold transmission timed out";
  } else if (!sent.get()) {
    detail = "A4 hold transmission failed";
  }
  // Polling is paused in exclusive management. Resume it after transmission
  // so the fresh angle/status checks below can actually be satisfied.
  expected = DriverMode::EXCLUSIVE_MANAGEMENT;
  mode_.compare_exchange_strong(expected, DriverMode::MONITORING);
  bool acknowledged = false;
  if (detail.empty()) {
    std::unique_lock<std::shared_mutex> lock(state_mutex_);
    const bool ready = state_cv_.wait_for(lock, std::chrono::seconds(1), [&]() {
      if (generation != connection_generation_.load()) {return true;}
      return std::all_of(commands.begin(), commands.end(), [&](const auto & command) {
        return hold_feedback_confirmed(states_.at(command.motor_id), command, since);
      });
    });
    if (!ready) {
      std::ostringstream out;
      out << "hold feedback timeout (1 s)";
      // 只有所有电机都接受了固定目标，且仍有新鲜、正常的反馈，才区分停稳超时和通信故障。
      const auto now = std::chrono::steady_clock::now();
      acknowledged = std::all_of(commands.begin(), commands.end(), [&](const auto & command) {
        const auto & state = states_.at(command.motor_id);
        return hold_acknowledged(state, since) && state.angle_valid && state.status1_valid &&
               state.status2_valid && now - state.angle_update <= std::chrono::milliseconds(100) &&
               now - state.status2_update <= std::chrono::milliseconds(100) &&
               now - state.status1_update <= std::chrono::milliseconds(250);
      });
      for (const auto & command : commands) {
        const auto & state = states_.at(command.motor_id);
        std::ostringstream reason;
        if (!hold_feedback_confirmed(state, command, since, &reason)) {
          out << "; CAN " << static_cast<unsigned>(command.motor_id) << ": " << reason.str();
        }
      }
      detail = out.str();
    }
  }
  if (generation != connection_generation_.load()) {
    detail = "CAN connection changed during hold";
  } else if (acknowledged) {
    // 0x81 会退出位置闭环。由上层锁定新运动，并保留已应答的 A4 目标。
    return HoldStatus::SETTLING_TIMEOUT;
  }
  if (!detail.empty()) {
    std::vector<std::uint8_t> ids;
    for (const auto & command : commands) {ids.push_back(command.motor_id);}
    stop_motors(ids);
    return HoldStatus::FAILED;
  }
  return HoldStatus::CONFIRMED;
}

bool CanDriver::stop_motors(const std::vector<std::uint8_t> & motor_ids, std::string * detail)
{
  if (!request_motor_stop(motor_ids, true)) {
    if (detail) {*detail = "0x81 stop request could not be submitted";}
    return false;
  }
  if (wait_for_motor_stop()) {return true;}
  if (detail) {
    std::lock_guard<std::mutex> stop_lock(stop_mutex_);
    std::shared_lock<std::shared_mutex> state_lock(state_mutex_);
    *detail = "0x81 stop unconfirmed";
    for (const auto id : motor_ids) {
      if (states_.at(id).stop_ack_update <= motor_stop_requested_at_) {
        *detail += "; CAN " + std::to_string(id) + ": missing 0x81 stop ACK";
      }
    }
  }
  return false;
}

bool CanDriver::request_motor_stop(
  const std::vector<std::uint8_t> & motor_ids, const bool retry_failed)
{
  if (config_.read_only || motor_ids.empty()) {return false;}
  for (const auto id : motor_ids) {
    if (!validate_motor_id(id)) {return false;}
  }
  std::lock_guard<std::mutex> stop_lock(stop_mutex_);
  if (motion_stop_status_.load() == MotionStopStatus::PENDING) {
    return stop_motor_ids_ == motor_ids;
  }
  if (motion_stop_status_.load() == MotionStopStatus::FAILED && !retry_failed) {return false;}
  motion_stop_status_.store(MotionStopStatus::PENDING);
  stop_motor_ids_ = motor_ids;
  if (!set_mode(DriverMode::MONITORING)) {
    motion_stop_status_.store(MotionStopStatus::FAILED);
    return false;
  }
  motor_stop_requested_at_ = std::chrono::steady_clock::now();
  TxBatch batch;
  batch.generation = connection_generation_.load();
  for (const auto id : motor_ids) {batch.frames.push_back(make_request(id, Opcode::MOTOR_STOP));}
  if (!enqueue_batch(std::move(batch), true)) {
    motion_stop_status_.store(MotionStopStatus::FAILED);
    return false;
  }
  return true;
}

void CanDriver::refresh_motor_stop()
{
  std::lock_guard<std::mutex> stop_lock(stop_mutex_);
  if (motion_stop_status_.load() != MotionStopStatus::PENDING) {return;}
  std::shared_lock<std::shared_mutex> state_lock(state_mutex_);
  const bool confirmed = std::all_of(stop_motor_ids_.begin(), stop_motor_ids_.end(), [&](auto id) {
      return states_.at(id).stop_ack_update > motor_stop_requested_at_;
    });
  if (confirmed) {
    auto expected = MotionStopStatus::PENDING;
    motion_stop_status_.compare_exchange_strong(expected, MotionStopStatus::CONFIRMED);
  } else if (std::chrono::steady_clock::now() - motor_stop_requested_at_ >=
    std::chrono::milliseconds(500))
  {
    auto expected = MotionStopStatus::PENDING;
    motion_stop_status_.compare_exchange_strong(expected, MotionStopStatus::FAILED);
  }
  stop_cv_.notify_all();
}

MotionStopStatus CanDriver::motion_stop_status()
{
  refresh_motor_stop();
  return motion_stop_status_.load();
}

bool CanDriver::wait_for_motor_stop()
{
  {
    std::unique_lock<std::mutex> lock(stop_mutex_);
    stop_cv_.wait_until(lock, motor_stop_requested_at_ + std::chrono::milliseconds(500), [&]() {
      return motion_stop_status_.load() != MotionStopStatus::PENDING;
    });
  }
  return motion_stop_status() == MotionStopStatus::CONFIRMED;
}

bool CanDriver::execute_management(
  const ManagementOperation operation, const std::vector<std::uint8_t> & motor_ids,
  const std::chrono::milliseconds timeout, std::uint64_t generation)
{
  if (config_.read_only || operation == ManagementOperation::NONE || motor_ids.empty() ||
    timeout.count() <= 0)
  {
    return false;
  }
  std::unique_lock<std::mutex> operation_lock(management_mutex_);
  if (generation == 0U) {generation = connection_generation_.load();}
  if (generation != connection_generation_.load()) {return false;}
  const DriverMode previous = mode_.load();
  if (operation == ManagementOperation::MOTOR_RUN &&
    (motion_stop_status_.load() == MotionStopStatus::PENDING ||
    motion_stop_status_.load() == MotionStopStatus::FAILED)) {return false;}
  if (previous != DriverMode::MONITORING && previous != DriverMode::CONTROL) {
    return false;
  }
  for (const auto id : motor_ids) {
    if (!validate_motor_id(id)) {
      return false;
    }
  }
  if (operation == ManagementOperation::MOTOR_REBOOT) {set_mode(DriverMode::MONITORING);}
  std::unordered_map<std::uint8_t, std::chrono::steady_clock::time_point> previous_updates;
  {
    std::shared_lock<std::shared_mutex> lock(state_mutex_);
    for (const auto id : motor_ids) {
      const auto & state = states_.at(id);
      previous_updates[id] =
        operation == ManagementOperation::SET_CURRENT_POSITION_ZERO ?
        state.zero_ack_update : state.status1_update;
    }
  }

  const bool exclusive = operation != ManagementOperation::CLEAR_ERROR_FLAGS;
  operation_.store(operation);
  if (exclusive) {
    auto expected = operation == ManagementOperation::MOTOR_REBOOT ? DriverMode::MONITORING : previous;
    if (!mode_.compare_exchange_strong(expected, DriverMode::EXCLUSIVE_MANAGEMENT)) {
      operation_.store(ManagementOperation::NONE);
      return false;
    }
  }
  TxBatch batch;
  batch.generation = generation;
  batch.completion = std::make_shared<std::promise<bool>>();
  auto completion = batch.completion->get_future();
  batch.frames.reserve(motor_ids.size());
  const Opcode opcode = management_opcode(operation);
  for (const auto id : motor_ids) {
    batch.frames.push_back(make_request(id, opcode));
  }

  if (!enqueue_batch(std::move(batch), true)) {
    if (exclusive) {
      auto expected = DriverMode::EXCLUSIVE_MANAGEMENT;
      mode_.compare_exchange_strong(expected,
        operation == ManagementOperation::MOTOR_REBOOT ? DriverMode::MONITORING : previous);
    }
    operation_.store(ManagementOperation::NONE);
    return false;
  }
  if (completion.wait_for(timeout) != std::future_status::ready) {
    operation_.store(ManagementOperation::NONE);
    set_fault("timed out while transmitting an exclusive management batch");
    return false;
  }
  const bool success = completion.get();
  if (exclusive) {
    auto expected = DriverMode::EXCLUSIVE_MANAGEMENT;
    mode_.compare_exchange_strong(expected,
      operation == ManagementOperation::MOTOR_REBOOT ? DriverMode::MONITORING : previous);
  }
  if (!success || generation != connection_generation_.load()) {
    operation_.store(ManagementOperation::NONE);
    return false;
  }

  if (operation == ManagementOperation::MOTOR_REBOOT) {
    // 0x07 通过后续轮询确认结果（协议第 29 节）。发送一次后转为监测，
    // 清理旧反馈，再等待重启后的角度和状态。
    set_mode(DriverMode::MONITORING);
    {
      std::unique_lock<std::shared_mutex> lock(state_mutex_);
      for (const auto id : motor_ids) {
        auto & state = states_.at(id);
        state.angle_valid = state.status1_valid = state.status2_valid = false;
        state.stationary_samples = 0;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    const auto fresh_after = std::chrono::steady_clock::now();
    TxBatch off;
    off.generation = generation;
    off.completion = std::make_shared<std::promise<bool>>();
    auto off_result = off.completion->get_future();
    for (const auto id : motor_ids) {off.frames.push_back(make_request(id, Opcode::MOTOR_OFF));}
    if (!enqueue_batch(std::move(off), true) ||
      off_result.wait_for(timeout) != std::future_status::ready || !off_result.get()) {
      operation_.store(ManagementOperation::NONE);
      std::lock_guard<std::mutex> lock(error_mutex_);
      last_error_ = "reboot sent; post-reboot power-off transmission unconfirmed";
      return false;
    }
    std::unique_lock<std::shared_mutex> lock(state_mutex_);
    const bool recovered = state_cv_.wait_for(lock, timeout, [&]() {
        if (generation != connection_generation_.load()) {return true;}
        for (const auto id : motor_ids) {
          const auto & state = states_.at(id);
          if (!state.angle_valid || !state.status1_valid || !state.status2_valid ||
            state.angle_update <= fresh_after || state.status1_update <= fresh_after ||
            state.status2_update <= fresh_after || state.error_state != 0 ||
            state.motor_state == 0x00 || state.motor_state == 0x30 ||
            state.protocol_speed_dps != 0.0 || state.stationary_samples < 3) {return false;}
        }
        return true;
      });
    lock.unlock();
    operation_.store(ManagementOperation::NONE);
    std::lock_guard<std::mutex> error_lock(error_mutex_);
    const bool confirmed = recovered && generation == connection_generation_.load();
    last_error_ = confirmed ? "" :
      "reboot sent without ACK; fresh angle/status, cleared faults or disabled state not confirmed";
    return confirmed;
  }

  std::unique_lock<std::shared_mutex> state_lock(state_mutex_);
  const bool confirmed = state_cv_.wait_for(
    state_lock, timeout,
    [this, operation, generation, &motor_ids, &previous_updates]() {
      if (generation != connection_generation_.load()) {return true;}
      for (const auto id : motor_ids) {
        const auto & state = states_.at(id);
        if (operation == ManagementOperation::SET_CURRENT_POSITION_ZERO) {
          if (!state.zero_ack_valid || state.zero_ack_update <= previous_updates.at(id)) {
            return false;
          }
          continue;
        }
        if (!state.status1_valid || state.status1_update <= previous_updates.at(id)) {
          return false;
        }
        if (operation == ManagementOperation::MOTOR_RUN &&
          state.motor_state != 0x00U && state.motor_state != 0x30U)
        {
          return false;
        }
        if (operation == ManagementOperation::MOTOR_OFF &&
          (state.motor_state == 0x00U || state.motor_state == 0x30U))
        {
          return false;
        }
        if (operation == ManagementOperation::CLEAR_ERROR_FLAGS && state.error_state != 0U) {
          return false;
        }
      }
      return true;
    });
  operation_.store(ManagementOperation::NONE);
  if (!confirmed || generation != connection_generation_.load()) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = "management command was transmitted but device state was not confirmed";
  }
  return confirmed && generation == connection_generation_.load();
}

MotorState CanDriver::motor_state(const std::uint8_t motor_id) const
{
  std::shared_lock<std::shared_mutex> lock(state_mutex_);
  return states_.at(motor_id);
}

std::unordered_map<std::uint8_t, MotorState> CanDriver::snapshot() const
{
  std::shared_lock<std::shared_mutex> lock(state_mutex_);
  return states_;
}

bool CanDriver::start_torque_stream(const std::vector<TorqueStream> & targets)
{
  std::lock_guard<std::mutex> lock(control_tx_mutex_);
  if (!config_.allow_torque || config_.read_only || !torque_stream_.empty() ||
    targets.empty() || mode_.load() != DriverMode::CONTROL ||
    motion_stop_status_.load() == MotionStopStatus::PENDING ||
    motion_stop_status_.load() == MotionStopStatus::FAILED) {return false;}
  const auto now = TorqueStream::Clock::now();
  bool seen[256]{};
  bool nonzero = false;
  for (const auto & t : targets) {
    if (seen[t.motor_id] || !validate_motor_id(t.motor_id) ||
      t.generation != connection_generation_.load() || t.deadline != targets.front().deadline ||
      t.iq_raw < -2048 || t.iq_raw > 2048 || !std::isfinite(t.ratio) || t.ratio <= 0.0 ||
      !std::isfinite(t.origin_deg) || t.stop_reason(motor_state(t.motor_id), now)) {return false;}
    seen[t.motor_id] = true;
    nonzero |= t.iq_raw != 0;
  }
  if (!nonzero) {return false;}
  discard_pending_control_batches();
  torque_stop_reason_.clear();
  torque_stream_ = targets;
  return true;
}

bool CanDriver::renew_torque_stream(const std::vector<TorqueStream> & targets)
{
  std::lock_guard<std::mutex> lock(control_tx_mutex_);
  const auto now = TorqueStream::Clock::now();
  if (targets.empty() || torque_stream_.size() != targets.size() ||
    mode_.load() != DriverMode::CONTROL || now >= torque_stream_.front().deadline ||
    now >= targets.front().deadline) {return false;}
  for (size_t i = 0; i < targets.size(); ++i) {
    const auto & t = targets[i];
    const auto & old = torque_stream_[i];
    if (t.motor_id != old.motor_id || t.generation != old.generation ||
      t.generation != connection_generation_.load() || t.iq_raw < -2048 ||
      t.iq_raw > 2048 || t.deadline != targets.front().deadline) {return false;}
  }
  // Never reset the travel origin or acknowledgement window on renewal.
  for (size_t i = 0; i < targets.size(); ++i) {
    torque_stream_[i].deadline = targets[i].deadline;
    torque_stream_[i].iq_raw = targets[i].iq_raw;
  }
  return true;
}

std::string CanDriver::torque_stop_reason()
{
  std::lock_guard<std::mutex> lock(control_tx_mutex_);
  return torque_stop_reason_;
}

void CanDriver::poll_torque() noexcept
{
  std::unique_lock<std::mutex> lock(control_tx_mutex_);
  if (torque_stream_.empty() || motion_stop_status_.load() == MotionStopStatus::PENDING) {return;}
  const auto now = TorqueStream::Clock::now();
  const auto generation = torque_stream_.front().generation;
  const char * reason = nullptr;
  std::vector<CanFrame> frames;
  frames.reserve(torque_stream_.size());
  for (auto & t : torque_stream_) {
    reason = t.stop_reason(motor_state(t.motor_id), now);
    if (reason) {break;}
    if (t.first_write == TorqueStream::Clock::time_point{}) {t.first_write = now;}
    frames.push_back(make_torque_command(t.motor_id, t.iq_raw));
  }
  if (!reason && mode_.load() == DriverMode::CONTROL &&
    motion_stop_status_.load() != MotionStopStatus::FAILED &&
    generation == connection_generation_.load() && write_batch(frames, false, generation)) {return;}
  torque_stop_reason_ = reason ? reason : "CAN control interrupted";
  std::vector<std::uint8_t> ids;
  for (const auto & t : torque_stream_) {ids.push_back(t.motor_id);}
  torque_stream_.clear();
  lock.unlock();
  request_motor_stop(ids, true);
}

void CanDriver::io_loop() noexcept
{
  auto next_poll = std::chrono::steady_clock::now();
  auto next_connect = next_poll;
  detail::PollSchedule schedule(config_);
  while (!stop_requested_.load()) {
    if (mode_.load() == DriverMode::FAULT) {
      close_socket();
      discard_pending_batches();
      {
        std::unique_lock<std::mutex> lock(tx_mutex_);
        tx_cv_.wait_until(lock, next_connect, [this]() {return stop_requested_.load();});
      }
      if (stop_requested_.load()) {break;}
      next_connect = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      // 先等旧管理调用结束，再建立新连接，使重启后续步骤及其命令归属于同一次连接。
      std::unique_lock<std::mutex> operation_lock(management_mutex_, std::try_to_lock);
      if (operation_lock.owns_lock()) {
        try {
          open_socket();
          {
            std::unique_lock<std::shared_mutex> lock(state_mutex_);
            for (auto & [id, state] : states_) {
              state = MotorState{};
              state.motor_id = id;
            }
          }
          ++connection_generation_;
          {
            std::lock_guard<std::mutex> lock(error_mutex_);
            last_error_.clear();
          }
          mode_.store(DriverMode::MONITORING);
          next_poll = std::chrono::steady_clock::now();
          schedule.reset();
        } catch (const std::exception & error) {
          set_fault(error.what());
        }
        operation_lock.unlock();
      }
      if (mode_.load() == DriverMode::FAULT) {
        std::unique_lock<std::mutex> lock(tx_mutex_);
        tx_cv_.wait_for(lock, std::chrono::seconds(1), [this]() {return stop_requested_.load();});
        continue;
      }
    }
    TxBatch batch;
    bool have_batch = false;
    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      if (stop_requested_.load()) {
        break;
      }
      if (!tx_queue_.empty()) {
        batch = std::move(tx_queue_.front());
        tx_queue_.pop_front();
        have_batch = true;
      }
    }

    if (have_batch) {
      const bool success = write_batch(batch.frames, batch.requires_control, batch.generation);
      if (batch.completion) {
        try {batch.completion->set_value(success);} catch (...) {}
      }
      if (mode_.load() == DriverMode::FAULT) {continue;}
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= next_poll && mode_.load() != DriverMode::EXCLUSIVE_MANAGEMENT) {
      if (config_.allow_torque) {poll_torque();}
      if (mode_.load() == DriverMode::FAULT) {continue;}
      std::shared_lock<std::shared_mutex> lock(state_mutex_);
      const auto & frames = schedule.next(states_, mode_.load(), now);
      lock.unlock();
      if (!write_batch(frames, false, connection_generation_.load())) {continue;}
      do {
        next_poll += config_.state_poll_interval;
      } while (next_poll <= now);
    }
    // A single event can cover multiple batches. Recheck the queue after each
    // send without blocking, while still servicing incoming frames and polls.
    using Clock = std::chrono::steady_clock;
    const Clock::duration max_wait = std::chrono::milliseconds(10);
    const auto wait = mode_.load() == DriverMode::EXCLUSIVE_MANAGEMENT ? max_wait :
      std::clamp(next_poll - Clock::now(), Clock::duration::zero(), max_wait);
    receive_frame(have_batch ? Clock::duration::zero() : wait);
  }
  close_socket();
  discard_pending_batches();
}

bool CanDriver::write_batch(
  const std::vector<CanFrame> & frames, const bool requires_control,
  const std::uint64_t generation) noexcept
{
  std::unique_lock<std::mutex> control_lock(control_tx_mutex_, std::defer_lock);
  if (requires_control) {
    control_lock.lock();
    if (!torque_stream_.empty() || mode_.load() != DriverMode::CONTROL ||
      motion_stop_status_.load() == MotionStopStatus::PENDING ||
      motion_stop_status_.load() == MotionStopStatus::FAILED) {
      return false;
    }
  }
  for (const auto & frame : frames) {
    if (stop_requested_.load() || mode_.load() == DriverMode::FAULT ||
      generation != connection_generation_.load()) {return false;}
    struct can_frame native {};
    native.can_id = frame.id;
    native.can_dlc = static_cast<__u8>(frame.data.size());
    std::copy(frame.data.begin(), frame.data.end(), native.data);
    ssize_t written;
    do {
      written = ::write(socket_fd_, &native, sizeof(native));
    } while (written < 0 && errno == EINTR && !stop_requested_.load());
    if (written != static_cast<ssize_t>(sizeof(native))) {
      if (!stop_requested_.load()) {
        set_fault("SocketCAN write failed: " + std::string(std::strerror(errno)));
      }
      return false;
    }
  }
  return true;
}

void CanDriver::receive_frame(const std::chrono::steady_clock::duration timeout) noexcept
{
  if (!stop_requested_.load()) {
    struct pollfd descriptors[] = {{socket_fd_, POLLIN, 0}, {wake_fd_, POLLIN, 0}};
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const struct timespec wait {0, static_cast<long>(ns.count())};
    const int result = ::ppoll(descriptors, 2, &wait, nullptr);
    if (result < 0) {
      if (errno == EINTR) {
        return;
      }
      set_fault("SocketCAN poll failed: " + std::string(std::strerror(errno)));
      return;
    }
    if (result == 0) {
      return;
    }
    if (((descriptors[0].revents | descriptors[1].revents) & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      if (!stop_requested_.load()) {
        set_fault("CAN socket or wake event reported an error");
      }
      return;
    }
    if ((descriptors[1].revents & POLLIN) != 0) {
      eventfd_t count;
      while (::eventfd_read(wake_fd_, &count) < 0 && errno == EINTR) {}
    }
    if ((descriptors[0].revents & POLLIN) == 0) {
      return;
    }

    struct can_frame native {};
    const ssize_t received = ::read(socket_fd_, &native, sizeof(native));
    if (received < 0 && errno == EINTR) {
      return;
    }
    if (received != static_cast<ssize_t>(sizeof(native))) {
      if (!stop_requested_.load()) {
        set_fault("SocketCAN read returned an invalid frame");
      }
      return;
    }
    if ((native.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U ||
      native.can_dlc != kCanPayloadSize)
    {
      return;
    }
    CanFrame frame;
    frame.id = native.can_id & CAN_SFF_MASK;
    std::copy_n(native.data, frame.data.size(), frame.data.begin());
    try {
      process_received_frame(frame);
    } catch (...) {
      // 单帧解析失败时跳过该帧，收帧循环继续处理后续数据。
    }
  }
}

void CanDriver::process_received_frame(const CanFrame & frame)
{
  if (frame.id <= kCanIdBase || frame.id > 0x7FFU) {
    return;
  }
  const auto raw_id = frame.id - kCanIdBase;
  if (raw_id > 0xFFU || !validate_motor_id(static_cast<std::uint8_t>(raw_id))) {
    return;
  }
  const auto motor_id = static_cast<std::uint8_t>(raw_id);
  const auto opcode = static_cast<Opcode>(frame.data[0]);
  std::unique_lock<std::shared_mutex> lock(state_mutex_);
  auto & state = states_.at(motor_id);
  const auto now = std::chrono::steady_clock::now();
  switch (opcode) {
    case Opcode::READ_STATUS_1:
      state.temperature_c = static_cast<std::int8_t>(frame.data[1]);
      state.voltage_v = static_cast<double>(read_le<std::int16_t>(&frame.data[2])) * 0.01;
      state.current_a = static_cast<double>(read_le<std::int16_t>(&frame.data[4])) * 0.01;
      state.motor_state = frame.data[6];
      state.error_state = frame.data[7];
      state.status1_valid = true;
      state.status1_update = now;
      break;
    case Opcode::READ_STATUS_2:
    case Opcode::TORQUE_CONTROL:
    case Opcode::POSITION_CONTROL_2:
      if (opcode == Opcode::TORQUE_CONTROL) {state.torque_ack_update = now;}
      if (opcode == Opcode::POSITION_CONTROL_2) {state.position_ack_update = now;}
      state.temperature_c = static_cast<std::int8_t>(frame.data[1]);
      state.iq_or_power_raw = read_le<std::int16_t>(&frame.data[2]);
      state.protocol_speed_dps = static_cast<double>(read_le<std::int16_t>(&frame.data[4]));
      state.stationary_samples =
        state.protocol_speed_dps == 0.0 ? state.stationary_samples + 1U : 0U;
      state.encoder = read_le<std::uint16_t>(&frame.data[6]);
      state.status2_valid = true;
      state.status2_update = now;
      break;
    case Opcode::READ_MULTI_TURN_ANGLE:
      state.protocol_angle_deg = decode_multi_turn_angle_deg(frame);
      state.angle_valid = true;
      state.angle_update = now;
      break;
    case Opcode::SET_CURRENT_POSITION_ZERO:
      state.zero_ack_valid = true;
      state.zero_ack_update = now;
      break;
    case Opcode::MOTOR_STOP:
      state.stop_ack_update = now;
      break;
    default:
      return;
  }
  state.last_update = now;
  lock.unlock();
  state_cv_.notify_all();
  refresh_motor_stop();
}

void CanDriver::set_fault(const std::string & message) noexcept
{
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = message;
  }
  const auto previous = mode_.exchange(DriverMode::FAULT);
  if (previous != DriverMode::FAULT) {++connection_generation_;}
  {
    std::unique_lock<std::shared_mutex> lock(state_mutex_);
    for (auto & [id, state] : states_) {
      (void)id;
      state.angle_valid = state.status1_valid = state.status2_valid = state.zero_ack_valid = false;
      state.stationary_samples = 0U;
    }
  }
  if (previous == DriverMode::CONTROL || previous == DriverMode::EXCLUSIVE_MANAGEMENT ||
    motion_stop_status_.load() == MotionStopStatus::PENDING) {
    motion_stop_status_.store(MotionStopStatus::FAILED);
  }
  tx_cv_.notify_all();
  state_cv_.notify_all();
  stop_cv_.notify_all();
}

void CanDriver::close_socket() noexcept
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
  }
  socket_fd_ = -1;
}

void CanDriver::release_interface_lease() noexcept
{
  if (lease_fd_ >= 0) {
    ::flock(lease_fd_, LOCK_UN);
    ::close(lease_fd_);
  }
  lease_fd_ = -1;
}

}  // namespace pi_arm_can
