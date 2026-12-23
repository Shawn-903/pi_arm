#pragma once

#include "pi_arm_can/protocol.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace pi_arm_can
{

enum class DriverMode
{
  OFFLINE,
  MONITORING,
  CONTROL,
  EXCLUSIVE_MANAGEMENT,
  FAULT,
};

enum class ManagementOperation
{
  NONE,
  MOTOR_OFF,
  MOTOR_RUN,
  CLEAR_ERROR_FLAGS,
  MOTOR_REBOOT,
  SET_CURRENT_POSITION_ZERO,
};

enum class MotionStopStatus {IDLE, PENDING, CONFIRMED, FAILED};

// SETTLING_TIMEOUT 表示全组已应答并持续回报正常状态，静止核验仍未通过。
enum class HoldStatus {CONFIRMED, SETTLING_TIMEOUT, FAILED};

struct DriverConfig
{
  std::string interface_name{"can0"};
  std::vector<std::uint8_t> motor_ids;
  // 只读模式轮询 0x92/0x9A/0x9C；控制和管理请求在模式检查处被拒绝。
  bool read_only{false};
  std::chrono::milliseconds state_poll_interval{20};
  std::size_t status1_poll_divider{5U};
  std::size_t max_pending_batches{64U};
  bool allow_torque{false};
};

struct MotorState
{
  std::uint8_t motor_id{0U};
  double protocol_angle_deg{0.0};
  double protocol_speed_dps{0.0};
  double voltage_v{0.0};
  double current_a{0.0};
  std::int16_t iq_or_power_raw{0};
  std::uint16_t encoder{0U};
  std::int8_t temperature_c{0};
  std::uint8_t motor_state{0U};
  std::uint8_t error_state{0U};
  bool angle_valid{false};
  bool status1_valid{false};
  bool status2_valid{false};
  bool zero_ack_valid{false};
  std::size_t stationary_samples{0U};
  std::chrono::steady_clock::time_point angle_update{};
  std::chrono::steady_clock::time_point status1_update{};
  std::chrono::steady_clock::time_point status2_update{};
  std::chrono::steady_clock::time_point zero_ack_update{};
  std::chrono::steady_clock::time_point stop_ack_update{};
  std::chrono::steady_clock::time_point position_ack_update{};
  std::chrono::steady_clock::time_point torque_ack_update{};
  std::chrono::steady_clock::time_point last_update{};
};

struct PositionCommand
{
  std::uint8_t motor_id;
  double protocol_angle_deg;
  double max_protocol_speed_dps;
};

// The IO thread owns the repeat cadence and the watchdog, independently of ROS.
struct TorqueStream
{
  using Clock = std::chrono::steady_clock;
  std::uint8_t motor_id;
  int iq_raw;
  double ratio;
  double origin_deg;
  std::uint64_t generation;
  Clock::time_point deadline;
  Clock::time_point first_write{};

  const char * stop_reason(const MotorState & state, Clock::time_point now) const;
};

class CanDriver final
{
public:
  explicit CanDriver(DriverConfig config);
  ~CanDriver();

  CanDriver(const CanDriver &) = delete;
  CanDriver & operator=(const CanDriver &) = delete;

  void start();
  void stop() noexcept;
  bool set_mode(DriverMode mode);
  DriverMode mode() const noexcept {return mode_.load();}
  ManagementOperation management_operation() const noexcept {return operation_.load();}
  bool running() const noexcept {return running_.load();}
  // 连接编号在故障/重连时更新；提交命令携带该编号，驱动据此拒绝旧连接的命令。
  std::uint64_t connection_generation() const noexcept {return connection_generation_.load();}
  std::string last_error() const;

  bool hold_positions(
    const std::vector<PositionCommand> & commands, std::uint64_t generation, std::string & detail);
  HoldStatus hold_for_stop(
    const std::vector<PositionCommand> & commands, std::uint64_t generation, std::string & detail);
  bool enqueue_position_batch(const std::vector<PositionCommand> & commands, std::uint64_t generation);
  bool start_torque_stream(const std::vector<TorqueStream> & targets);
  bool renew_torque_stream(const std::vector<TorqueStream> & targets);
  std::string torque_stop_reason();
  // 清空待发位置命令，发送 0x81 释放位置闭环，并等待停止应答。
  bool stop_motors(const std::vector<std::uint8_t> & motor_ids, std::string * detail = nullptr);
  // 提交停止请求，不在此等待应答；控制循环随后用 motion_stop_status() 查询确认。
  bool request_motor_stop(const std::vector<std::uint8_t> & motor_ids, bool retry_failed = false);
  MotionStopStatus motion_stop_status();
  bool wait_for_motor_stop();
  bool execute_management(
    ManagementOperation operation, const std::vector<std::uint8_t> & motor_ids,
    std::chrono::milliseconds timeout = std::chrono::milliseconds{1000},
    std::uint64_t generation = 0U);

  MotorState motor_state(std::uint8_t motor_id) const;
  std::unordered_map<std::uint8_t, MotorState> snapshot() const;

  // Public for deterministic protocol tests and replay tools.
  void process_received_frame(const CanFrame & frame);

private:
  struct TxBatch
  {
    std::vector<CanFrame> frames;
    std::shared_ptr<std::promise<bool>> completion;
    bool requires_control{false};
    std::uint64_t generation{0U};
  };

  bool validate_motor_id(std::uint8_t motor_id) const noexcept;
  bool enqueue_batch(TxBatch batch, bool high_priority = false);
  void wake_io() noexcept;
  void io_loop() noexcept;
  void poll_torque() noexcept;
  void receive_frame(std::chrono::steady_clock::duration timeout) noexcept;
  void open_socket();
  void discard_pending_batches() noexcept;
  bool write_batch(const std::vector<CanFrame> & frames, bool requires_control,
    std::uint64_t generation) noexcept;
  void discard_pending_control_batches() noexcept;
  void set_fault(const std::string & message) noexcept;
  void close_socket() noexcept;
  void release_interface_lease() noexcept;
  void refresh_motor_stop();

  DriverConfig config_;
  std::unordered_map<std::uint8_t, MotorState> states_;
  mutable std::shared_mutex state_mutex_;
  std::condition_variable_any state_cv_;

  mutable std::mutex error_mutex_;
  std::string last_error_;
  std::atomic<DriverMode> mode_{DriverMode::OFFLINE};
  std::atomic<ManagementOperation> operation_{ManagementOperation::NONE};
  std::atomic<bool> running_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<std::uint64_t> connection_generation_{0U};

  std::mutex tx_mutex_;
  // 模式切换与位置帧发送共用此锁；切换到 MONITORING 后清除旧目标并关闭位置发送。
  std::mutex control_tx_mutex_;
  std::vector<TorqueStream> torque_stream_;
  std::string torque_stop_reason_;
  std::condition_variable tx_cv_;
  std::deque<TxBatch> tx_queue_;
  std::mutex management_mutex_;
  std::mutex stop_mutex_;
  std::condition_variable stop_cv_;
  std::atomic<MotionStopStatus> motion_stop_status_{MotionStopStatus::IDLE};
  std::vector<std::uint8_t> stop_motor_ids_;
  std::chrono::steady_clock::time_point motor_stop_requested_at_{};
  // 同一个 I/O 线程负责 socket 的打开、收发、重连和关闭。
  std::thread io_thread_;
  // 进程独占锁：占用同一 CAN 接口时只能有一个驱动，与任务的运动租约不同。
  int lease_fd_{-1};
  int socket_fd_{-1};
  int wake_fd_{-1};
};

const char * to_string(DriverMode mode) noexcept;
const char * to_string(ManagementOperation operation) noexcept;

}  // namespace pi_arm_can
