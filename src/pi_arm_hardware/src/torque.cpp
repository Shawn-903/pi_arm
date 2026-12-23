#include "pi_arm_hardware/backend.hpp"
#include "pi_arm_hardware/torque_profile.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pi_arm_hardware
{
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
constexpr auto kInputTimeout = 400ms;
constexpr auto kWriteTimeout = 120ms;
constexpr auto kPeakPulse = 1s;
}

TorqueFeedback RealBackend::torque_feedback() const
{
  TorqueFeedback result;
  result.active = torque_active_;
  result.streaming = result.active && torque_streaming_;
  result.joint = joint_torque_active();
  result.session = torque_session_;
  result.sequence = torque_sequence_;
  result.cycles = torque_cycles_;
  result.status = torque_status_;
  if (!result.active) {return result;}
  if (result.joint) {
    result.joint_nm = joint_target_;
  } else {
    result.motor_id = torque_group_.front().motor_id;
    result.target_raw = torque_group_.front().iq_raw;
  }
  for (std::size_t i = 0; i < result.targets_raw.size(); ++i) {
    for (const auto & target : torque_group_) {
      if (target.motor_id == config_.actuators[i].motor_id) {result.targets_raw[i] = target.iq_raw;}
    }
  }
  return result;
}

ManagementResult RealBackend::start_torque(
  int motor_id, double motor_nm, const std::string & owner)
{
  std::lock_guard<std::mutex> lock(motion_mutex_);
  const bool joint = motor_id == 0;
  if (owner.empty() || motor_id < 0 || motor_id > 6 || !std::isfinite(motor_nm) ||
    (joint && (config_.commissioning || motor_nm != 0.0)))
  {return {false, 1004, "invalid torque mode, owner or target"};}
  if (torque_busy() || axis_test_active_ || axis_test_stop_failed_ ||
    motion_write_gate_.armed() || teaching_active_)
  {return {false, 2003, "actuators busy or previous stop unconfirmed"};}
  if (!joint && !config_.commissioning && (normal_motion_sent_ || held_motor_mask_.load())) {
    return {false, 2003, "请先解除位置保持"};
  }

  MotorSnapshot snapshot;
  const auto generation = feedback_generation_.load();
  if (!active_ || config_.read_only || !driver_ || config_.actuators.size() != 6 ||
    (joint && !control_permitted_) || (!config_.commissioning && !position_initialized_) ||
    std::atomic_load(&stop_hold_failure_) || !motor_feedback_ready(true, &snapshot) ||
    generation != driver_->connection_generation() ||
    driver_->motion_stop_status() == pi_arm_can::MotionStopStatus::FAILED ||
    driver_->motion_stop_status() == pi_arm_can::MotionStopStatus::PENDING)
  {return {false, 2001, "力矩需要有效静止反馈，关节模式还需完整标定和六轴使能"};}

  torque_group_.clear();
  torque_ids_.clear();
  torque_peak_ = false;
  for (std::size_t n = 0; n < 6; ++n) {
    const auto & a = config_.actuators[n];
    const auto & state = snapshot.at(a.motor_id);
    torque_origin_[n] = state.protocol_angle_deg;
    if (!joint && a.motor_id != motor_id) {continue;}
    if (state.motor_state != 0x00 && state.motor_state != 0x30) {
      return {false, 2001, "请先使能所选电机"};
    }
    const auto profile = torque_profile(a.motor_id, a.protocol_angle_ratio);
    const int raw = profile.encode(motor_nm);
    if (!profile.nm_per_amp || (!joint && !raw)) {
      return {false, 1004, "请检查减速比、力矩分辨率和峰值范围"};
    }
    torque_peak_ |= std::abs(motor_nm) > profile.rated_nm;
    torque_group_.push_back({a.motor_id, raw, a.protocol_angle_ratio, state.protocol_angle_deg,
      generation, {}});
    torque_ids_.push_back(a.motor_id);
  }
  if (torque_group_.size() != (joint ? 6U : 1U)) {return {false, 1004, "invalid motor mapping"};}
  if (!torque_session_origin_) {torque_session_origin_ = torque_origin_;}
  torque_started_ = Clock::now();
  torque_deadline_ = torque_started_ + kInputTimeout;
  if (!torque_session_) {torque_session_ = static_cast<std::uint32_t>(torque_started_.time_since_epoch().count());}
  if (!++torque_session_) {++torque_session_;}
  torque_owner_ = owner;
  torque_sequence_ = 0;
  torque_cycles_ = 0;
  joint_target_ = {};
  torque_streaming_ = false;
  torque_status_ = joint ? "等待关节力矩指令" : "等待单电机输出确认";
  ++stop_hold_epoch_;
  torque_active_ = true;
  return {true, 0, torque_status_};
}

bool RealBackend::heartbeat_motor(std::uint32_t session, const std::string & owner)
{
  const auto now = Clock::now();
  if (!torque_active_ || joint_torque_active() || session != torque_session_ ||
    owner != torque_owner_ || now >= torque_deadline_) {return false;}
  ++torque_sequence_;
  torque_deadline_ = now + kInputTimeout;
  return true;
}

// Reuse the six inverse velocity columns computed by the immediately preceding read().
// Virtual work gives tau_output = (dq/doutput)^T * tau_joint.
bool RealBackend::map_joint_torque()
{
  if (Clock::now() - inverse_stamp_ > 150ms) {return false;}
  bool nonzero = false;
  for (std::size_t n = 0; n < 6; ++n) {
    auto & t = torque_group_[n];
    double nm = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {nm += inverse_columns_[n][j] * joint_target_[j];}
    nm *= config_.actuators[n].motor_direction;
    const auto profile = torque_profile(t.motor_id, t.ratio);
    if (!std::isfinite(nm) || std::abs(nm) > profile.peak_nm) {return false;}
    torque_peak_ |= std::abs(nm) > profile.rated_nm;
    t.iq_raw = profile.encode(nm);
    nonzero |= t.iq_raw != 0;
  }
  return nonzero;
}

// Called from the local hardware write cycle, never from a joint command callback.
// A repeated sample still needs a fresh transmission mapping, but never extends the input lease.
void RealBackend::write_effort(
  const pi_arm_transmission::Vector6 & effort, double session, double sequence)
{
  if (torque_stop_pending_) {
    const auto state = driver_->motion_stop_status();
    if (state == pi_arm_can::MotionStopStatus::PENDING) {return;}
    torque_stop_failed_ = state != pi_arm_can::MotionStopStatus::CONFIRMED;
    torque_status_ += torque_stop_failed_ ? "（停止未确认）" : "（力矩停止已应答）";
    torque_stop_pending_ = false;
  }
  if (!torque_active_) {return;}
  const auto now = Clock::now();
  const auto reject = [this](const std::string & msg) {stop_torque(msg, false);};
  if (torque_streaming_) {
    const auto reason = driver_->torque_stop_reason();
    if (!reason.empty()) {return reject(reason);}
  }
  if (now >= torque_deadline_ || torque_group_.front().generation != driver_->connection_generation()) {
    return reject("力矩输入超时或 CAN 重连");
  }

  const bool joint = joint_torque_active();
  if (joint && torque_streaming_ && session == 0.0) {return reject("关节力矩控制器已停用");}
  if (joint && session == torque_session_ && sequence > torque_sequence_) {
    if (!std::isfinite(sequence) || sequence != std::floor(sequence) ||
      sequence > std::numeric_limits<std::uint32_t>::max())
    {return reject("invalid effort sequence");}
    joint_target_ = effort;
    torque_sequence_ = static_cast<std::uint32_t>(sequence);
    torque_deadline_ = now + kInputTimeout;
  }
  if (!torque_sequence_) {return;}
  if (!torque_streaming_ && !motor_feedback_ready(true)) {return reject("启动条件已变化");}
  if (joint) {
    if (!map_joint_torque()) {return reject("关节力矩无效、超限、低于分辨率或传动反馈过期");}
  } else {
    if (!motor_feedback_ready(false)) {return reject("电机反馈异常");}
  }
  // Use the same encoder snapshot as the transmission mapping, including
  // cumulative travel across repeated presses until the next position lease.
  for (std::size_t n = 0; n < 6; ++n) {
    const auto & a = config_.actuators[n];
    const double angle = feedback_protocol_deg_[n];
    if (!std::isfinite(angle) ||
      std::abs(angle - (*torque_session_origin_)[n]) >= 30.0 * a.protocol_angle_ratio)
    {return reject("反馈无效或力矩模式累计位移达到 30°");}
    if (!joint && a.motor_id != torque_group_.front().motor_id &&
      std::abs(angle - torque_origin_[n]) > 0.05 * a.protocol_angle_ratio)
    {return reject("其他电机发生位移");}
  }
  auto deadline = torque_deadline_;
  if (!config_.commissioning) {deadline = std::min(deadline, now + kWriteTimeout);}
  if (torque_peak_) {deadline = std::min(deadline, torque_started_ + kPeakPulse);}
  if (now >= deadline) {return reject("峰值时限到达");}
  for (auto & t : torque_group_) {t.deadline = deadline;}
  if (torque_streaming_) {
    if (!driver_->renew_torque_stream(torque_group_)) {return reject("力矩输出已中断");}
  } else {
    std::lock_guard<std::mutex> lock(motion_mutex_);
    if (motion_write_gate_.armed() || !driver_->set_mode(pi_arm_can::DriverMode::CONTROL) ||
      !driver_->start_torque_stream(torque_group_))
    {
      driver_->set_mode(pi_arm_can::DriverMode::MONITORING);
      return reject("力矩启动条件已变化");
    }
    torque_streaming_ = true;
    held_motor_mask_.store(0);
    normal_motion_sent_ = false;
    torque_status_ = joint ? "六轴关节力矩输出中" : "单电机力矩输出中";
  }
  ++torque_cycles_;
}

ManagementResult RealBackend::stop_torque(const std::string & reason, bool wait)
{
  if (!torque_busy()) {return {true, 0, "no active torque"};}
  const bool attempted = torque_streaming_ || torque_stop_failed_ || torque_stop_pending_;
  bool ok = true;
  if (attempted) {
    ok = driver_ && (wait ? driver_->stop_motors(torque_ids_) :
      driver_->request_motor_stop(torque_ids_, true));
  }
  torque_stop_failed_ = !ok;
  torque_stop_pending_ = attempted && ok && !wait;
  torque_streaming_ = false;
  torque_active_ = false;
  torque_owner_.clear();
  torque_status_ = reason + (!attempted ? "（未输出）" : !ok ? "（停止未确认）" :
    wait ? "（力矩停止已应答）" : "");
  return {ok, ok ? 0 : 2002, torque_status_};
}
}  // namespace pi_arm_hardware
