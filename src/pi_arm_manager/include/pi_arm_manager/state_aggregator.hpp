#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "pi_arm_interfaces/msg/hardware_state.hpp"
#include "pi_arm_interfaces/msg/robot_state.hpp"
#include "pi_arm_manager/management_gate.hpp"
#include "pi_arm_interfaces/msg/task_state.hpp"

namespace pi_arm_manager
{

inline bool reports_motion(const pi_arm_interfaces::msg::HardwareState & hardware)
{
  const auto moving = [](bool value) {return value;};
  return std::any_of(hardware.moving.begin(), hardware.moving.end(), moving) ||
         std::any_of(hardware.motor_moving.begin(), hardware.motor_moving.end(), moving);
}

inline bool raw_feedback_healthy(const pi_arm_interfaces::msg::HardwareState & hardware)
{
  const auto set = [](bool value) {return value;};
  return hardware.connected && complete_raw_motor_state(hardware) &&
         std::all_of(hardware.motor_fresh.begin(), hardware.motor_fresh.end(), set) &&
         std::all_of(hardware.motor_enabled.begin(), hardware.motor_enabled.end(), set) &&
         std::none_of(hardware.motor_errors.begin(), hardware.motor_errors.end(), set) &&
         std::none_of(hardware.motor_error_codes.begin(), hardware.motor_error_codes.end(),
           [](int32_t value) {return value != 0;});
}

inline uint8_t aggregate_state(
  const pi_arm_interfaces::msg::HardwareState & hardware,
  const pi_arm_interfaces::msg::TaskState & task, bool settled_hold = false,
  const std::array<bool, 6> & verified_reversals = {})
{
  const auto joint_count = hardware.joint_names.size();
  const bool raw_complete = joint_count > 0 &&
    complete_raw_motor_state(hardware) &&
    hardware.raw_protocol_positions_deg.size() == joint_count &&
    hardware.raw_output_positions_rad.size() == joint_count;
  if (!hardware.connected || !raw_complete ||
    !std::all_of(
      hardware.motor_fresh.begin(), hardware.motor_fresh.end(), [](bool value) {return value;}))
  {
    return pi_arm_interfaces::msg::RobotState::DISCONNECTED;
  }
  if (hardware.motion_stop_failed ||
    std::any_of(hardware.errors.begin(), hardware.errors.end(), [](bool value) {return value;}) ||
    std::any_of(
      hardware.error_codes.begin(), hardware.error_codes.end(),
      [](int32_t value) {return value != 0;}) ||
    std::any_of(
      hardware.motor_errors.begin(), hardware.motor_errors.end(), [](bool value) {return value;}) ||
    std::any_of(
      hardware.motor_error_codes.begin(), hardware.motor_error_codes.end(),
      [](int32_t value) {return value != 0;}))
  {
    return pi_arm_interfaces::msg::RobotState::FAULT;
  }
  const bool joint_complete =
    hardware.positions.size() == joint_count &&
    hardware.velocities.size() == joint_count &&
    hardware.enabled.size() == joint_count &&
    hardware.errors.size() == joint_count &&
    hardware.moving.size() == joint_count &&
    hardware.fresh.size() == joint_count &&
    hardware.ages_sec.size() == joint_count &&
    hardware.error_codes.size() == joint_count &&
    std::all_of(
      hardware.positions.begin(), hardware.positions.end(),
      [](double value) {return std::isfinite(value);}) &&
    std::all_of(
      hardware.velocities.begin(), hardware.velocities.end(),
      [](double value) {return std::isfinite(value);});
  if (!hardware.calibrated || !hardware.kinematics_valid || !joint_complete ||
    !std::all_of(hardware.fresh.begin(), hardware.fresh.end(), [](bool value) {return value;}))
  {
    return pi_arm_interfaces::msg::RobotState::DISABLED;
  }
  if (hardware.enabled.empty() ||
    !std::all_of(hardware.enabled.begin(), hardware.enabled.end(), [](bool value) {return value;}))
  {
    return pi_arm_interfaces::msg::RobotState::DISABLED;
  }
  if (!hardware.control_permitted || hardware.motion_stop_pending) {
    const bool rejected = hardware.rejected_motion_lease != 0U && hardware.rejected_motion_lease == task.task_id;
    if ((hardware.motion_stop_pending || rejected) && task.status == pi_arm_interfaces::msg::TaskState::RUNNING) {
      return pi_arm_interfaces::msg::RobotState::RUNNING;
    }
    return pi_arm_interfaces::msg::RobotState::DISABLED;
  }
  // 只有本次到位保持窗口核验过的关节，才可解释该轴的运动标志。
  for (std::size_t i = 0; i < hardware.moving.size(); ++i) {
    if (hardware.moving[i] && (i >= verified_reversals.size() || !verified_reversals[i])) {
      return pi_arm_interfaces::msg::RobotState::RUNNING;
    }
  }
  const bool verified = settled_hold && task.status == pi_arm_interfaces::msg::TaskState::SUCCEEDED &&
    task.arrival_state == "reached";
  if (task.status == pi_arm_interfaces::msg::TaskState::RUNNING ||
    (reports_motion(hardware) && !verified)) {
    return pi_arm_interfaces::msg::RobotState::RUNNING;
  }
  return pi_arm_interfaces::msg::RobotState::READY;
}

inline const char * state_name(uint8_t state)
{
  switch (state) {
    case pi_arm_interfaces::msg::RobotState::DISABLED: return "DISABLED";
    case pi_arm_interfaces::msg::RobotState::READY: return "READY";
    case pi_arm_interfaces::msg::RobotState::RUNNING: return "RUNNING";
    case pi_arm_interfaces::msg::RobotState::FAULT: return "FAULT";
    default: return "DISCONNECTED";
  }
}

}  // namespace pi_arm_manager
