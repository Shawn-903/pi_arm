#include "pi_arm_hardware/hardware_state_message.hpp"

#include "pi_arm_hardware/backend.hpp"
#include "pi_arm_hardware/torque_profile.hpp"

namespace pi_arm_hardware
{

void append_torque_state(
  pi_arm_interfaces::msg::HardwareState & message, const HardwareSample & sample,
  const BackendConfig & config, const RealBackend & backend, const TorqueFeedback & torque)
{
  message.torque_active = torque.active;
  message.torque_session_id = torque.session;
  message.torque_sequence = torque.sequence;
  message.torque_cycles = torque.cycles;
  message.torque_status = torque.status;
  message.joint_torque_active = torque.joint;
  message.joint_torques_nm = torque.joint_nm;
  message.torque_targets_raw.assign(torque.targets_raw.begin(), torque.targets_raw.end());
  message.torque_motor_id = torque.motor_id;
  message.torque_target_iq_raw = torque.target_raw;
  message.torque_streaming = torque.streaming;
  message.motor_amps_per_count = kMgAmpsPerCount;
  message.motor_iq_raw = sample.motor_iq_raw;
  const auto & cable = backend.cable_parameters();
  message.swap_wrist_channels = cable.swap_wrist_channels;
  message.cable_drum_radii_mm = {
    cable.axis1.motor_radius_mm, cable.axis2.motor_radius_mm, cable.axis3.motor_radius_mm,
    cable.axis4.motor_radius_mm, cable.axis5.motor_radius_mm,
    cable.axis6_branch_a.motor_radius_mm, cable.axis6_branch_b.motor_radius_mm};
  for (const auto & actuator : config.actuators) {
    const auto profile = torque_profile(actuator.motor_id, actuator.protocol_angle_ratio);
    message.motor_nm_per_amp.push_back(profile.nm_per_amp);
    message.motor_rated_nm.push_back(profile.rated_nm);
    message.motor_peak_nm.push_back(profile.peak_nm);
  }
}

pi_arm_interfaces::msg::HardwareState make_hardware_state_message(
  const HardwareSample & sample, const std::vector<std::string> & joint_names,
  const BackendConfig & config, const builtin_interfaces::msg::Time & stamp)
{
  pi_arm_interfaces::msg::HardwareState message;
  message.stamp = stamp;
  message.connected = sample.connected;
  message.driver_mode = sample.driver_mode;
  message.management_operation = sample.management_operation;
  message.joint_names = joint_names;
  message.positions = sample.positions_rad;
  message.velocities = sample.velocities_rad_s;
  message.enabled = sample.enabled;
  message.errors = sample.has_error;
  message.moving = sample.in_motion;
  message.fresh = sample.fresh;
  message.error_codes = sample.error_codes;
  message.ages_sec = sample.ages_sec;
  for (const auto & actuator : config.actuators) {
    message.motor_ids.push_back(actuator.motor_id);
    message.protocol_angle_ratios.push_back(actuator.protocol_angle_ratio);
    message.motor_directions.push_back(actuator.motor_direction);
  }
  message.motor_enabled = sample.motor_enabled;
  message.motor_errors = sample.motor_has_error;
  message.motor_moving = sample.motor_in_motion;
  message.motor_fresh = sample.motor_fresh;
  message.motor_error_codes = sample.motor_error_codes;
  message.motor_ages_sec = sample.motor_ages_sec;
  message.calibrated = sample.calibrated;
  message.kinematics_valid = sample.kinematics_valid;
  message.teaching_active = sample.teaching_active;
  message.control_permitted = sample.control_permitted;
  message.motion_stop_pending = sample.motion_stop_pending;
  message.motion_stop_failed = sample.motion_stop_failed;
  message.rejected_motion_lease = sample.rejected_motion_lease;
  message.calibration_id = sample.calibration_id;
  message.raw_protocol_positions_deg = sample.raw_protocol_positions_deg;
  message.raw_output_positions_rad = sample.raw_output_positions_rad;
  message.software_output_offsets_rad = sample.software_output_offsets_rad;
  message.model_output_positions_rad = sample.model_output_positions_rad;
  message.kinematics_error_code = sample.kinematics_error_code;
  message.kinematics_error_axis = sample.kinematics_error_axis;
  message.kinematics_error_value = sample.kinematics_error_value;
  message.kinematics_error_message = sample.kinematics_error_message;
  message.diagnostic = sample.error_message;
  message.commissioning = config.commissioning;
  message.can_interface = config.can_interface;
  message.motor_test_permitted = sample.motor_test_permitted;
  message.joint_test_permitted = sample.joint_test_permitted;
  return message;
}

}  // namespace pi_arm_hardware
