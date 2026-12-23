#pragma once

#include "pi_arm_hardware/backend.hpp"
#include <pi_arm_interfaces/srv/torque_control.hpp>

namespace pi_arm_hardware
{
using TorqueControl = pi_arm_interfaces::srv::TorqueControl;

inline void handle_torque(
  RealBackend & backend, const TorqueControl::Request & req, TorqueControl::Response & rsp)
{
  ManagementResult result{false, 1004, "invalid torque operation or session"};
  if (req.operation == "start") {
    result = backend.start_torque(req.motor_id, req.torque_nm, req.owner);
  } else if (req.operation == "heartbeat") {
    const bool ok = backend.heartbeat_motor(req.session_id, req.owner);
    result = {ok, ok ? 0 : 2001, ok ? "ok" : "motor session inactive or owner mismatch"};
  } else if (req.operation == "stop" &&
    (!req.session_id || req.session_id == backend.torque_session()))
  {
    result = backend.stop_torque("stopped: operator request");
  }
  rsp.success = result.success;
  rsp.code = result.code;
  rsp.message = result.message;
  rsp.session_id = backend.torque_session();
}
}  // namespace pi_arm_hardware
