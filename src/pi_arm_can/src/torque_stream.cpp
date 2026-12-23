#include "pi_arm_can/can_driver.hpp"

#include <cmath>

namespace pi_arm_can
{
const char * TorqueStream::stop_reason(const MotorState & state, Clock::time_point now) const
{
  using namespace std::chrono_literals;
  if (now >= deadline) {return "torque heartbeat or time limit expired";}
  if (!state.angle_valid || !state.status1_valid || !state.status2_valid ||
    !std::isfinite(state.protocol_angle_deg) || !std::isfinite(state.protocol_speed_dps) ||
    now - state.status1_update > 300ms || now - state.status2_update > 150ms ||
    now - state.angle_update > 150ms)
  {return "stale torque feedback";}
  if (state.error_state || (state.motor_state != 0x00 && state.motor_state != 0x30)) {
    return "motor disabled or faulted";
  }
  if (std::abs(state.protocol_angle_deg - origin_deg) >= 5.0 * ratio ||
    std::abs(state.protocol_speed_dps) > 20.0 * ratio)
  {return "output shaft travel or speed limit";}
  if (first_write != Clock::time_point{} && now - first_write >= 150ms &&
    (state.torque_ack_update <= first_write || now - state.torque_ack_update >= 150ms))
  {return "missing A1 acknowledgement";}
  return nullptr;
}
}  // namespace pi_arm_can
