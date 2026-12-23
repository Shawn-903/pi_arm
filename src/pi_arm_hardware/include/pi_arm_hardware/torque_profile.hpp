#pragma once

#include <cmath>
#include <cstdint>

namespace pi_arm_hardware
{
// LK-TECH MG, CAN V2.6 sections 3 and 10. Iq is distinct from bus current.
inline constexpr double kMgAmpsPerCount = 33.0 / 2048.0;

struct TorqueProfile
{
  double nm_per_amp;
  double rated_nm;
  double peak_nm;

  int encode(double nm) const noexcept
  {
    if (!std::isfinite(nm) || nm_per_amp <= 0 || std::abs(nm) > peak_nm) {return 0;}
    // Round towards zero so the encoded target never exceeds the requested torque.
    return static_cast<int>(nm / (nm_per_amp * kMgAmpsPerCount));
  }
};

inline TorqueProfile torque_profile(std::uint8_t id, double ratio)
{
  // Output shaft estimate, prior to motor_direction and the cable transmission.
  if (id >= 1 && id <= 3 && ratio == 36.0) {return {0.175 * 36.0, 25.0, 40.0};}  // MG6012E-i36 24 V
  if (id >= 4 && id <= 6 && ratio == 6.0) {return {0.16 * 6.0, 5.0, 10.0};}  // MG6010E-i6
  return {};
}
}  // namespace pi_arm_hardware
