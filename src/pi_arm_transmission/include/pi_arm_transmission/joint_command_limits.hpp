#pragma once

#include <algorithm>

namespace pi_arm_transmission
{
inline constexpr double kHoldToleranceDeg = 0.5;
inline constexpr double kHoldToleranceRad = kHoldToleranceDeg * 3.14159265358979323846 / 180.0;

inline bool valid_interpolated_position(
  double position, double start, double lower, double upper, double feedback_tolerance)
{
  if (position < lower - feedback_tolerance || position > upper + feedback_tolerance) {return false;}
  if (position >= std::min(lower, start) - 1e-12 && position <= std::max(upper, start) + 1e-12) {
    return true;
  }
  // JTC 和写入授权可能取到相邻的反馈帧。只在起点附近吸收边界偏差。
  return position >= lower - kHoldToleranceRad && position <= upper + kHoldToleranceRad &&
         position >= start - kHoldToleranceRad && position <= start + kHoldToleranceRad;
}
}  // namespace pi_arm_transmission
