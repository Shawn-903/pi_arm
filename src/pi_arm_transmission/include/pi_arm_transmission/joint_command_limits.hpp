#pragma once

#include <algorithm>
#include <cmath>

namespace pi_arm_transmission
{
inline constexpr double kHoldToleranceDeg = 0.5;
inline constexpr double kHoldToleranceRad = kHoldToleranceDeg * 3.14159265358979323846 / 180.0;
// 部分 URDF 端点以九位小数存储。吸收单位换算的尾差后，目标取精确的模型端点。
inline constexpr double kJointRoundoffRad = 1e-9;

inline bool within_joint_bounds(double value, double lower, double upper, double allowance = 0.0)
{
  const double margin = std::max(allowance, kJointRoundoffRad);
  return std::isfinite(value) && std::isfinite(lower) && std::isfinite(upper) &&
         lower <= upper && std::isfinite(allowance) && allowance >= 0.0 &&
         value >= lower - margin && value <= upper + margin;
}

inline bool valid_interpolated_position(
  double position, double start, double lower, double upper, double feedback_tolerance)
{
  if (!within_joint_bounds(start, lower, upper, feedback_tolerance) ||
    !within_joint_bounds(position, lower, upper, feedback_tolerance)) {return false;}
  if (within_joint_bounds(position, lower, upper)) {return true;}
  if (position >= std::min(lower, start) - 1e-12 && position <= std::max(upper, start) + 1e-12) {
    return true;
  }
  // JTC 和写入授权可能取到相邻的反馈帧。只在起点附近吸收边界偏差。
  return position >= lower - kHoldToleranceRad && position <= upper + kHoldToleranceRad &&
         position >= start - kHoldToleranceRad && position <= start + kHoldToleranceRad;
}
}  // namespace pi_arm_transmission
