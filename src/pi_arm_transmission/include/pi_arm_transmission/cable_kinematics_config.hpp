#pragma once

#include <array>

namespace pi_arm_transmission
{

struct LinearAxisParameters
{
  double motor_radius_mm{0.0};
  double joint_radius_mm{0.0};
};

struct CoupledAxis3Parameters
{
  double motor_radius_mm{0.0};
  double joint3_radius_mm{0.0};
  double joint4_radius_mm{0.0};
  double joint2_guide_radius_mm{0.0};
  int coupling_sign{1};
};

struct CoupledChordAxisParameters
{
  double motor_radius_mm{0.0};
  double joint_radius_mm{0.0};
  double joint2_guide_radius_mm{0.0};
  int coupling_sign{1};
};

struct Axis6BranchParameters
{
  double motor_radius_mm{0.0};
  double joint_radius_mm{0.0};
  double joint2_guide_radius_mm{0.0};
  int coupling_sign{1};
};

struct OutputPositionLimits
{
  double lower_position_rad{0.0};
  double upper_position_rad{0.0};
};

// 去掉肩部耦合后的输出轴坐标。外沿处补偿降为零。
struct BacklashBand
{
  std::size_t motor{0};
  double shoulder_gain{0.0};
  double half_gap{0.0};
  double lower{0.0};
  double upper{0.0};
  double fade_slope{0.0};
  double shoulder_end{0.0};
  double shoulder_slope{0.0};
};

struct CableKinematicsParameters
{
  // Sign of each complete cable equation in the physical output-shaft frame.
  // Independent of encoder/reducer installation direction. Legacy default: +1.
  std::array<int, 6> output_directions{{1, 1, 1, 1, 1, 1}};
  // CAN4 cable row drives J5; CAN5 cable row drives J4 when true.
  bool swap_wrist_channels{false};
  LinearAxisParameters axis1;
  LinearAxisParameters axis2;
  CoupledAxis3Parameters axis3;
  CoupledChordAxisParameters axis4;
  CoupledChordAxisParameters axis5;
  Axis6BranchParameters axis6_branch_a;
  Axis6BranchParameters axis6_branch_b;
  std::array<OutputPositionLimits, 6> output_limits;
  double asin_domain_tolerance{1.0e-12};
  double cosine_singularity_threshold{1.0e-6};
  double compatibility_tolerance{1.0e-9};
  double output_limit_tolerance_rad{1.0e-6};
  std::array<BacklashBand, 3> backlash{};
  bool has_backlash() const noexcept {return backlash.front().half_gap > 0.0;}
};

}  // namespace pi_arm_transmission
