#pragma once

#include "pi_arm_transmission/cable_kinematics_config.hpp"
#include "pi_arm_transmission/result.hpp"

#include <array>
#include <cstddef>

namespace pi_arm_transmission
{

using Vector6 = std::array<double, 6>;
using Matrix6 = std::array<std::array<double, 6>, 6>;

// 关节向量按 joint_01、joint_02、joint_04、joint_05、joint_06、joint_09 排列，
// 输出轴向量按 CAN1–6 排列；位置单位 rad，速度单位 rad/s。
// joint_04、joint_05、joint_06 分别为 J3、J4、J5 的两级总角。

struct Axis6Residual
{
  double branch_a_mm{0.0};
  double branch_b_mm{0.0};
};

// 用于读取采用单级角的存档。运行时的六维向量始终使用复合关节总角。
inline void legacy_to_total_angles(Vector6 & q) noexcept
{
  for (std::size_t i = 2; i <= 4; ++i) {q[i] *= 2.0;}
}

class CableKinematics
{
public:
  explicit CableKinematics(const CableKinematicsParameters & parameters);

  const CableKinematicsParameters & parameters() const noexcept {return parameters_;}

  KinematicsStatus joint_to_output_position(
    const Vector6 & joint_position_rad,
    Vector6 & output_position_rad) const noexcept;

  KinematicsStatus output_to_joint_position(
    const Vector6 & output_position_rad,
    Vector6 & joint_position_rad) const noexcept;

  KinematicsStatus check_output_position_limits(
    const Vector6 & output_position_rad) const noexcept;

  // 校验关节线性插值在整段经过的输出轴范围，包括腕部绳索的内部极值。
  KinematicsStatus check_joint_segment_output_limits(
    const Vector6 & start, const Vector6 & end) const noexcept;

  // 将关节反馈容差经绳索耦合传播到输出轴范围；目标使用上方的标准限位检查。
  // 反解后由调用方继续检查关节限位。
  KinematicsStatus check_output_feedback_limits(
    const Vector6 & output_position_rad,
    const Vector6 & joint_tolerances_rad) const noexcept;

  KinematicsStatus joint_to_output_velocity(
    const Vector6 & joint_position_rad,
    const Vector6 & joint_velocity_rad_s,
    Vector6 & output_velocity_rad_s) const noexcept;

  KinematicsStatus output_to_joint_velocity(
    const Vector6 & joint_position_rad,
    const Vector6 & output_velocity_rad_s,
    Vector6 & joint_velocity_rad_s) const noexcept;

  KinematicsStatus jacobian(
    const Vector6 & joint_position_rad,
    Matrix6 & jacobian) const noexcept;

  Axis6Residual axis6_residual(
    double joint2_position_rad,
    double joint6_position_rad,
    double output6_position_rad) const noexcept;

private:
  CableKinematicsParameters parameters_;
  std::size_t motor4_joint_{3U};
  std::size_t motor5_joint_{4U};
  double alpha1_{0.0};
  double alpha2_{0.0};
  double axis3_self_gain_{0.0};
  double axis4_self_gain_{0.0};
  double axis5_self_gain_{0.0};
  double axis3_coupling_gain_{0.0};
  double axis4_coupling_gain_{0.0};
  double axis5_coupling_gain_{0.0};
  double alpha6_{0.0};
  double axis6_coupling_gain_{0.0};
};

}  // namespace pi_arm_transmission
