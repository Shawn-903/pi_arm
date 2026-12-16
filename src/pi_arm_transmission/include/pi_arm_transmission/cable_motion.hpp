#pragma once

#include "pi_arm_transmission/cable_kinematics.hpp"
#include "pi_arm_transmission/j2_prediction.hpp"

#include <memory>
#include <string>

namespace pi_arm_transmission
{

std::unique_ptr<const J2Prediction> load_j2_prediction(const std::string & path);

// 一个计算周期只使用同一份电机历史。候选目标、预览和速度换算都不会改变它。
struct CableHistory : J2Prediction::History
{
  struct TakeUp
  {
    double self{0.0};
    double bias{0.0};
    bool initialized{false};
  };
  std::array<TakeUp, 3> take_up{};
};

class CableMotion
{
public:
  using History = CableHistory;

  CableMotion(const CableKinematics & cable, const J2Prediction * model, History start = {});

  History observed(double motor2_rad) const noexcept;
  History from_feedback(double motor2_rad, double q2_rad) const noexcept;
  History observed(const Vector6 & output) const noexcept;
  History from_feedback(const Vector6 & output, const Vector6 & joints) const noexcept;
  double joint2(double motor2_rad) const noexcept;
  double motor2(double q2_rad) const noexcept;
  KinematicsStatus output_to_joint_position(const Vector6 & output, Vector6 & q) const noexcept;
  KinematicsStatus joint_to_output_position(const Vector6 & q, Vector6 & output) const noexcept;
  KinematicsStatus output_to_joint_velocity(
    const Vector6 & q, const Vector6 & speed, Vector6 & dq) const noexcept;
  KinematicsStatus joint_to_output_velocity(
    const Vector6 & q, const Vector6 & dq, Vector6 & speed) const noexcept;
  double inverse_gain_bound(double q0_rad, double q1_rad) const noexcept;
  const CableKinematics & geometry() const noexcept {return cable_;}

private:
  const CableKinematics & cable_;
  const J2Prediction * model_;
  History start_;
  double ratio_;
};

}  // namespace pi_arm_transmission
