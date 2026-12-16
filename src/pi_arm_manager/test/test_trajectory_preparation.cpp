#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "rclcpp/duration.hpp"
#include "trajectory_preparation.hpp"

namespace
{

class TrajectoryPreparation : public ::testing::Test
{
protected:
  TrajectoryPreparation()
  {
    parameters.axis1 = {1.0, 2.0};
    parameters.axis2 = {1.0, 1.0};
    parameters.axis3 = {1.0, 1.0, 1.0, 1.0, 1};
    parameters.axis4 = {1.0, 1.0, 1.0, 1};
    parameters.axis5 = {1.0, 1.0, 1.0, 1};
    parameters.axis6_branch_a = {1.0, 1.0, 1.0, 1};
    parameters.axis6_branch_b = parameters.axis6_branch_a;
    parameters.output_limits.fill({-10.0, 10.0});
    trajectory.joint_names = {
      "joint_01", "joint_02", "joint_04", "joint_05", "joint_06", "joint_09"};
    for (const auto & name : trajectory.joint_names) {
      limits[name] = {-1.0, 1.0, 1.0, 1.0, 0.05};
    }
  }

  void add_point(std::vector<double> positions, double seconds)
  {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = std::move(positions);
    point.velocities.assign(6, 0.1);
    point.accelerations.assign(6, 0.2);
    point.effort.assign(6, 0.3);
    point.time_from_start = rclcpp::Duration::from_seconds(seconds);
    trajectory.points.push_back(point);
  }

  void prepare(double output_speed = 0.1)
  {
    pi_arm_manager::validate_timed_trajectory(trajectory);
    pi_arm_manager::retime_trajectory(
      trajectory, std::vector<double>(6, 0.0), limits,
      pi_arm_transmission::CableKinematics(parameters), ratios, output_speed);
  }

  void enable_backlash()
  {
    parameters.output_directions[2] = -1;
    parameters.axis3.coupling_sign = -1;
    parameters.swap_wrist_channels = true;
    // J3 的本轴坐标为 -q3，回差区为关节角 (0, 0.6)。
    parameters.backlash[0] = {2, 1.0, .01, -.6, 0.0, .1, 1.7, .1};
    parameters.backlash[1] = {4, 1.0, .01, -.2, .2, .1, 1.7, .1};
    parameters.backlash[2] = {3, 1.0, .01, -.2, .2, .1, 1.7, .1};
  }

  double seconds(std::size_t index) const
  {
    return rclcpp::Duration(trajectory.points.at(index).time_from_start).seconds();
  }

  pi_arm_transmission::CableKinematicsParameters parameters;
  pi_arm_transmission::Vector6 ratios{36.0, 36.0, 36.0, 6.0, 6.0, 6.0};
  std::map<std::string, pi_arm_manager::JointLimits> limits;
  trajectory_msgs::msg::JointTrajectory trajectory;
};

TEST_F(TrajectoryPreparation, PreservesSlowerTimingAndSelectsPositionOnlyInterpolation)
{
  add_point({0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, 10.0);
  add_point({0.2, 0.0, 0.0, 0.0, 0.0, 0.0}, 20.0);
  const auto original = trajectory;
  prepare();
  EXPECT_DOUBLE_EQ(seconds(0), 10.0);
  EXPECT_DOUBLE_EQ(seconds(1), 20.0);
  for (std::size_t i = 0; i < trajectory.points.size(); ++i) {
    const auto & point = trajectory.points[i];
    EXPECT_EQ(point.positions, original.points[i].positions);
    EXPECT_TRUE(point.velocities.empty());
    EXPECT_TRUE(point.accelerations.empty());
    EXPECT_TRUE(point.effort.empty());
  }
}

TEST_F(TrajectoryPreparation, CoupledWristSpeedUsesRoundedDownProtocolCeiling)
{
  // Only J2 moves, but its 1:1 coupling also drives the wrist outputs.
  // Their ratio of 6 rounds a requested 1.1 deg/s down to 1 deg/s:
  // a 10-degree output travel must therefore take at least 10 seconds.
  add_point({0.0, -10.0 * M_PI / 180.0, 0.0, 0.0, 0.0, 0.0}, 0.1);
  prepare(1.1 * M_PI / 180.0);
  EXPECT_NEAR(seconds(0), 10.0, 1e-8);
}

TEST_F(TrajectoryPreparation, JointVelocityLimitCanRequireLongerTravel)
{
  limits.at("joint_01").velocity = 0.02;
  add_point({0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, 0.1);
  prepare();
  EXPECT_NEAR(seconds(0), 5.0, 1e-8);
}

TEST_F(TrajectoryPreparation, RoundsEachSpeedLimitedIntervalUpToANanosecond)
{
  const double speed = M_PI / 18.0;
  const double delta = speed * 0.1000000002 / 2.0;  // CAN1 的传动比为 2。
  add_point({delta, 0.0, 0.0, 0.0, 0.0, 0.0}, .01);
  add_point({2.0 * delta, 0.0, 0.0, 0.0, 0.0, 0.0}, .02);
  prepare(speed);
  EXPECT_EQ(trajectory.points[0].time_from_start.nanosec, 100000001U);
  EXPECT_EQ(trajectory.points[1].time_from_start.nanosec, 200000002U);
}

TEST_F(TrajectoryPreparation, PackingAndZeroKeepCouplingWithoutInactiveTakeUp)
{
  enable_backlash();
  const double rad = M_PI / 180.0;
  parameters.axis3 = {16.25, 28.5, 23.25, 29.069376904088983, -1};
  parameters.backlash[0].shoulder_gain = parameters.axis3.joint2_guide_radius_mm / 16.25;
  limits.at("joint_02").upper = 1.8;
  limits.at("joint_04").lower = -3.01;
  const std::vector<double> zero(6, 0.0);
  const std::vector<double> packing{0.0, 100.7 * rad, -171.2 * rad, 0.0, 0.0, 0.0};
  for (const bool unfold : {false, true}) {
    for (const double speed : {10.0, 20.0}) {
      trajectory.points.clear();
      add_point(unfold ? zero : packing, 171.2 / speed);
      pi_arm_manager::retime_trajectory(trajectory, unfold ? packing : zero, limits,
        pi_arm_transmission::CableKinematics(parameters), ratios, speed * rad);
      ASSERT_EQ(trajectory.points.size(), 1U);
      EXPECT_NEAR(seconds(0), 45.274376949 * 10.0 / speed, 1e-8);
    }
  }
}

TEST_F(TrajectoryPreparation, SlightlyPositiveStartOnlySlowsThePartBeforeZero)
{
  enable_backlash();
  const double speed = M_PI / 18.0;
  add_point({0.0, .4, -.8, 0.0, 0.0, 0.0}, 1.0);
  pi_arm_manager::retime_trajectory(trajectory, {0.0, 0.0, .01, 0.0, 0.0, 0.0}, limits,
    pi_arm_transmission::CableKinematics(parameters), ratios, speed);
  ASSERT_EQ(trajectory.points.size(), 2U);
  const double shoulder = .4 * .01 / .81;
  EXPECT_NEAR(trajectory.points[0].positions[1], shoulder, 1e-12);
  EXPECT_DOUBLE_EQ(trajectory.points[0].positions[2], 0.0);
  EXPECT_NEAR(seconds(0) * speed, .02 + 1.1 * shoulder, 1e-8);
  EXPECT_NEAR((seconds(1) - seconds(0)) * speed, .8 + .4 - shoulder, 1e-8);
}

TEST_F(TrajectoryPreparation, ShoulderPackingSlopeOnlyLimitsLocalIntervals)
{
  // 最后两度的逆斜率远大于其余区间。每段仍须满足同一个连续速度上界。
  const pi_arm_transmission::J2Prediction prediction(
    {{0.0, 0.0}, {10.0, 10.5}, {20.0, 21.0}, {22.0, 22.0}},
    {{1.0, 1.05}, {19.0, 19.95}}, 4.0);
  const double speed = M_PI / 18.0;
  const double goal = 22.0 * M_PI / 180.0;
  add_point({0.0, goal, 0.0, 0.0, 0.0, 0.0}, 2.2);
  const pi_arm_transmission::CableKinematics cable(parameters);
  const auto history = pi_arm_transmission::CableMotion(cable, &prediction).observed(0.0);
  const auto phi = pi_arm_manager::retime_trajectory(
    trajectory, std::vector<double>(6), limits, cable, ratios, speed, &prediction, history);
  pi_arm_manager::validate_timed_trajectory(trajectory);
  double previous = 0.0, elapsed = 0.0;
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    const double q = trajectory.points[i].positions[1];
    const double bound = prediction.inverse_gain_bound(previous, q);
    EXPECT_TRUE((seconds(i) - elapsed + 1e-8) * speed >= (q - previous) * bound);
    elapsed = seconds(i);
    previous = q;
  }
  EXPECT_NEAR(phi, goal, 1e-10);
  EXPECT_NEAR(previous, goal, 1e-12);
  EXPECT_TRUE(elapsed < goal * prediction.inverse_gain_bound(0.0, goal) / speed);
}

TEST_F(TrajectoryPreparation, CrossingBothEdgesRetainsFullSpeedReserveInside)
{
  enable_backlash();
  const double speed = M_PI / 18.0;
  for (const double direction : {1.0, -1.0}) {
    const double start = direction > 0 ? -.2 : .8;
    trajectory.points.clear();
    add_point({0.0, 0.0, start + direction, 0.0, 0.0, 0.0}, 1.0);
    pi_arm_manager::retime_trajectory(trajectory, {0.0, 0.0, start, 0.0, 0.0, 0.0}, limits,
      pi_arm_transmission::CableKinematics(parameters), ratios, speed);
    ASSERT_EQ(trajectory.points.size(), 3U);
    EXPECT_NEAR(seconds(0) * speed, .2, 1e-8);
    EXPECT_NEAR((seconds(1) - seconds(0)) * speed, 1.2, 1e-8);
    EXPECT_NEAR((seconds(2) - seconds(1)) * speed, .2, 1e-8);
  }
}

TEST_F(TrajectoryPreparation, SwappedWristCrossingKeepsReserveEvenWithBothEndsOutside)
{
  enable_backlash();
  const double speed = M_PI / 18.0;
  add_point({0.0, 0.0, 0.0, -.7, 0.0, 0.0}, 1.0);
  add_point({0.0, 0.0, 0.0,  .7, 0.0, 0.0}, 2.0);
  add_point({0.0, 0.0, 0.0,  .9, 0.0, 0.0}, 3.0);
  prepare(speed);
  EXPECT_NEAR((seconds(1) - seconds(0)) * speed, 1.4, 1e-8);
  EXPECT_NEAR(seconds(2) - seconds(1), 1.0, 1e-8);
}

TEST_F(TrajectoryPreparation, RejectsUnrepresentableSpeedAndOutOfRangeOutput)
{
  add_point({0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, 0.1);
  EXPECT_THROW(prepare(0.001), std::runtime_error);
  parameters.output_limits[0] = {-0.01, 0.01};
  EXPECT_THROW(prepare(), std::runtime_error);
}

TEST_F(TrajectoryPreparation, ChecksOutputAtTheInstantAClippedJointReentersItsRange)
{
  pi_arm_transmission::Matrix6 gain{};
  pi_arm_transmission::CableKinematics(parameters).jacobian({}, gain);
  const double initial_output = -gain[2][1];
  parameters.output_limits[2] = {initial_output - 0.005, initial_output + 0.005};
  const pi_arm_transmission::CableKinematics cable(parameters);
  add_point({0.0, 0.0, initial_output / gain[2][2], 0.0, 0.0, 0.0}, 1.0);
  std::vector<double> start(6, 0.0);
  start[1] = -1.02;
  EXPECT_THROW(pi_arm_manager::retime_trajectory(
    trajectory, start, limits, cable, ratios, 0.1), std::runtime_error);
  start[1] = -1.0;
  EXPECT_NO_THROW(pi_arm_manager::retime_trajectory(trajectory, start, limits, cable, ratios, 0.1));
}

TEST_F(TrajectoryPreparation, RejectsEmptyMalformedAndBackwardsTrajectories)
{
  EXPECT_THROW(prepare(), std::runtime_error);
  add_point({0.0, 0.0, 0.0, 0.0, 0.0}, 0.1);
  EXPECT_THROW(prepare(), std::runtime_error);
  trajectory.points.front().positions.push_back(0.0);
  add_point(std::vector<double>(6, 0.0), 0.05);
  EXPECT_THROW(prepare(), std::runtime_error);
}

TEST_F(TrajectoryPreparation, ValidatesTimeBeforeConvertingToRosDuration)
{
  add_point(std::vector<double>(6), 0.0);
  EXPECT_NO_THROW(prepare());
  EXPECT_THROW(pi_arm_manager::trajectory_duration(2147483648.0), std::runtime_error);
  EXPECT_THROW(pi_arm_manager::trajectory_duration(INFINITY), std::runtime_error);
  const auto first = trajectory.points.front();
  trajectory.points.push_back(first);
  EXPECT_THROW(prepare(), std::runtime_error);
  trajectory.points.resize(1);
  trajectory.points[0].time_from_start.sec = -1;
  EXPECT_THROW(prepare(), std::runtime_error);
}

TEST_F(TrajectoryPreparation, RejectsDurationOverflowAfterRetiming)
{
  add_point(std::vector<double>(6), 2147483647.0);
  add_point({0.9, 0.0, 0.0, 0.0, 0.0, 0.0}, 2147483647.5);
  EXPECT_THROW(prepare(), std::runtime_error);
}

}  // namespace
