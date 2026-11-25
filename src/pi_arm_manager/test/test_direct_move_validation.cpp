#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "pi_arm_manager/direct_move_validation.hpp"

using pi_arm_manager::JointLimits;
using pi_arm_manager::validate_direct_positions;

TEST(DirectMoveValidation, FeedbackAllowanceNeverExpandsTargets)
{
  const std::map<std::string, JointLimits> limits{
    {"joint_02", {-1.0, 1.0, 0.2, 0.1, 0.05}}};
  EXPECT_NO_THROW(validate_direct_positions(limits, {"joint_02"}, {1.001}, "start", true));
  EXPECT_THROW(validate_direct_positions(limits, {"joint_02"}, {1.001}, "target"), std::runtime_error);
  EXPECT_THROW(validate_direct_positions(limits, {"joint_02"}, {-1.06}, "start", true), std::runtime_error);
}

TEST(DirectMoveValidation, SlowPackingMoveOutlivesDefaultTimeout)
{
  using pi_arm_manager::direct_result_timeout;
  // 100.7 degrees at 0.2 degrees/s needs 503.5 seconds before settling.
  EXPECT_DOUBLE_EQ(direct_result_timeout(100.7 / 0.2, 120.0, 5.0), 508.5);
  EXPECT_DOUBLE_EQ(direct_result_timeout(2.0, 120.0, 5.0), 120.0);
  EXPECT_THROW(direct_result_timeout(NAN, 120.0, 5.0), std::invalid_argument);
  EXPECT_THROW(direct_result_timeout(-1.0, 120.0, 5.0), std::invalid_argument);
}

TEST(DirectMoveValidation, HoldsUnselectedJointAtMeasuredAngleOrNearbyBoundary)
{
  using pi_arm_manager::direct_hold_position;
  const double rad = M_PI / 180.0;
  const JointLimits limits{-85.6 * rad, 85.6 * rad, 0.2, 0.1, 3 * rad};
  EXPECT_DOUBLE_EQ(direct_hold_position("joint_04", limits, -72.0 * rad), -72.0 * rad);
  const double measured_j3_rad = -1.4954880146749696;
  EXPECT_DOUBLE_EQ(direct_hold_position("joint_04", limits, measured_j3_rad), limits.lower);
  const double lower_edge = limits.lower - 0.5 * rad;
  const double upper_edge = limits.upper + 0.5 * rad;
  EXPECT_DOUBLE_EQ(direct_hold_position("joint_04", limits, lower_edge), limits.lower);
  EXPECT_DOUBLE_EQ(direct_hold_position("joint_04", limits, upper_edge), limits.upper);
  const double infinity = std::numeric_limits<double>::infinity();
  EXPECT_THROW(direct_hold_position("joint_04", limits, std::nextafter(lower_edge, -infinity)),
    std::runtime_error);
  EXPECT_THROW(direct_hold_position("joint_04", limits, std::nextafter(upper_edge, infinity)),
    std::runtime_error);
}

TEST(DirectMoveValidation, ValidatesUnselectedHoldJointAtFullPrecision)
{
  const std::map<std::string, JointLimits> limits{
    {"joint_01", {-1.0, 1.0}}, {"joint_02", {-1.75754655675829, 1.75754655675829}}};
  const double boundary = limits.at("joint_02").upper;
  EXPECT_NO_THROW(validate_direct_positions(
    limits, {"joint_01", "joint_02"}, {0.0, boundary}, "start/hold"));
  const double outside = std::nextafter(boundary + pi_arm_transmission::kJointRoundoffRad,
    std::numeric_limits<double>::infinity());
  try {
    validate_direct_positions(limits, {"joint_01", "joint_02"}, {0.0, outside}, "start/hold");
    FAIL() << "Out-of-limit hold position must fail before arming";
  } catch (const std::runtime_error & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("start/hold"), std::string::npos);
    EXPECT_NE(message.find("joint_02"), std::string::npos);
    EXPECT_NE(message.find("limits=["), std::string::npos);
  }
}

TEST(DirectMoveValidation, InterpolationUsesNearbyFeedbackWithinTheHoldAllowance)
{
  using pi_arm_transmission::valid_interpolated_position;
  constexpr double rad = M_PI / 180.0;
  const double upper = 85.6 * rad;
  const double edge = upper + pi_arm_transmission::kHoldToleranceRad;
  EXPECT_TRUE(valid_interpolated_position(edge, upper, -upper, upper, 3 * rad));
  EXPECT_FALSE(valid_interpolated_position(std::nextafter(edge, INFINITY), upper, -upper, upper, 3 * rad));
  for (double sign : {-1.0, 1.0}) {
    const auto valid = [sign](double position, double start, double feedback = 3.0) {
        return valid_interpolated_position(sign * position * rad, sign * start * rad,
                 -85.6 * rad, 85.6 * rad, feedback * rad);
      };
    EXPECT_TRUE(valid(85.600129461, 85.599));
    EXPECT_FALSE(valid(85.600129461, 80.0));
    EXPECT_FALSE(valid(85.600129461, 85.599, 0.0));
    EXPECT_FALSE(valid(86.101, 85.61));
    EXPECT_TRUE(valid(86.5, 87.0));
    EXPECT_FALSE(valid(87.01, 87.0));
    EXPECT_FALSE(valid(88.61, 88.7));
  }
}

TEST(DirectMoveValidation, DegreeEndpointsAndPartialTargetsUseTheExactModelBounds)
{
  const double endpoint = 1.047197551;
  const std::vector<std::string> names{"wrist", "elbow"};
  const std::map<std::string, JointLimits> limits{
    {"wrist", {-endpoint, endpoint}}, {"elbow", {-1.0, 1.0, 0.1, 0.2, 0.05}}};
  for (const double sign : {-1.0, 1.0}) {
    const auto target = pi_arm_manager::complete_joint_target(limits, names, {0, sign * 1.001},
      {"wrist"}, {sign * M_PI / 3});
    EXPECT_DOUBLE_EQ(target[0], sign * endpoint);
    EXPECT_DOUBLE_EQ(target[1], sign);
    EXPECT_THROW(pi_arm_manager::complete_joint_target(limits, names, {0, 0},
      {"wrist"}, {sign * (endpoint + 2e-9)}), std::runtime_error);
    EXPECT_THROW(pi_arm_manager::complete_joint_target(limits, names, {0, sign * 1.02},
      {"wrist"}, {0}), std::runtime_error);
  }
}

TEST(DirectMoveValidation, RejectsIncompleteDuplicateUnknownOrNonfiniteFeedback)
{
  const std::map<std::string, JointLimits> limits{
    {"joint_01", {-1.0, 1.0}}, {"joint_02", {-1.0, 1.0}}};
  EXPECT_THROW(validate_direct_positions(
    limits, {"joint_01"}, {0.0}, "start/hold"), std::runtime_error);
  EXPECT_THROW(validate_direct_positions(
    limits, {"joint_01", "joint_01"}, {0.0, 0.0}, "start/hold"), std::runtime_error);
  EXPECT_THROW(validate_direct_positions(
    limits, {"joint_01", "unknown"}, {0.0, 0.0}, "start/hold"), std::runtime_error);
  EXPECT_THROW(validate_direct_positions(
    limits, {"joint_01", "joint_02"}, {NAN, 0.0}, "start/hold"), std::runtime_error);
  EXPECT_THROW(validate_direct_positions(
    limits, {"joint_01", "joint_02"}, {0.0, 1.1}, "target/hold"), std::runtime_error);
}
