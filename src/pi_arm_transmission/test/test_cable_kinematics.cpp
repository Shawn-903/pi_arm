#include "pi_arm_transmission/cable_kinematics.hpp"
#include "pi_arm_transmission/cable_motion.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kTolerance = 1.0e-10;
constexpr double kAxis1Gain = 79.0 / 65.0;
constexpr double kAxis3Gain = 207.0 / 130.0;
constexpr double kAxis45Gain = 33.94 / 16.25;
constexpr double kAxis345CouplingGain = 114.0 / 65.0;
constexpr double kAxis6CouplingGain =
  0.5 * (20.25 / 12.25 + 28.5 / 17.25);

pi_arm_transmission::CableKinematicsParameters parameters()
{
  pi_arm_transmission::CableKinematicsParameters value;
  value.axis1 = {16.25, 19.75};
  value.axis2 = {16.0, 16.0};
  value.axis3 = {16.25, 28.5, 23.25, 28.5, 1};
  value.axis4 = {16.25, 33.94, 28.5, 1};
  value.axis5 = {16.25, 33.94, 28.5, 1};
  value.axis6_branch_a = {12.25, 12.25, 20.25, 1};
  value.axis6_branch_b = {17.25, 17.25, 28.5, 1};
  value.output_limits.fill({-10.0, 10.0});
  value.compatibility_tolerance = 1.0e-3;
  return value;
}

TEST(CableKinematics, RejectsInvalidAndIncompatibleParameters)
{
  auto invalid_radius = parameters();
  invalid_radius.axis3.motor_radius_mm = 0.0;
  EXPECT_THROW(
    pi_arm_transmission::CableKinematics kinematics(invalid_radius),
    std::invalid_argument);

  auto invalid_sign = parameters();
  invalid_sign.axis4.coupling_sign = 0;
  EXPECT_THROW(
    pi_arm_transmission::CableKinematics kinematics(invalid_sign),
    std::invalid_argument);

  auto incompatible_self = parameters();
  incompatible_self.axis6_branch_a.joint_radius_mm = 13.0;
  EXPECT_THROW(
    pi_arm_transmission::CableKinematics kinematics(incompatible_self),
    std::invalid_argument);

  auto incompatible_coupling = parameters();
  incompatible_coupling.axis6_branch_a.joint2_guide_radius_mm = 21.0;
  EXPECT_THROW(
    pi_arm_transmission::CableKinematics kinematics(incompatible_coupling),
    std::invalid_argument);

  auto invalid_output_limit = parameters();
  invalid_output_limit.output_limits[2] = {1.0, -1.0};
  EXPECT_THROW(
    pi_arm_transmission::CableKinematics kinematics(invalid_output_limit),
    std::invalid_argument);
}

TEST(CableMotion, ShoulderTravelDoesNotReverseWristTakeUp)
{
  using namespace pi_arm_transmission;
  auto config = parameters();
  config.swap_wrist_channels = true;
  config.output_directions = {1, 1, -1, -1, 1, -1};
  Matrix6 jac{};
  ASSERT_TRUE(CableKinematics(config).jacobian({}, jac));
  for (size_t i = 0; i < 3; ++i) {
    const auto m = std::array<size_t, 3>{2, 4, 3}[i];
    config.backlash[i] = {m, jac[m][1], .01, -1., 1., .1, 1.7, .1};
  }
  const CableKinematics cable(config);
  CableMotion::History h{};
  Vector6 q{}, out{}, back{}, next{}, ideal{};
  for (const double x : {0., .12, .118, .08, -.12, .20, .20}) {
    q[2] = q[3] = q[4] = x;
    CableMotion motion(cable, nullptr, h);
    ASSERT_TRUE(motion.joint_to_output_position(q, out));
    h = motion.observed(out);
    ASSERT_TRUE(CableMotion(cable, nullptr, h).output_to_joint_position(out, back));
    const auto copy = motion.from_feedback(out, back);
    ASSERT_TRUE(CableMotion(cable, nullptr, copy).joint_to_output_position(q, next));
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_NEAR(q[j], back[j], 1e-10);
      EXPECT_NEAR(out[j], next[j], 1e-10);
    }
    if (x == .118) {
      EXPECT_GT(h.take_up[1].bias, 0);
      EXPECT_LT(h.take_up[1].bias, .01);
    }
  }
  for (const double shoulder : {.3, -.3, .3, 1.7}) {
    q[1] = shoulder;
    CableMotion motion(cable, nullptr, h);
    ASSERT_TRUE(motion.joint_to_output_position(q, out));
    ASSERT_TRUE(cable.joint_to_output_position(q, ideal));
    h = motion.observed(out);
    for (const auto & band : config.backlash) {
      const double expected = shoulder == 1.7 ? 0. : (band.motor == 4 ? .01 : -.01);
      EXPECT_NEAR(out[band.motor] - ideal[band.motor], expected, 1e-10);
    }
    EXPECT_DOUBLE_EQ(out[5], ideal[5]);
  }
}

TEST(CableKinematics, DetectsInternalWristExtremaInBothDirections)
{
  for (bool swap : {false, true}) {
    for (size_t motor : {3U, 4U}) {
      auto config = parameters();
      config.swap_wrist_channels = swap;
      config.output_limits[motor] = {-0.03, 0.03};
      const pi_arm_transmission::CableKinematics model(config);
      pi_arm_transmission::Matrix6 gain{};
      ASSERT_TRUE(model.jacobian({}, gain));
      size_t joint = gain[motor][3] == 0.0 ? 4 : 3;
      for (double sign : {-1.0, 1.0}) {
        pi_arm_transmission::Vector6 end{}, output{};
        end[joint] = 2.0 * sign;
        end[1] = -2.0 * gain[motor][joint] * std::sin(sign) / gain[motor][1];
        ASSERT_TRUE(model.joint_to_output_position(end, output));
        ASSERT_TRUE(model.check_output_position_limits(output));
        EXPECT_EQ(model.check_joint_segment_output_limits({}, end).axis, motor + 1);
        EXPECT_EQ(model.check_joint_segment_output_limits(end, {}).axis, motor + 1);
        EXPECT_TRUE(model.check_joint_segment_output_limits(end, end));
      }
    }
  }
}

TEST(CableKinematics, OutputDirectionsRoundTripAndDifferentiateForAllSignCombinations)
{
  const auto base = parameters();
  const pi_arm_transmission::CableKinematics original(base);
  const pi_arm_transmission::Vector6 q{0.1, 0.2, -0.3, 0.4, -0.5, 0.6};
  const pi_arm_transmission::Vector6 dq{0.01, -0.02, 0.03, -0.04, 0.05, -0.06};
  pi_arm_transmission::Vector6 reference{}, reference_velocity{};
  ASSERT_TRUE(original.joint_to_output_position(q, reference));
  ASSERT_TRUE(original.joint_to_output_velocity(q, dq, reference_velocity));
  const auto reference_residual = original.axis6_residual(q[1], q[5], reference[5]);
  for (unsigned mask = 0; mask < 64; ++mask) {
    auto config = base;
    for (std::size_t i = 0; i < 6; ++i) {
      config.output_directions[i] = (mask & (1U << i)) ? -1 : 1;
    }
    const pi_arm_transmission::CableKinematics model(config);
    pi_arm_transmission::Vector6 output{}, velocity{}, recovered{}, recovered_velocity{};
    ASSERT_TRUE(model.joint_to_output_position(q, output));
    ASSERT_TRUE(model.output_to_joint_position(output, recovered));
    ASSERT_TRUE(model.joint_to_output_velocity(q, dq, velocity));
    ASSERT_TRUE(model.output_to_joint_velocity(q, velocity, recovered_velocity));
    pi_arm_transmission::Matrix6 jacobian{};
    ASSERT_TRUE(model.jacobian(q, jacobian));
    for (std::size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(output[i], config.output_directions[i] * reference[i], kTolerance);
      EXPECT_NEAR(velocity[i], config.output_directions[i] * reference_velocity[i], kTolerance);
      EXPECT_NEAR(recovered[i], q[i], kTolerance);
      EXPECT_NEAR(recovered_velocity[i], dq[i], kTolerance);
      auto shifted = q;
      shifted[i] += 1e-7;
      pi_arm_transmission::Vector6 perturbed{};
      ASSERT_TRUE(model.joint_to_output_position(shifted, perturbed));
      for (std::size_t row = 0; row < 6; ++row) {
        EXPECT_NEAR((perturbed[row] - output[row]) / 1e-7, jacobian[row][i], 1e-7);
      }
    }
    const auto residual = model.axis6_residual(q[1], q[5], output[5]);
    EXPECT_NEAR(residual.branch_a_mm, reference_residual.branch_a_mm, kTolerance);
    EXPECT_NEAR(residual.branch_b_mm, reference_residual.branch_b_mm, kTolerance);
  }
  auto invalid = base;
  invalid.output_directions[2] = 0;
  EXPECT_THROW(pi_arm_transmission::CableKinematics model(invalid), std::invalid_argument);
}

TEST(CableKinematics, MapsJointPositionWithJoint2Coupling)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  const pi_arm_transmission::Vector6 joint{0.1, 0.2, -0.3, 0.4, -0.5, 0.6};
  pi_arm_transmission::Vector6 output{};

  ASSERT_TRUE(kinematics.joint_to_output_position(joint, output));
  EXPECT_NEAR(output[0], kAxis1Gain * joint[0], kTolerance);
  EXPECT_NEAR(output[1], joint[1], kTolerance);
  EXPECT_NEAR(
    output[2], kAxis3Gain * joint[2] + kAxis345CouplingGain * joint[1],
    kTolerance);
  EXPECT_NEAR(
    output[3],
    kAxis45Gain * std::sin(0.5 * joint[3]) + kAxis345CouplingGain * joint[1],
    kTolerance);
  EXPECT_NEAR(
    output[4],
    kAxis45Gain * std::sin(0.5 * joint[4]) + kAxis345CouplingGain * joint[1],
    kTolerance);
  EXPECT_NEAR(
    output[5], joint[5] + kAxis6CouplingGain * joint[1], kTolerance);

  pi_arm_transmission::Vector6 recovered{};
  ASSERT_TRUE(kinematics.output_to_joint_position(output, recovered));
  for (std::size_t index = 0; index < joint.size(); ++index) {
    EXPECT_NEAR(recovered[index], joint[index], kTolerance);
  }
}

TEST(CableKinematics, Joint2OnlyMovesDownstreamOutputAxes)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  const pi_arm_transmission::Vector6 joint{0.0, 0.3, 0.0, 0.0, 0.0, 0.0};
  pi_arm_transmission::Vector6 output{};

  ASSERT_TRUE(kinematics.joint_to_output_position(joint, output));
  EXPECT_DOUBLE_EQ(output[0], 0.0);
  EXPECT_NEAR(output[1], 0.3, kTolerance);
  for (std::size_t index = 2; index < 5U; ++index) {
    EXPECT_NEAR(output[index], kAxis345CouplingGain * 0.3, kTolerance);
  }
  EXPECT_NEAR(output[5], kAxis6CouplingGain * 0.3, kTolerance);
}

TEST(CableKinematics, ReportsInverseDomainAndVelocitySingularity)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  pi_arm_transmission::Vector6 output{};
  output[3] = kAxis45Gain * 1.01;
  pi_arm_transmission::Vector6 joint{};
  const auto position_status = kinematics.output_to_joint_position(output, joint);
  EXPECT_EQ(position_status.error, pi_arm_transmission::KinematicsError::ASIN_DOMAIN);
  EXPECT_EQ(position_status.axis, 4U);

  joint = {};
  joint[3] = kPi;
  pi_arm_transmission::Vector6 output_velocity{};
  pi_arm_transmission::Vector6 joint_velocity{};
  const auto velocity_status =
    kinematics.output_to_joint_velocity(joint, output_velocity, joint_velocity);
  EXPECT_EQ(
    velocity_status.error, pi_arm_transmission::KinematicsError::VELOCITY_SINGULARITY);
  EXPECT_EQ(velocity_status.axis, 4U);
}

TEST(CableKinematics, RejectsNonFiniteRuntimeInput)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  pi_arm_transmission::Vector6 joint{};
  joint[2] = std::numeric_limits<double>::quiet_NaN();
  pi_arm_transmission::Vector6 output{};
  const auto status = kinematics.joint_to_output_position(joint, output);
  EXPECT_EQ(status.error, pi_arm_transmission::KinematicsError::NON_FINITE_INPUT);
  EXPECT_EQ(status.axis, 3U);
}

TEST(CableKinematics, ChecksConfiguredOutputPositionLimitsWithoutClamping)
{
  auto value = parameters();
  value.output_limits[2] = {-1.0, 2.0};
  value.output_limit_tolerance_rad = 1.0e-6;
  const pi_arm_transmission::CableKinematics kinematics(value);

  pi_arm_transmission::Vector6 output{};
  output[2] = 2.0 + 0.5e-6;
  EXPECT_TRUE(kinematics.check_output_position_limits(output));

  output[2] = 2.0 + 2.0e-6;
  const auto status = kinematics.check_output_position_limits(output);
  EXPECT_EQ(status.error, pi_arm_transmission::KinematicsError::OUTPUT_POSITION_LIMIT);
  EXPECT_EQ(status.axis, 3U);
  EXPECT_DOUBLE_EQ(status.value, output[2]);
}

TEST(CableKinematics, FeedbackAllowanceIncludesCouplingButDoesNotChangeCommandLimits)
{
  for (const int sign : {-1, 1}) {
    auto value = parameters();
    value.axis3.coupling_sign = sign;
    const pi_arm_transmission::CableKinematics kinematics(value);
    const double allowance = 3.0 * kPi / 180.0;
    pi_arm_transmission::Vector6 tolerance{0, allowance, allowance, 0, 0, 0};
    const pi_arm_transmission::Vector6 margins{
      0, allowance, (kAxis3Gain + kAxis345CouplingGain) * allowance,
      kAxis345CouplingGain * allowance, kAxis345CouplingGain * allowance,
      kAxis6CouplingGain * allowance};
    for (std::size_t axis = 1; axis < 6; ++axis) {
      for (const int side : {-1, 1}) {
        pi_arm_transmission::Vector6 output{};
        output[axis] = side * (10.0 + margins[axis]);
        EXPECT_TRUE(kinematics.check_output_feedback_limits(output, tolerance));
        EXPECT_FALSE(kinematics.check_output_position_limits(output));
        EXPECT_FALSE(kinematics.check_output_feedback_limits(output, {}));
        output[axis] += side * 1e-4;
        EXPECT_FALSE(kinematics.check_output_feedback_limits(output, tolerance));
      }
    }
    tolerance[1] = -allowance;
    EXPECT_FALSE(kinematics.check_output_feedback_limits({}, tolerance));
    tolerance[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(kinematics.check_output_feedback_limits({}, tolerance));
  }
}

TEST(CableKinematics, VelocityMatchesAnalyticAndInverseMapping)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  const pi_arm_transmission::Vector6 joint{0.1, 0.2, -0.3, 0.4, -0.5, 0.6};
  const pi_arm_transmission::Vector6 joint_velocity{
    0.01, -0.02, 0.03, -0.04, 0.05, -0.06};
  pi_arm_transmission::Vector6 output_velocity{};

  ASSERT_TRUE(
    kinematics.joint_to_output_velocity(joint, joint_velocity, output_velocity));
  EXPECT_NEAR(output_velocity[0], kAxis1Gain * joint_velocity[0], kTolerance);
  EXPECT_NEAR(output_velocity[1], joint_velocity[1], kTolerance);
  EXPECT_NEAR(
    output_velocity[2],
    kAxis3Gain * joint_velocity[2] +
    kAxis345CouplingGain * joint_velocity[1], kTolerance);
  EXPECT_NEAR(
    output_velocity[3],
    0.5 * kAxis45Gain * std::cos(0.5 * joint[3]) * joint_velocity[3] +
    kAxis345CouplingGain * joint_velocity[1],
    kTolerance);
  EXPECT_NEAR(
    output_velocity[4],
    0.5 * kAxis45Gain * std::cos(0.5 * joint[4]) * joint_velocity[4] +
    kAxis345CouplingGain * joint_velocity[1],
    kTolerance);
  EXPECT_NEAR(
    output_velocity[5],
    joint_velocity[5] + kAxis6CouplingGain * joint_velocity[1], kTolerance);

  pi_arm_transmission::Vector6 recovered{};
  ASSERT_TRUE(
    kinematics.output_to_joint_velocity(joint, output_velocity, recovered));
  for (std::size_t index = 0; index < joint_velocity.size(); ++index) {
    EXPECT_NEAR(recovered[index], joint_velocity[index], kTolerance);
  }
}

TEST(CableKinematics, JacobianMatchesFiniteDifference)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  const pi_arm_transmission::Vector6 joint{0.1, 0.2, -0.3, 0.4, -0.5, 0.6};
  pi_arm_transmission::Matrix6 jacobian{};
  ASSERT_TRUE(kinematics.jacobian(joint, jacobian));

  constexpr double step = 1.0e-7;
  for (std::size_t column = 0; column < joint.size(); ++column) {
    auto plus = joint;
    auto minus = joint;
    plus[column] += step;
    minus[column] -= step;
    pi_arm_transmission::Vector6 output_plus{};
    pi_arm_transmission::Vector6 output_minus{};
    ASSERT_TRUE(kinematics.joint_to_output_position(plus, output_plus));
    ASSERT_TRUE(kinematics.joint_to_output_position(minus, output_minus));
    for (std::size_t row = 0; row < joint.size(); ++row) {
      const double numerical = (output_plus[row] - output_minus[row]) / (2.0 * step);
      EXPECT_NEAR(jacobian[row][column], numerical, 1.0e-8);
    }
  }
}

TEST(CableKinematics, RosActiveCoordinatesMatchEquivalentMechanicalFormula)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  const pi_arm_transmission::Vector6 ros_joint{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  pi_arm_transmission::Vector6 output{};
  ASSERT_TRUE(kinematics.joint_to_output_position(ros_joint, output));

  const double s3 = ros_joint[2];
  const double s4 = ros_joint[3];
  const double s5 = ros_joint[4];
  const double alpha33 = 28.5 / 16.25;
  const double alpha34 = 23.25 / 16.25;

  EXPECT_NEAR(
    output[2],
    0.5 * (alpha33 + alpha34) * s3 +
    kAxis345CouplingGain * ros_joint[1],
    kTolerance);
  EXPECT_NEAR(
    output[3],
    kAxis45Gain * std::sin(s4 / 2.0) +
    kAxis345CouplingGain * ros_joint[1],
    kTolerance);
  EXPECT_NEAR(
    output[4],
    kAxis45Gain * std::sin(s5 / 2.0) +
    kAxis345CouplingGain * ros_joint[1],
    kTolerance);
}

TEST(CableKinematics, Axis6BranchesCloseSimultaneously)
{
  const pi_arm_transmission::CableKinematics kinematics(parameters());
  const pi_arm_transmission::Vector6 joint{0.0, 0.31, 0.0, 0.0, 0.0, -0.27};
  pi_arm_transmission::Vector6 output{};
  ASSERT_TRUE(kinematics.joint_to_output_position(joint, output));

  const auto residual = kinematics.axis6_residual(joint[1], joint[5], output[5]);
  const double expected_a =
    12.25 * (kAxis6CouplingGain - 20.25 / 12.25) * joint[1];
  const double expected_b =
    17.25 * (kAxis6CouplingGain - 28.5 / 17.25) * joint[1];
  EXPECT_NEAR(residual.branch_a_mm, expected_a, kTolerance);
  EXPECT_NEAR(residual.branch_b_mm, expected_b, kTolerance);
  EXPECT_LT(std::abs(residual.branch_a_mm), 0.01);
  EXPECT_LT(std::abs(residual.branch_b_mm), 0.01);
}

}  // namespace

TEST(CableKinematics, WristSwapPermutesJointCoordinatesButPreservesPhysicalCableRows)
{
  auto config = parameters();
  config.output_directions = {1, 1, -1, -1, 1, -1};
  config.axis5.joint_radius_mm = 31.0;  // Unequal gains catch accidental row swapping.
  const pi_arm_transmission::CableKinematics old(config);
  config.swap_wrist_channels = true;
  const pi_arm_transmission::CableKinematics model(config);
  const pi_arm_transmission::Vector6 q{.1, .3, -.2, -.34, .45, -.1};
  const pi_arm_transmission::Vector6 dq{.01, -.02, .03, -.04, .05, .06};
  auto old_q=q, old_dq=dq;
  std::swap(old_q[3],old_q[4]); std::swap(old_dq[3],old_dq[4]);
  pi_arm_transmission::Vector6 expected{}, actual{}, expected_v{}, actual_v{}, recovered{}, recovered_v{};
  ASSERT_TRUE(old.joint_to_output_position(old_q, expected));
  ASSERT_TRUE(model.joint_to_output_position(q, actual));
  ASSERT_TRUE(old.joint_to_output_velocity(old_q, old_dq, expected_v));
  ASSERT_TRUE(model.joint_to_output_velocity(q, dq, actual_v));
  ASSERT_TRUE(model.output_to_joint_position(actual, recovered));
  ASSERT_TRUE(model.output_to_joint_velocity(q, actual_v, recovered_v));
  pi_arm_transmission::Matrix6 jac{}; ASSERT_TRUE(model.jacobian(q,jac));
  EXPECT_EQ(jac[3][3],0.0); EXPECT_EQ(jac[4][4],0.0);
  EXPECT_LT(jac[3][4],0.0); EXPECT_GT(jac[4][3],0.0);
  for (size_t i=0; i<6; ++i) {
    EXPECT_NEAR(actual[i],expected[i],1e-12);
    EXPECT_NEAR(actual_v[i],expected_v[i],1e-12);
    EXPECT_NEAR(recovered[i],q[i],1e-12);
    EXPECT_NEAR(recovered_v[i],dq[i],1e-12);
    auto perturbed=q; perturbed[i]+=1e-7;
    pi_arm_transmission::Vector6 shifted{}; ASSERT_TRUE(model.joint_to_output_position(perturbed,shifted));
    for(size_t j=0;j<6;++j) {EXPECT_NEAR((shifted[j]-actual[j])/1e-7,jac[j][i],1e-6);}
  }
}
