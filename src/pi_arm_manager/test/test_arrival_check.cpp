#include <gtest/gtest.h>

#include <limits>
#include <sstream>
#include <vector>

#include "pi_arm_manager/arrival_check.hpp"

namespace
{
// Position and velocity in this fixture are degrees and degrees per second.
class Arrival : public ::testing::Test
{
protected:
  pi_arm_manager::ArrivalWindow window{0.5, 0.2, 0.03, 0.02};
  std::vector<double> errors = std::vector<double>(6);
  std::vector<double> velocities = std::vector<double>(6);
  pi_arm_manager::SettlingFeedback feedback;

  void sample(double time, double age = 0.0) {window.update(time, age, errors, velocities);}
  void stationary(double start)
  {
    for (int i = 0; i <= 4; ++i) {sample(start + i * 0.125);}
  }
};

TEST_F(Arrival, InBandPositionWithQuantizedVelocitySettlesOnce)
{
  for (int i = 0; i <= 4; ++i) {
    errors[2] = 0.1 + (i % 2 ? 0.004 : -0.004);
    velocities[2] = i % 2 ? 0.4 : -0.4;
    sample(i * 0.125);
    EXPECT_EQ(window.reached(), i == 4);
  }
  errors[5] = -0.201;
  sample(0.625);
  EXPECT_FALSE(window.reached());
  EXPECT_EQ(window.blocker(), "J6 outside position tolerance");
}

TEST_F(Arrival, AQuantizedStepAtTheWindowCenterIsNotContinuousDrift)
{
  for (int i = 0; i <= 10; ++i) {
    errors[5] = i < 5 ? 0.01 : 0.02;
    sample(i * 0.05);
  }
  EXPECT_TRUE(window.reached()) << window.blocker();
}

TEST_F(Arrival, SlowDriftAndSustainedSpeedOnAnotherJointBlockArrival)
{
  for (int i = 0; i <= 4; ++i) {
    errors[4] = 0.04 * i * 0.125;
    sample(i * 0.125);
  }
  EXPECT_EQ(window.blocker(), "J5 position is drifting");
  velocities[3] = -0.025;
  stationary(1.0);
  EXPECT_EQ(window.blocker(), "J4 sustained velocity in one direction");
  velocities[3] = 0.0;
  stationary(2.0);
  EXPECT_TRUE(window.reached());
}

TEST_F(Arrival, EdgeSpikeDoesNotLookLikeContinuousDrift)
{
  for (int i = 0; i <= 4; ++i) {
    errors[2] = i == 0 ? 0.018 : 0.;
    sample(i * 0.125);
  }
  EXPECT_TRUE(window.settled()) << window.blocker();
  errors[2] = 0.031;
  sample(0.625);
  EXPECT_EQ(window.blocker(), "J3 position span exceeds limit");
}

TEST_F(Arrival, OscillationBetweenIndependentSamplesIsVisible)
{
  for (int i = 0; i <= 8; ++i) {
    errors[1] = i == 3 ? -0.04 : 0.0;
    sample(i * 0.0625, 0.08);
  }
  EXPECT_EQ(window.blocker(), "J2 position span exceeds limit");
}

TEST_F(Arrival, CachedFramesGapsAndClockRollbackRequireANewWindow)
{
  for (int i = 0; i <= 10; ++i) {sample(0.0);}
  EXPECT_FALSE(window.reached());
  for (int i = 1; i <= 8; ++i) {sample(i * 0.0625, 0.20);}
  EXPECT_FALSE(window.reached());
  stationary(1.0);
  EXPECT_TRUE(window.reached());
  sample(1.875);
  EXPECT_FALSE(window.reached());
  stationary(3.0);
  sample(2.5);
  EXPECT_FALSE(window.reached());
  stationary(4.0);
  sample(4.625, 0.3);
  EXPECT_FALSE(window.reached());
}

TEST_F(Arrival, MalformedOrNonfiniteFeedbackResetsTheWindow)
{
  stationary(0.0);
  ASSERT_TRUE(window.reached());
  window.update(0.625, 0.0, {0.0}, velocities);
  EXPECT_FALSE(window.reached());
  velocities[1] = std::numeric_limits<double>::quiet_NaN();
  stationary(1.0);
  EXPECT_EQ(window.blocker(), "J2 invalid joint feedback");
}

TEST_F(Arrival, HoldFiltersFlagPulsesAndLatchesDisplacementBetweenPublications)
{
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  stationary(0.0);
  pi_arm_manager::SessionHold hold(window, names, errors);
  std::vector<double> q(6);
  for (int i = 1; i <= 8; ++i) {
    q[5] = i % 2 ? 0.005 : -0.005;
    velocities[5] = i % 2 ? 0.4 : -0.4;
    feedback.moving_joints[5] = i < 5;
    hold.update(0.5 + i * 0.0625, 0, names, q, velocities, feedback);
  }
  ASSERT_TRUE(hold.error().empty()) << hold.error();
  q[5] = 0.04;
  hold.update(1.02, 0, names, q, velocities, {});
  q[5] = 0.0;
  hold.update(1.04, 0, names, q, velocities, {});
  EXPECT_EQ(hold.error(), "J6 position span exceeds limit");
}

TEST_F(Arrival, HoldDetectsDriftSustainedFlagsAndLostFeedback)
{
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  pi_arm_manager::SessionHold drift(window, names, errors), flags(window, names, errors),
    gap(window, names, errors), displaced(window, names, errors);
  for (int i = 0; i <= 4; ++i) {
    std::vector<double> q(6);
    q[0] = 0.004 * i;
    drift.update(i * 0.125, 0, names, q, velocities, {});
    feedback.moving_joints[1] = true;
    flags.update(i * 0.125, 0, names, errors, velocities, feedback);
  }
  EXPECT_EQ(drift.error(), "J1 position is drifting");
  EXPECT_EQ(flags.error(), "continuous motion during hold: J2 motion flag not clear");
  gap.update(0.0, 0, names, errors, velocities, {});
  gap.update(0.3, 0, names, errors, velocities, {});
  EXPECT_FALSE(gap.error().empty());
  errors[1] = 0.21;
  displaced.update(0.0, 0, names, errors, velocities, {});
  EXPECT_EQ(displaced.error(), "J2 outside position tolerance");
}

TEST_F(Arrival, IrregularMotorJitterAndSpeedPulsesUseOneWindowThroughHold)
{
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  const std::vector<double> target(6);
  auto & motor = feedback.motors[2];
  feedback.still_speed = 0.01;
  // 用 P2、P3 两次记录中的差值构造非周期波动，包含静止区间和单帧速度脉冲。
  motor = {3, true, 0.0, 0.0, 32.5 / 51.75};
  const double positions[] = {0., 0., 0.030278, 0.007222, 0., 0., 0., 0., 0.};
  for (int i = 0; i <= 8; ++i) {
    motor.position = positions[i];
    motor.speed = i == 2 ? 1. / 36. : 0.;
    velocities[2] = -motor.speed * motor.joint_gain;
    errors[2] = motor.position * motor.joint_gain;
    window.update(i * 0.0625, 0, errors, velocities, false, feedback);
    EXPECT_EQ(window.settled(), i == 8);
  }
  pi_arm_manager::SessionHold hold(window, names, target);
  std::vector<double> q(6);
  for (int i = 9; i < 41; ++i) {
    motor.position = i < 20 ? positions[i % 9] : 0.;
    motor.speed = i == 13 ? -1. / 36. : 0.;
    velocities[2] = -motor.speed * motor.joint_gain;
    q[2] = -motor.position * motor.joint_gain;
    hold.update(i * 0.0625, 0, names, q, velocities, feedback);
    ASSERT_TRUE(hold.settled()) << hold.error();
  }
  // 保持电机持续超速，同时让换算后的关节速度低于 0.02°/s。
  motor.speed = 0.025;
  velocities[2] = -motor.speed * motor.joint_gain;
  for (int i = 41; i < 51; ++i) {
    hold.update(i * 0.0625, 0, names, q, velocities, feedback);
  }
  EXPECT_FALSE(hold.settled());
  EXPECT_EQ(hold.error(), "CAN3 sustained velocity");
}

TEST_F(Arrival, MotorFlagsAloneDoNotBlockArrivalButFirstSessionStillChecksRawMotion)
{
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  pi_arm_manager::SessionHold initial(window, names, errors);
  feedback.still_speed = 0.01;
  feedback.motors[2] = {3, true, 0., 0., 32.5 / 51.75};
  feedback.motors[4] = {5, true, 0., 0., 1.};
  for (int i = 0; i <= 8; ++i) {
    window.update(i * 0.0625, 0, errors, velocities, false, feedback);
    initial.update(i * 0.0625, 0, names, errors, velocities, feedback);
  }
  EXPECT_TRUE(window.settled());
  EXPECT_FALSE(initial.error().empty());
  feedback.moving_joints[2] = true;
  window.update(0.625, 0, errors, velocities, false, feedback);
  EXPECT_EQ(window.blocker(), "J3 motion flag not clear");
}

TEST_F(Arrival, ReachedHoldSurvivesBoundedJ3ReversalsButNotAnUnexplainedSecondAxis)
{
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  const std::vector<double> target(6);
  constexpr double gain = 32.5 / 51.75;
  feedback.still_speed = 0.01;
  for (int i = 0; i < 6; ++i) {feedback.motors[i] = {i + 1, false, 0., 0., 1.};}
  // 合成现场观测范围，交替出现关节标志，电机标志持续置位。
  const double jitter[] = {-0.00901, 0.01768, -0.00251, 0.009, -0.008, 0.012};
  auto sample_axis = [&](int i) {
      errors[2] = -jitter[i % 6];
      velocities[2] = i % 2 ? 1.08159 : -1.09903;
      feedback.motors[2] = {3, true, -errors[2] / gain, velocities[2] / gain, gain};
      feedback.moving_joints[2] = i % 5 != 0;
    };
  for (int i = 0; i <= 25; ++i) {
    sample_axis(i);
    window.update(i * .02, .015, errors, velocities, false, feedback);
    EXPECT_EQ(window.settled(), i == 25);
  }
  pi_arm_manager::SessionHold hold(window, names, target);
  for (int i = 26; i < 416; ++i) {
    sample_axis(i);
    auto q = target;
    q[2] = -errors[2];
    hold.update(i * .02, .015, names, q, velocities, feedback, i < 225);
    ASSERT_TRUE(hold.settled()) << i << hold.window().blocker();
    EXPECT_EQ(hold.window().reversals()[2], feedback.moving_joints[2]);
  }
  feedback.moving_joints[3] = true;
  hold.update(8.32, .015, names, target, velocities, feedback);
  EXPECT_FALSE(hold.settled());
  EXPECT_EQ(hold.window().blocker(), "J4 motion flag not clear");
}

TEST_F(Arrival, JointFlagNeedsReversalsAndValidMotorEvidence)
{
  for (int scenario = 0; scenario < 7; ++scenario) {
    window.reset();
    for (int k = 0; k < 6; ++k) {feedback.motors[k] = {k + 1, false, 0., 0., 1.};}
    feedback.moving_joints[2] = true;
    for (int i = 0; i <= 25; ++i) {
      errors[2] = i % 2 ? .012 : -.012;
      velocities[2] = i % 2 ? .5 : -.5;
      if (scenario == 0) {errors[2] = .0009 * i;}
      if (scenario == 1) {errors[2] = i == 11 ? .01 : 0.;}
      if (scenario == 2) {errors[2] *= 2.;}
      if (scenario == 3) {velocities[2] = .5;}
      if (scenario == 4) {feedback.motors[2].position = i * .002;}
      if (scenario == 5) {feedback.motors[2].id = 0;}
      if (scenario == 6) {feedback.motors[2].speed = .1;}
      window.update(.02 * i, .01, errors, velocities, false, feedback);
    }
    EXPECT_FALSE(window.settled()) << scenario;
  }
}

TEST_F(Arrival, MeasuredMotorMotionOrInvalidDataBlocksEvenWithClearFlags)
{
  feedback.still_speed = 0.01;
  const char * reasons[] = {"CAN3 output is drifting", "CAN3 projected span exceeds limit",
    "CAN3 sustained velocity", "CAN3 invalid motor feedback", "CAN5 sustained velocity"};
  for (int mode = 0; mode < 5; ++mode) {
    window.reset();
    for (int i = 0; i <= 8; ++i) {
      feedback.motors[2] = {3, false, i % 2 ? 0.036667 : 0.0, 0., 32.5 / 51.75};
      auto & motor = feedback.motors[2];
      if (mode == 0) {motor.position = 0.002 * i;}
      if (mode == 1 && i == 3) {motor.position = 0.2;}
      if (mode == 2) {motor.speed = -0.02;}
      if (mode == 3 && i == 4) {motor.position = std::numeric_limits<double>::quiet_NaN();}
      if (mode == 4) {feedback.motors[4] = {5, true, 0., 0.04, 1.};}
      window.update(i * 0.0625, mode == 1 ? 0.08 : 0, errors, velocities, false, feedback);
    }
    EXPECT_FALSE(window.settled()) << mode;
    EXPECT_EQ(window.blocker(), reasons[mode]);
  }
}

TEST_F(Arrival, IdleKeepsVerifiedWindowButRequiresFreshSettlingAfterDisplacement)
{
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  feedback.still_speed = 0.01;
  feedback.motors[2] = {3, true, 0., 0., 32.5 / 51.75};
  for (int i = 0; i <= 8; ++i) {window.update(i * .0625, 0., errors, velocities, false, feedback);}
  pi_arm_manager::SessionHold idle(window, names, errors);
  ASSERT_TRUE(idle.settled());
  for (int i = 9; i <= 30; ++i) {
    errors[2] = i == 12 ? .30 : 0.;
    idle.update(i * .0625, 0., names, errors, velocities, feedback, true);
    EXPECT_EQ(idle.settled(), i < 12 || i > 20) << i;
  }
  feedback.moving_joints[2] = true;
  idle.update(31 * .0625, 0., names, errors, velocities, feedback, true);
  EXPECT_FALSE(idle.settled());
  idle.update(3., 0., names, errors, velocities, feedback, true);
  EXPECT_FALSE(idle.error().empty());
}

TEST_F(Arrival, FailureTraceKeepsTheOffendingFrameButCannotSeedAnotherWindow)
{
  stationary(0.0);
  const std::vector<std::string> names{"1", "2", "3", "4", "5", "6"};
  pi_arm_manager::SessionHold hold(window, names, errors);
  hold.update(0.8, 0., names, errors, velocities, {});
  EXPECT_FALSE(hold.error().empty());
  errors[1] = 0.25;
  sample(0.625);
  sample(0.75);
  std::ostringstream trace;
  window.write_trace(trace);
  const auto text = trace.str();
  EXPECT_NE(text.find("samples=5"), std::string::npos);
  EXPECT_NE(text.find("\n0.625,0,1,0,0,0.25,"), std::string::npos);
  EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 6);
  errors[1] = 0.;
  sample(0.875);
  EXPECT_FALSE(window.settled());
  stationary(1.0);
  EXPECT_TRUE(window.settled());
}
}  // namespace
