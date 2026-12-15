#include <gtest/gtest.h>

#include <limits>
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
    hold.update(0.5 + i * 0.0625, 0, names, q, velocities, i < 5);
  }
  ASSERT_TRUE(hold.error().empty()) << hold.error();
  q[5] = 0.04;
  hold.update(1.02, 0, names, q, velocities, false);
  q[5] = 0.0;
  hold.update(1.04, 0, names, q, velocities, false);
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
    drift.update(i * 0.125, 0, names, q, velocities, false);
    flags.update(i * 0.125, 0, names, errors, velocities, true);
  }
  EXPECT_EQ(drift.error(), "J1 position is drifting");
  EXPECT_EQ(flags.error(), "continuous motion during hold");
  gap.update(0.0, 0, names, errors, velocities, false);
  gap.update(0.3, 0, names, errors, velocities, false);
  EXPECT_FALSE(gap.error().empty());
  errors[1] = 0.21;
  displaced.update(0.0, 0, names, errors, velocities, false);
  EXPECT_EQ(displaced.error(), "J2 outside position tolerance");
}
}  // namespace
