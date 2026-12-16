#include "pi_arm_transmission/cable_motion.hpp"
#include "pi_arm_transmission/config_loader.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>

namespace
{
using Predictor = pi_arm_transmission::J2Prediction;

struct Replay
{
  std::unique_ptr<const Predictor> prediction = pi_arm_transmission::load_j2_prediction(PI_ARM_J2_PROFILE);
  Predictor::History history;
  void reset() {history = {};}
  double update_deg(double x)
  {
    const auto q = prediction->predict_deg(x, history);
    if (std::isfinite(x)) {EXPECT_NEAR(prediction->inverse_deg(q, history), x, 1e-8);}
    history = prediction->advance(x, history);
    return q;
  }
};

TEST(J2Prediction, ReplaysBothMeasuredSweeps)
{
  Replay m;
  const auto cfg = YAML::LoadFile(PI_ARM_J2_PROFILE);
  const auto up = cfg["increasing"].as<Predictor::Points>();
  const auto down = cfg["decreasing"].as<Predictor::Points>();
  for (const auto & p : up) {
    if (p[0] < 100) {EXPECT_NEAR(m.update_deg(p[0]), p[1], 1e-9);}
  }
  m.update_deg(100.0);
  for (auto i = down.rbegin(); i != down.rend(); ++i) {
    EXPECT_NEAR(m.update_deg((*i)[0]), (*i)[1], 1e-9);
  }
}

TEST(J2Prediction, KeepsHistoryAtRestAndBlendsWhenReversing)
{
  Replay m;
  EXPECT_DOUBLE_EQ(m.update_deg(0), 0);
  EXPECT_NEAR(m.update_deg(60), 61.94308795, 1e-7);
  m.update_deg(62);
  const double middle = m.update_deg(60);
  EXPECT_NEAR(middle, 62.47477662, 1e-7);
  for (int i = 0; i < 100; ++i) {
    EXPECT_DOUBLE_EQ(m.update_deg(60), middle);
    m.update_deg(60.01);
    EXPECT_NEAR(m.update_deg(60), middle, 1e-10);
  }
  m.update_deg(70);
  EXPECT_NEAR(m.update_deg(60), 63.00646528, 1e-7);
  m.reset();
  EXPECT_NEAR(m.update_deg(60), middle, 1e-10);
  EXPECT_DOUBLE_EQ(m.update_deg(100.7), 100.7);
  EXPECT_DOUBLE_EQ(m.update_deg(-20), -20);
  EXPECT_TRUE(std::isnan(m.update_deg(std::numeric_limits<double>::quiet_NaN())));
  EXPECT_NEAR(m.update_deg(60), middle, 1e-10);
}

TEST(J2Prediction, MonotoneThroughEndpointsAndLocalReversals)
{
  Replay m;
  for (int turn = 0; turn <= 101; ++turn) {
    for (int direction : {-1, 1}) {
      m.update_deg(turn - direction * 5.0);
      double last = m.update_deg(turn);
      for (int step = 1; step <= 500; ++step) {
        const double next = m.update_deg(turn - direction * step * 0.01);
        ASSERT_GT(direction * (last - next), 0.0);
        ASSERT_LT(std::abs(next - last), 0.02);
        last = next;
      }
    }
  }
}
TEST(J2Prediction, ControlAndFeedbackUseOneHistoryForAllSixMotors)
{
  using namespace pi_arm_transmission;
  auto p = load_cable_kinematics_config(PI_ARM_TEST_CABLE_CONFIG);
  p.axis2 = {16.25, 28.75};
  const CableKinematics cable(p);
  const auto j2 = load_j2_prediction(PI_ARM_J2_PROFILE);
  constexpr double deg = 1.0 / J2Prediction::degrees;
  CableMotion::History h;
  for (const double target : {0.0, 60.0, 61.0, 60.0, 62.0, 58.5, 100.7, 60.0, 0.0, -50.0}) {
    const CableMotion step(cable, j2.get(), h);
    Vector6 q{0.1, target * deg, -0.4, 0.3, -0.1, 0.2}, nominal{}, output{}, recovered{};
    ASSERT_TRUE(cable.joint_to_output_position(q, nominal));
    ASSERT_TRUE(step.joint_to_output_position(q, output));
    ASSERT_TRUE(step.output_to_joint_position(output, recovered));
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_NEAR(recovered[i], q[i], 2e-11);
      if (i != 1) {EXPECT_DOUBLE_EQ(nominal[i], output[i]);}
    }
    if (target == 60.0 && h.x == 0.0) {EXPECT_NEAR(output[1] / deg, 102.67308642, 1e-6);}
    if (target == 60.0 && h.x > 100.0) {EXPECT_NEAR(output[1] / deg, 100.72532813, 1e-6);}
    if (target <= 0 || target == 100.7) {EXPECT_NEAR(output[1], nominal[1], 1e-12);}
    h = step.observed(output[1]);
    const CableMotion feedback(cable, j2.get(), h);
    EXPECT_NEAR(feedback.motor2(recovered[1]), output[1], 1e-10);
    const CableMotion preview(cable, j2.get(), feedback.from_feedback(output[1], recovered[1]));
    EXPECT_NEAR(preview.motor2(60.0 * deg), feedback.motor2(60.0 * deg), 1e-9);
    for (double v : {-0.02, 0.02}) {
      const Vector6 dq{0.02, v, -0.01, 0.0, 0.03, -0.04};
      Vector6 speed{}, velocity{};
      ASSERT_TRUE(feedback.joint_to_output_velocity(q, dq, speed));
      ASSERT_TRUE(feedback.output_to_joint_velocity(q, speed, velocity));
      for (size_t i = 0; i < 6; ++i) {EXPECT_NEAR(velocity[i], dq[i], 1e-9);}
    }
  }
}

TEST(J2Prediction, RefusesNonInvertibleReversal)
{
  const Predictor::Points up{{0, 0}, {20, 20}, {80, 80}, {100, 100}};
  const Predictor::Points down{{20, 26}, {80, 83}};
  EXPECT_THROW(Predictor(up, down, 4.0), std::invalid_argument);
}
}  // namespace
