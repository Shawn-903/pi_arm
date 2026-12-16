#include "pi_arm_transmission/cable_motion.hpp"

#include <yaml-cpp/yaml.h>

namespace pi_arm_transmission
{

std::unique_ptr<const J2Prediction> load_j2_prediction(const std::string & path)
{
  if (path.empty()) {return nullptr;}
  const auto c = YAML::LoadFile(path);
  return std::make_unique<J2Prediction>(c["increasing"].as<J2Prediction::Points>(),
    c["decreasing"].as<J2Prediction::Points>(), c["reversal_travel_deg"].as<double>());
}

void J2Prediction::build_bounds(const Points & increasing, const Points & decreasing)
{
  // 在两组节点的并集上分段。每段两条曲线都是三次式，转成 Bézier 控制值，
  // 用导数的凸包下界覆盖整段和所有换向权重，供反解和轨迹限速共用。
  std::vector<double> knots;
  for (const auto * curve : {&increasing, &decreasing}) {
    for (const auto & p : *curve) {knots.push_back(p[0]);}
  }
  std::sort(knots.begin(), knots.end());
  knots.erase(std::unique(knots.begin(), knots.end()), knots.end());
  for (std::size_t i = 1; i < knots.size(); ++i) {
    const double x = knots[i - 1], h = knots[i] - x;
    const auto a = branches(x), b = branches(x + h / 3);
    const auto c = branches(x + 2 * h / 3), d = branches(knots[i]);
    double min_slope = 1.0;
    std::array<double, 4> gap{};
    for (std::size_t k = 0; k < 2; ++k) {
      const std::array<double, 4> control{a[k],
        (18*b[k] - 9*c[k] - 5*a[k] + 2*d[k]) / 6,
        (18*c[k] - 9*b[k] - 5*d[k] + 2*a[k]) / 6, d[k]};
      for (std::size_t j = 0; j < control.size(); ++j) {
        gap[j] += (k == 0 ? -1 : 1) * control[j];
        if (j > 0) {
          min_slope = std::min(min_slope, 3 * (control[j] - control[j - 1]) / h);
        }
      }
    }
    // 权重在过渡段的导数为 -1/travel_，在饱和时为零。
    min_slope -= std::max(0.0, *std::max_element(gap.begin(), gap.end())) / travel_;
    if (!std::isfinite(min_slope) || min_slope <= 1e-6) {
      throw std::invalid_argument("J2 compensation is not invertible near " + std::to_string(x));
    }
    bounds_.push_back({std::min(a[0], a[1]), std::max(d[0], d[1]), 1.0 / min_slope});
  }
}

CableMotion::CableMotion(const CableKinematics & cable, const J2Prediction * model, History start)
: cable_(cable), model_(model), start_(start)
{
  const auto & p = cable_.parameters();
  ratio_ = p.output_directions[1] * p.axis2.joint_radius_mm / p.axis2.motor_radius_mm;
}

CableMotion::History CableMotion::observed(double phi) const noexcept
{
  History h{};
  if (model_) {
    static_cast<J2Prediction::History &>(h) =
      model_->advance(phi / ratio_ * J2Prediction::degrees, start_);
  }
  return h;
}

CableMotion::History CableMotion::from_feedback(double phi, double q) const noexcept
{
  History h{};
  if (model_) {
    static_cast<J2Prediction::History &>(h) =
      model_->from_feedback(phi / ratio_ * J2Prediction::degrees, q * J2Prediction::degrees);
  }
  return h;
}

namespace
{
using TakeUp = CableHistory::TakeUp;

double allowance(const BacklashBand & b, double self, double shoulder) noexcept
{
  return std::max(0.0, std::min({b.half_gap, b.fade_slope * (self - b.lower),
      b.fade_slope * (b.upper - self), b.shoulder_slope * (b.shoulder_end - shoulder)}));
}

double bias(const BacklashBand & b, const TakeUp & previous, double self, double shoulder) noexcept
{
  if (!previous.initialized) {return 0.0;}
  const double width = allowance(b, self, shoulder);
  // 变向时每走一份有效行程收紧一份间隙。停在原处时保留上次的偏置。
  return std::clamp(previous.bias + (self - previous.self), -width, width);
}

double recover(const BacklashBand & b, const TakeUp & previous, double x, double shoulder) noexcept
{
  if (!previous.initialized || allowance(b, x, shoulder) == 0.0) {return x;}
  // x = self + bias。尚未收紧时有闭式解，退坡段按单调函数求逆。
  const double free = previous.self + (x - previous.self - previous.bias) * 0.5;
  if (std::abs(x - free) <= allowance(b, free, shoulder)) {return free;}
  const double edge = x - std::copysign(b.half_gap, x - free);
  if (allowance(b, edge, shoulder) == b.half_gap) {return edge;}
  double lo = std::min(x, edge), hi = std::max(x, edge);
  for (int i = 0; i < 42; ++i) {
    const double u = (lo + hi) / 2;
    if (u + bias(b, previous, u, shoulder) < x) {lo = u;} else {hi = u;}
  }
  return (lo + hi) / 2;
}

// 在同一帧历史上取运动方向的单侧导数。肩部速度只计入一次。
void adjust_speed(
  const CableKinematics & cable, const CableHistory & h, const Vector6 & q,
  double shoulder_speed, Vector6 & speed, bool inverse) noexcept
{
  if (!cable.parameters().has_backlash()) {return;}
  Vector6 nominal{};
  cable.joint_to_output_position(q, nominal);
  for (std::size_t i = 0; i < h.take_up.size(); ++i) {
    const auto & b = cable.parameters().backlash[i];
    const auto & p = h.take_up[i];
    if (!p.initialized) {continue;}
    const double u = nominal[b.motor] - b.shoulder_gain * q[1];
    const double du = speed[b.motor] - b.shoulder_gain * shoulder_speed;
    const double scale = std::max(std::abs(du), std::abs(shoulder_speed));
    if (scale == 0) {continue;}
    const double dt = 1e-7 / scale;
    const double q2 = q[1] + dt * shoulder_speed;
    const double z = bias(b, p, u, q[1]);
    if (inverse) {
      speed[b.motor] = (recover(b, p, u + z + dt * du, q2) - u) / dt +
        b.shoulder_gain * shoulder_speed;
    } else {
      speed[b.motor] += (bias(b, p, u + dt * du, q2) - z) / dt;
    }
  }
}
}  // namespace

CableMotion::History CableMotion::observed(const Vector6 & output) const noexcept
{
  auto h = observed(output[1]);
  if (!cable_.parameters().has_backlash()) {return h;}
  const double shoulder = joint2(output[1]);
  for (std::size_t i = 0; i < h.take_up.size(); ++i) {
    const auto & b = cable_.parameters().backlash[i];
    const double x = output[b.motor] - b.shoulder_gain * shoulder;
    if (!std::isfinite(x)) {return {};}
    const double u = recover(b, start_.take_up[i], x, shoulder);
    h.take_up[i] = {u, x - u, true};
  }
  return h;
}

CableMotion::History CableMotion::from_feedback(
  const Vector6 & output, const Vector6 & joints) const noexcept
{
  auto h = from_feedback(output[1], joints[1]);
  if (!cable_.parameters().has_backlash()) {return h;}
  Vector6 nominal{};
  if (!cable_.joint_to_output_position(joints, nominal)) {return {};}
  for (std::size_t i = 0; i < h.take_up.size(); ++i) {
    const auto & b = cable_.parameters().backlash[i];
    const double u = nominal[b.motor] - b.shoulder_gain * joints[1];
    const double gap = allowance(b, u, joints[1]);
    h.take_up[i] = {u, std::clamp(output[b.motor] - nominal[b.motor], -gap, gap), true};
  }
  return h;
}

double CableMotion::joint2(double phi) const noexcept
{
  const double x = phi / ratio_;
  return model_ ? model_->predict_deg(x * J2Prediction::degrees, start_) /
         J2Prediction::degrees : x;
}

double CableMotion::motor2(double q) const noexcept
{
  return ratio_ * (model_ ? model_->inverse_deg(q * J2Prediction::degrees, start_) /
         J2Prediction::degrees : q);
}

KinematicsStatus CableMotion::output_to_joint_position(
  const Vector6 & output, Vector6 & q) const noexcept
{
  if (!model_ && !cable_.parameters().has_backlash()) {
    return cable_.output_to_joint_position(output, q);
  }
  // 先恢复 J2，再用这个关节角解开其余四个通道的绳长耦合。
  auto equivalent = output;
  const double shoulder = joint2(output[1]);
  if (model_) {equivalent[1] = ratio_ * shoulder;}
  if (cable_.parameters().has_backlash()) {
    for (std::size_t i = 0; i < start_.take_up.size(); ++i) {
      const auto & b = cable_.parameters().backlash[i];
      const double offset = shoulder * b.shoulder_gain;
      equivalent[b.motor] = offset + recover(b, start_.take_up[i], output[b.motor] - offset, shoulder);
    }
  }
  return cable_.output_to_joint_position(equivalent, q);
}

KinematicsStatus CableMotion::joint_to_output_position(
  const Vector6 & q, Vector6 & output) const noexcept
{
  const auto status = cable_.joint_to_output_position(q, output);
  if (status && model_) {output[1] = motor2(q[1]);}
  if (status && cable_.parameters().has_backlash()) {
    for (std::size_t i = 0; i < start_.take_up.size(); ++i) {
      const auto & b = cable_.parameters().backlash[i];
      const double u = output[b.motor] - b.shoulder_gain * q[1];
      output[b.motor] += bias(b, start_.take_up[i], u, q[1]);
    }
  }
  return status;
}

KinematicsStatus CableMotion::output_to_joint_velocity(
  const Vector6 & q, const Vector6 & speed, Vector6 & dq) const noexcept
{
  auto equivalent = speed;
  if (model_) {
    const double x = motor2(q[1]) / ratio_ * J2Prediction::degrees;
    equivalent[1] *= model_->slope(x, speed[1] / ratio_, start_);
  }
  adjust_speed(cable_, start_, q, equivalent[1] / ratio_, equivalent, true);
  return cable_.output_to_joint_velocity(q, equivalent, dq);
}

KinematicsStatus CableMotion::joint_to_output_velocity(
  const Vector6 & q, const Vector6 & dq, Vector6 & speed) const noexcept
{
  auto status = cable_.joint_to_output_velocity(q, dq, speed);
  if (status) {adjust_speed(cable_, start_, q, dq[1], speed, false);}
  if (status && model_) {
    const double x = motor2(q[1]) / ratio_ * J2Prediction::degrees;
    const double gain = model_->slope(x, dq[1], start_);
    if (!std::isfinite(gain) || gain <= 0) {
      return {KinematicsError::VELOCITY_SINGULARITY, 2, gain};
    }
    speed[1] /= gain;
  }
  return status;
}

double CableMotion::inverse_gain_bound(double q0, double q1) const noexcept
{
  return model_ ? model_->inverse_gain_bound(q0, q1) : 1.0;
}

}  // namespace pi_arm_transmission
