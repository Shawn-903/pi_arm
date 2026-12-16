#include "trajectory_preparation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

#include "rclcpp/duration.hpp"

namespace pi_arm_manager
{
static constexpr int64_t kNsPerSecond = 1000000000;
static constexpr int64_t kMaxDurationNs =
  (int64_t{std::numeric_limits<int32_t>::max()} + 1) * kNsPerSecond - 1;

rclcpp::Duration trajectory_duration(double seconds)
{
  if (!std::isfinite(seconds) || seconds < 0.0 ||
    seconds >= 1.0 + std::numeric_limits<int32_t>::max()) {
    throw std::runtime_error("trajectory duration exceeds the ROS duration range");
  }
  return rclcpp::Duration::from_seconds(seconds);
}

void validate_timed_trajectory(const trajectory_msgs::msg::JointTrajectory & trajectory)
{
  if (trajectory.joint_names.empty() || trajectory.points.empty()) {
    throw std::runtime_error("planned trajectory is empty");
  }
  int64_t previous_time = -1;
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    const auto & stamp = trajectory.points[i].time_from_start;
    const int64_t t = int64_t{stamp.sec} * kNsPerSecond + stamp.nanosec;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U || t <= previous_time) {
      throw std::runtime_error(
              "planned trajectory has invalid time_from_start at index " + std::to_string(i));
    }
    if (trajectory.points[i].positions.size() != trajectory.joint_names.size()) {
      throw std::runtime_error(
              "planned trajectory point/joint size mismatch at index " + std::to_string(i));
    }
    previous_time = t;
  }
}

static void validate_output_segment(
  const std::vector<double> & start, const pi_arm_transmission::Vector6 & end,
  const pi_arm_transmission::Vector6 & lower, const pi_arm_transmission::Vector6 & upper,
  const pi_arm_transmission::CableKinematics & cable)
{
  pi_arm_transmission::Vector6 previous{};
  std::vector<double> times;
  for (size_t i = 0; i < end.size(); ++i) {
    previous[i] = std::clamp(start[i], lower[i], upper[i]);
    if (start[i] != previous[i] && start[i] != end[i]) {
      times.push_back((previous[i] - start[i]) / (end[i] - start[i]));
    }
  }
  // 容差区的反馈开始向内运动时，写入层会逐轴截到标准限位。
  // 每个关节进入标准范围的时刻都是实际路径的折点。
  std::sort(times.begin(), times.end());
  for (size_t k = 0; k <= times.size(); ++k) {
    auto next = end;
    if (k < times.size() && times[k] < 1.0) {
      for (size_t i = 0; i < end.size(); ++i) {
        next[i] = std::clamp(start[i] + times[k] * (end[i] - start[i]), lower[i], upper[i]);
      }
    }
    const auto status = cable.check_joint_segment_output_limits(previous, next);
    if (!status) {
      throw std::runtime_error("trajectory output limit exceeded: CAN " + std::to_string(status.axis) +
        " at " + std::to_string(status.value) + " rad");
    }
    previous = next;
  }
}

// 单目标按原直线和原时间比例插点，之后逐段取速度上界。已有多点轨迹保持原分段。
static void split_compensated_move(
  trajectory_msgs::msg::JointTrajectory & trajectory, const std::vector<double> & start,
  const pi_arm_transmission::Vector6 & lower, const pi_arm_transmission::Vector6 & upper,
  const pi_arm_transmission::CableKinematicsParameters & parameters,
  double elbow_gain, bool compensate_j2)
{
  if (trajectory.points.size() != 1 || (!compensate_j2 && !parameters.has_backlash())) {return;}
  const auto & end = trajectory.points.front();
  if (end.positions.size() != start.size()) {return;}
  for (size_t i = 0; i < start.size(); ++i) {
    // 反馈在容差带内时，保留写入层逐轴截断所形成的原路径。
    if (start[i] < lower[i] || start[i] > upper[i] ||
      !(end.positions[i] >= lower[i] && end.positions[i] <= upper[i])) {return;}
  }
  const double seconds = rclcpp::Duration(end.time_from_start).seconds();
  // 即使 J3 起点只略高于零位，也要独立计入穿过回差区的那段行程。
  std::vector<std::pair<double, double>> edges;
  const auto & band = parameters.backlash.front();
  if (parameters.has_backlash() && band.motor == 2 && elbow_gain != 0.0 &&
    start[2] != end.positions[2])
  {
    for (double edge : {band.lower / elbow_gain, band.upper / elbow_gain}) {
      const double t = (edge - start[2]) / (end.positions[2] - start[2]);
      if (t > 0.0 && t < 1.0) {edges.emplace_back(t, edge);}
    }
    std::sort(edges.begin(), edges.end());
  }
  edges.emplace_back(1.0, end.positions[2]);
  // 按 J2 标定曲线约 2° 的采样间距细分，避免打包端的最大逆斜率支配全程。
  // 实际限速仍取每个子区间的连续导数上界，不用端点平均速度。
  constexpr double shoulder_step = 2.0 * M_PI / 180.0;
  const double travel = std::abs(end.positions[1] - start[1]);
  std::vector<trajectory_msgs::msg::JointTrajectoryPoint> cuts;
  double before = 0.0;
  for (const auto & [until, elbow] : edges) {
    const double steps = std::ceil((until - before) * travel / shoulder_step);
    const int count = compensate_j2 ? static_cast<int>(std::clamp(steps, 1.0, 128.0)) : 1;
    for (int k = 1; k <= count; ++k) {
      if (k == count && until == 1.0) {break;}
      const double t = before + (until - before) * k / count;
      if (std::min(t, 1.0 - t) * seconds < 1e-9) {continue;}
      trajectory_msgs::msg::JointTrajectoryPoint cut;
      for (size_t i = 0; i < start.size(); ++i) {
        cut.positions.push_back(start[i] + t * (end.positions[i] - start[i]));
      }
      if (k == count) {cut.positions[2] = elbow;}
      cut.time_from_start = trajectory_duration(t * seconds);
      cuts.push_back(std::move(cut));
    }
    before = until;
  }
  if (!cuts.empty()) {
    cuts.push_back(end);
    trajectory.points.swap(cuts);
  }
}

// 本轴坐标不含 J2 耦合。J3 为线性，腕部在 [-π, π] 内单调，故可用区间
// 相交判定排除全程为零的补偿。两端都在区外但跨越整个区间时仍需预留。
static pi_arm_transmission::Vector6 backlash_reserve(
  const pi_arm_transmission::CableKinematics & cable, const pi_arm_transmission::Matrix6 & gain,
  const std::vector<double> & start, const pi_arm_transmission::Vector6 & end)
{
  pi_arm_transmission::Vector6 extra{};
  if (!cable.parameters().has_backlash()) {return extra;}
  const auto self = [&cable](const auto & joints) {
      pi_arm_transmission::Vector6 q{}, output{};
      std::copy(joints.begin(), joints.end(), q.begin());
      q[1] = 0.0;
      if (!cable.joint_to_output_position(q, output)) {
        throw std::runtime_error("invalid backlash coordinates");
      }
      return output;
    };
  const auto a = self(start), b = self(end);
  const bool monotone_wrist = std::max({std::abs(start[3]), std::abs(start[4]),
    std::abs(end[3]), std::abs(end[4])}) <= M_PI;
  for (const auto & band : cable.parameters().backlash) {
    const auto i = band.motor;
    if (std::min(start[1], end[1]) >= band.shoulder_end) {continue;}
    if ((i == 2 || monotone_wrist) &&
      (std::max(a[i], b[i]) <= band.lower || std::min(a[i], b[i]) >= band.upper)) {continue;}
    // 区内维持收紧和肩部退坡的最坏速度上界，不能按覆盖比例摊薄瞬时峰值。
    for (size_t j = 2; j <= 4; ++j) {
      extra[i] += std::abs(gain[i][j] * (end[j] - start[j]));
    }
    extra[i] += band.shoulder_slope * std::abs(end[1] - start[1]);
  }
  return extra;
}

double retime_trajectory(
  trajectory_msgs::msg::JointTrajectory & trajectory,
  std::vector<double> previous,
  const std::map<std::string, JointLimits> & joint_limits,
  const pi_arm_transmission::CableKinematics & cable,
  const pi_arm_transmission::Vector6 & protocol_ratios,
  double output_speed, const pi_arm_transmission::J2Prediction * j2,
  pi_arm_transmission::CableMotion::History history)
{
  validate_direct_positions(joint_limits, trajectory.joint_names, previous, "trajectory start", true);
  pi_arm_transmission::Vector6 lower{}, upper{};
  if (previous.size() != lower.size()) {throw std::runtime_error("trajectory requires six joints");}
  for (size_t i = 0; i < lower.size(); ++i) {
    const auto & bounds = joint_limits.at(trajectory.joint_names[i]);
    lower[i] = bounds.lower;
    upper[i] = bounds.upper;
  }
  pi_arm_transmission::Matrix6 gain{};
  cable.jacobian({}, gain);
  split_compensated_move(
    trajectory, previous, lower, upper, cable.parameters(), gain[2][2], j2 != nullptr);
  int64_t old_time_ns = 0, new_time_ns = 0;
  double phi2 = 0.0;
  for (auto & point : trajectory.points) {
    validate_direct_positions(joint_limits, trajectory.joint_names, point.positions, "trajectory target");
    pi_arm_transmission::Vector6 target{};
    for (size_t i = 0; i < target.size(); ++i) {
      target[i] = std::clamp(point.positions[i], lower[i], upper[i]);
      point.positions[i] = target[i];
    }
    validate_output_segment(previous, target, lower, upper, cable);
    const pi_arm_transmission::CableMotion motion(cable, j2, history);
    pi_arm_transmission::Vector6 output{};
    if (!motion.joint_to_output_position(target, output)) {
      throw std::runtime_error("invalid cable target");
    }
    phi2 = output[1];
    const auto & can2 = cable.parameters().output_limits[1];
    if (phi2 < can2.lower_position_rad - cable.parameters().output_limit_tolerance_rad ||
      phi2 > can2.upper_position_rad + cable.parameters().output_limit_tolerance_rad)
    {
      throw std::runtime_error("compensated CAN2 target exceeds output limits");
    }
    if (cable.parameters().has_backlash() && !cable.check_output_position_limits(output)) {
      throw std::runtime_error("compensated trajectory target exceeds output limits");
    }
    history = motion.observed(output);
    auto & stamp = point.time_from_start;
    const int64_t time_ns = int64_t{stamp.sec} * kNsPerSecond + stamp.nanosec;
    double duration = 0.001;
    const auto reserve = backlash_reserve(cable, gain, previous, target);
    for (size_t i = 0; i < 6; ++i) {
      double distance_bound = reserve[i];
      for (size_t j = 0; j < 6; ++j) {
        distance_bound += std::abs(gain[i][j]) * std::abs(point.positions[j] - previous[j]);
      }
      if (i == 1) {distance_bound *= motion.inverse_gain_bound(previous[1], target[1]);}
      const double encoded_speed = std::min(65535.0, std::floor(
          output_speed * 180.0 / M_PI * protocol_ratios[i] + 1e-10));
      if (encoded_speed < 1.0) {throw std::runtime_error("output speed below protocol resolution");}
      const double effective_speed = encoded_speed / protocol_ratios[i] * M_PI / 180.0;
      duration = std::max(duration, distance_bound / effective_speed);
      duration = std::max(duration, std::abs(point.positions[i] - previous[i]) /
        joint_limits.at(trajectory.joint_names[i]).velocity);
    }
    // 只提供位置点，让 JTC 做线性插值，避免样条过冲越过标准限位。
    // 腕部用 |J(0)| 包络，CAN2 还要乘本段补偿曲线的最大逆斜率。
    point.velocities.clear();
    point.accelerations.clear();
    point.effort.clear();
    // 限速计算得到的是最短时间。逐段向上取整，再累计整数纳秒，避免截短任何一段。
    const double required_ns = std::ceil(duration * kNsPerSecond);
    if (!std::isfinite(required_ns) || required_ns > kMaxDurationNs) {
      throw std::runtime_error("trajectory duration exceeds the ROS duration range");
    }
    new_time_ns += std::max(time_ns - old_time_ns, static_cast<int64_t>(required_ns));
    if (new_time_ns > kMaxDurationNs) {
      throw std::runtime_error("trajectory duration exceeds the ROS duration range");
    }
    stamp.sec = static_cast<int32_t>(new_time_ns / kNsPerSecond);
    stamp.nanosec = static_cast<uint32_t>(new_time_ns % kNsPerSecond);
    old_time_ns = time_ns;
    previous = point.positions;
  }
  return phi2;
}

}  // namespace pi_arm_manager
