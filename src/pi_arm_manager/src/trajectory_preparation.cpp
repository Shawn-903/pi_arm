#include "trajectory_preparation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "rclcpp/duration.hpp"

namespace pi_arm_manager
{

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
    const int64_t t = int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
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
  std::array<double, 7> times{};
  size_t count = 0;
  for (size_t i = 0; i < end.size(); ++i) {
    previous[i] = std::clamp(start[i], lower[i], upper[i]);
    if (start[i] != previous[i] && start[i] != end[i]) {
      times[count++] = (previous[i] - start[i]) / (end[i] - start[i]);
    }
  }
  // 容差区的反馈开始向内运动时，写入层会逐轴截到标准限位。
  // 每个关节进入标准范围的时刻都是实际路径的折点。
  times[count++] = 1.0;
  std::sort(times.begin(), times.begin() + count);
  for (size_t k = 0; k < count; ++k) {
    auto next = end;
    if (times[k] < 1.0) {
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

void retime_trajectory(
  trajectory_msgs::msg::JointTrajectory & trajectory,
  std::vector<double> previous,
  const std::map<std::string, JointLimits> & joint_limits,
  const pi_arm_transmission::CableKinematics & cable,
  const pi_arm_transmission::Vector6 & protocol_ratios,
  double output_speed)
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
  double old_time = 0.0, new_time = 0.0;
  for (auto & point : trajectory.points) {
    validate_direct_positions(joint_limits, trajectory.joint_names, point.positions, "trajectory target");
    pi_arm_transmission::Vector6 target{};
    for (size_t i = 0; i < target.size(); ++i) {
      target[i] = std::clamp(point.positions[i], lower[i], upper[i]);
      point.positions[i] = target[i];
    }
    validate_output_segment(previous, target, lower, upper, cable);
    const double time = rclcpp::Duration(point.time_from_start).seconds();
    double duration = std::max(0.001, time - old_time);
    for (size_t i = 0; i < 6; ++i) {
      double distance_bound = 0.0;
      for (size_t j = 0; j < 6; ++j) {
        distance_bound += std::abs(gain[i][j]) * std::abs(point.positions[j] - previous[j]);
      }
      const double encoded_speed = std::min(65535.0, std::floor(
          output_speed * 180.0 / M_PI * protocol_ratios[i] + 1e-10));
      if (encoded_speed < 1.0) {throw std::runtime_error("output speed below protocol resolution");}
      const double effective_speed = encoded_speed / protocol_ratios[i] * M_PI / 180.0;
      duration = std::max(duration, distance_bound / effective_speed);
      duration = std::max(duration, std::abs(point.positions[i] - previous[i]) /
        joint_limits.at(trajectory.joint_names[i]).velocity);
    }
    // 只提供位置点，让 JTC 做线性插值，避免样条过冲越过标准限位。
    // |J(0)| 给出每个线性段的输出轴速度上界，也覆盖采用正弦模型的腕部通道。
    point.velocities.clear();
    point.accelerations.clear();
    point.effort.clear();
    new_time += duration;
    point.time_from_start = trajectory_duration(new_time);
    old_time = time;
    previous = point.positions;
  }
}

}  // namespace pi_arm_manager
