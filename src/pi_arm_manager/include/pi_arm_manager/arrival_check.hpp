#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <iomanip>
#include <limits>
#include <optional>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

namespace pi_arm_manager
{

// 电机按当前绳索模型的输出轴顺序排列。
struct SettlingFeedback
{
  struct Motor
  {
    int id{0};
    bool moving{false};
    double position{0.0};
    double speed{0.0};
    double joint_gain{0.0};
  };
  std::array<Motor, 6> motors{};
  std::array<bool, 6> moving_joints{};
  double still_speed{0.0};
};

class ArrivalWindow
{
public:
  static constexpr std::size_t axes = 6;
  static constexpr double max_gap_sec = 0.25;

  ArrivalWindow(double duration, double tolerance, double max_span, double max_drift)
  : duration_(duration), tolerance_(tolerance), max_span_(max_span), max_drift_(max_drift) {}

  void reset(const char * reason = "waiting for fresh feedback", int axis = -1)
  {
    // 出错时保留现场供记录。下一帧从空窗口开始判定。
    restart_ = true;
    last_independent_ = -std::numeric_limits<double>::infinity();
    reason_ = reason;
    axis_ = axis;
    motor_id_.reset();
    reversals_.fill(false);
    motion_blocker_.clear();
  }

  bool reached() const {return reason_ == nullptr;}
  bool settled() const {return reached() && motion_blocker_.empty();}
  const std::array<bool, axes> & reversals() const {return reversals_;}
  const std::string & motion_blocker() const {return motion_blocker_;}
  double duration() const {return duration_;}
  bool violated() const {return axis_ >= 0;}
  std::optional<double> last_time() const
  {
    if (restart_ || samples_.empty()) {return std::nullopt;}
    return samples_.back().time;
  }

  void write_trace(std::ostream & out) const
  {
    out << std::setprecision(17) << " samples=" << samples_.size()
        << " duration_s=" << duration_ << " tolerance_rad=" << tolerance_
        << " span_rad=" << max_span_ << " drift_rad_s=" << max_drift_
        << "\nstamp_s,oldest_age_s,independent,first_moving_joint,"
        "error_rad[6],velocity_rad_s[6],motor[id,moving,output_rad,speed_rad_s,gain]x6";
    for (const auto & s : samples_) {
      out << '\n' << s.time << ',' << s.oldest_age << ',' << s.independent << ',' << s.moving_joint;
      for (double e : s.errors) {out << ',' << e;}
      for (double v : s.velocities) {out << ',' << v;}
      for (const auto & m : s.motors) {
        out << ',' << m.id << ',' << m.moving << ',' << m.position << ',' << m.speed << ',' << m.joint_gain;
      }
    }
  }

  std::string blocker() const
  {
    if (reached()) {return motion_blocker_;}
    if (motor_id_) {return "CAN" + std::to_string(*motor_id_) + " " + reason_;}
    return axis_ < 0 ? reason_ : "J" + std::to_string(axis_ + 1) + " " + reason_;
  }

  // time 是硬件快照时刻，oldest_age 是六轴所用反馈中最旧一项的年龄。
  void update(double time, double oldest_age, const std::vector<double> & errors,
    const std::vector<double> & velocities, bool holding = false,
    const SettlingFeedback & feedback = {})
  {
    if (!std::isfinite(time) || !std::isfinite(oldest_age) || oldest_age < 0.0 ||
      oldest_age > max_gap_sec || errors.size() != axes || velocities.size() != axes)
    {
      reset();
      return;
    }
    int outside = -1;
    for (std::size_t i = 0; i < axes; ++i) {
      if (!std::isfinite(errors[i]) || !std::isfinite(velocities[i])) {
        reset("invalid joint feedback", i);
        return;
      }
      if (outside < 0 && std::abs(errors[i]) > tolerance_) {outside = static_cast<int>(i);}
    }
    if (!restart_ && !samples_.empty()) {
      const double gap = time - samples_.back().time;
      if (gap < 0.0 || gap > max_gap_sec) {
        reset();
      } else if (gap == 0.0) {
        if (outside >= 0) {reset("outside position tolerance", outside);}
        return;
      }
    }
    if (restart_) {
      samples_.clear();
      restart_ = false;
    }
    // 保留每帧的角度波动，六轴都更新过的快照才计入独立样本数。
    const bool independent = time - last_independent_ > oldest_age;
    if (independent) {last_independent_ = time;}
    const auto & flags = feedback.moving_joints;
    const auto moving = std::find(flags.begin(), flags.end(), true);
    const int first = moving == flags.end() ? 0 : static_cast<int>(moving - flags.begin()) + 1;
    Sample sample{time, oldest_age, independent, first, outside, {}, {}, feedback.motors};
    std::copy(errors.begin(), errors.end(), sample.errors.begin());
    std::copy(velocities.begin(), velocities.end(), sample.velocities.begin());
    samples_.push_back(sample);
    while (samples_.size() > 1 && samples_[1].time <= time - duration_) {
      samples_.pop_front();
    }
    reason_ = "insufficient continuous feedback";
    axis_ = -1;
    motor_id_.reset();
    reversals_.fill(false);
    motion_blocker_.clear();
    // 保留连续超差的所有帧。最后一次超差退出窗口后，才有完整的到位证据。
    for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
      if (it->outside >= 0) {
        reason_ = "outside position tolerance";
        axis_ = it->outside;
        return;
      }
    }
    const bool complete = time - samples_.front().time >= duration_ &&
      std::count_if(samples_.begin(), samples_.end(), [](const Sample & s) {return s.independent;}) >= 4;
    const bool measured = std::all_of(feedback.motors.begin(), feedback.motors.end(),
      [](const auto & m) {return m.id > 0;});
    // 保持中一旦已有样本证明发生位移，可立即报告，无需等满一个窗口。
    if (!complete && !holding) {return;}

    // 用相对时间作最小二乘拟合，避免 UTC 时间戳的量级影响慢漂移计算。
    const double origin = samples_.front().time;
    double mean_time = 0.0;
    for (const auto & s : samples_) {mean_time += s.time - origin;}
    mean_time /= samples_.size();
    double time_variance = 0.0;
    for (const auto & s : samples_) {
      const double dt = (s.time - origin) - mean_time;
      time_variance += dt * dt;
    }
    for (std::size_t i = 0; i < axes; ++i) {
      MotionStats joint;
      for (const auto & s : samples_) {
        joint.add(s.time - origin - mean_time, s.errors[i], s.velocities[i]);
      }
      axis_ = static_cast<int>(i);
      if (joint.span() > max_span_) {reason_ = "position span exceeds limit"; return;}
      // 单帧标志只有在完整窗口内实测到有界往返时才能解释。六路输出轴仍逐一核验。
      if (flags[i]) {
        reversals_[i] = complete && measured && joint.reversing();
        if (!reversals_[i] && motion_blocker_.empty()) {
          motion_blocker_ = "J" + std::to_string(i + 1) + " motion flag not clear";
        }
      }
      if (!complete) {continue;}
      if (joint.drifting(max_drift_, duration_, time_variance)) {
        reason_ = "position is drifting";
        return;
      }
      if (joint.sustained_speed(max_drift_)) {
        reason_ = "sustained velocity in one direction";
        return;
      }
    }
    if (complete) {
      reason_ = nullptr;
      for (std::size_t i = 0; i < axes; ++i) {
        const auto & motor = feedback.motors[i];
        if (!motor.id && !motor.moving) {continue;}
        const auto * fault = motor_fault(i, feedback.still_speed, mean_time, time_variance);
        if (fault) {
          reason_ = fault;
          axis_ = static_cast<int>(i);
          motor_id_ = motor.id;
          return;
        }
      }
    }
    axis_ = -1;
  }

private:
  struct MotionStats
  {
    double low = std::numeric_limits<double>::infinity(), high = -low;
    double min_speed = std::numeric_limits<double>::infinity(), max_speed = -min_speed;
    double first = 0.0, sum = 0.0, squares = 0.0, covariance = 0.0;
    double previous = 0.0, travel = 0.0;
    int direction = 0, turns = 0;
    std::size_t count = 0;

    void add(double centered_time, double position, double speed)
    {
      if (count++ == 0) {first = previous = position;}
      const double delta = position - previous;
      if (std::abs(delta) > 1e-12) {
        const int sign = delta > 0.0 ? 1 : -1;
        if (direction && direction != sign) {++turns;}
        direction = sign;
        travel += std::abs(delta);
      }
      previous = position;
      low = std::min(low, position);
      high = std::max(high, position);
      min_speed = std::min(min_speed, speed);
      max_speed = std::max(max_speed, speed);
      const double dx = position - first;
      sum += dx;
      squares += dx * dx;
      covariance += centered_time * dx;
    }
    double span() const {return high - low;}
    // 至少两次换向且累计行程覆盖两倍跨度，排除单向位移、孤立跳变和恒定标志。
    bool reversing() const {return turns >= 2 && travel >= 2.0 * span();}
    bool sustained_speed(double limit) const {return min_speed > limit || max_speed < -limit;}

    bool drifting(double limit, double duration, double time_variance) const
    {
      // 窗口边缘的一次跳变也能产生较大斜率。沿用驱动的 R² 判据，检查整段趋势。
      const double variance = squares - sum * sum / count;
      return span() > limit * duration + 1e-12 &&
             std::abs(covariance) > limit * time_variance &&
             covariance * covariance >= 0.90 * time_variance * variance;
    }
  };

  struct Sample
  {
    double time, oldest_age;
    bool independent;
    int moving_joint, outside;
    std::array<double, axes> errors, velocities;
    std::array<SettlingFeedback::Motor, axes> motors;
  };

  // 到位和保持共用同一窗口。检查实测行程与持续运动，允许量化速度脉冲和不规则的小幅波动。
  const char * motor_fault(
    std::size_t axis, double still_speed, double mean_time, double time_variance) const
  {
    const int id = samples_.back().motors[axis].id;
    if (id <= 0 || still_speed < 0.0 || !std::isfinite(still_speed)) {return "invalid motor feedback";}
    MotionStats output;
    double gain = 0.0;
    for (const auto & sample : samples_) {
      const auto & motor = sample.motors[axis];
      if (motor.id != id || !std::isfinite(motor.position) || !std::isfinite(motor.speed) ||
        !std::isfinite(motor.joint_gain) || motor.joint_gain <= 0.0) {return "invalid motor feedback";}
      gain = std::max(gain, motor.joint_gain);
      output.add(sample.time - samples_.front().time - mean_time, motor.position, motor.speed);
    }
    if (output.span() * gain > max_span_) {return "projected span exceeds limit";}
    if (output.sustained_speed(still_speed)) {return "sustained velocity";}
    if (output.drifting(still_speed, duration_, time_variance)) {return "output is drifting";}
    return nullptr;
  }

  double duration_, tolerance_, max_span_, max_drift_;
  std::deque<Sample> samples_;
  std::array<bool, axes> reversals_{};
  bool restart_{false};
  double last_independent_ = -std::numeric_limits<double>::infinity();
  const char * reason_ = "waiting for fresh feedback";
  std::string motion_blocker_;
  int axis_ = -1;
  std::optional<int> motor_id_;
};

// 会话内沿用到位窗口，短暂运动标志单独观察。异常保留到会话结束，
// 避免两次 ROS 状态发布之间发生的位移被后续正常反馈覆盖。
class SessionHold
{
public:
  SessionHold(ArrivalWindow window, const std::vector<std::string> & names,
    const std::vector<double> & target)
  : window_(std::move(window)), from_arrival_(window_.settled()), names_(names), target_(target),
    last_(window_.last_time()) {}

  void fail(const std::string & reason)
  {
    if (error_.empty()) {error_ = reason;}
  }
  const std::string & error() const {return error_;}
  const ArrivalWindow & window() const {return window_;}
  bool from_arrival() const {return from_arrival_;}
  bool settled() const {return from_arrival_ && error_.empty() && window_.settled();}

  void update(double time, double oldest_age, const std::vector<std::string> & names,
    const std::vector<double> & positions, const std::vector<double> & velocities,
    const SettlingFeedback & feedback, bool idle = false)
  {
    if (!error_.empty()) {return;}
    if (names != names_ || names.size() != ArrivalWindow::axes ||
      positions.size() != ArrivalWindow::axes || target_.size() != ArrivalWindow::axes ||
      velocities.size() != ArrivalWindow::axes || !std::isfinite(time) ||
      !std::isfinite(oldest_age) || oldest_age < 0.0 || oldest_age > ArrivalWindow::max_gap_sec ||
      (last_ && (time < *last_ || time - *last_ > ArrivalWindow::max_gap_sec)))
    {
      fail("invalid or interrupted hold feedback");
      return;
    }
    last_ = time;
    for (std::size_t i = 0; i < ArrivalWindow::axes; ++i) {
      errors_[i] = target_[i] - positions[i];
    }
    window_.update(time, oldest_age, errors_, velocities, true, feedback);
    // 空闲时继续跟踪同一目标。超差立即禁止启动，恢复后须重新积累完整窗口。
    // 会话内的异常仍然锁存，防止程序自行越过异常步骤。
    if (idle) {return;}
    if (window_.violated()) {fail(window_.blocker()); return;}
    // 首次运动前仍以原始标志检查静止。到位后的电机标志只用于诊断。
    std::string blocker = window_.motion_blocker();
    if (!from_arrival_ && blocker.empty()) {
      const auto & flags = feedback.moving_joints;
      const auto moving = std::find(flags.begin(), flags.end(), true);
      if (moving != flags.end()) {
        blocker = "J" + std::to_string(moving - flags.begin() + 1) + " motion flag not clear";
      }
    }
    if (!from_arrival_ && blocker.empty()) {
      for (const auto & m : feedback.motors) {
        if (m.moving) {blocker = "CAN" + std::to_string(m.id) + " motion flag not clear"; break;}
      }
    }
    if (blocker.empty()) {
      moving_since_.reset();
    } else if (!moving_since_) {
      moving_since_ = time;
    } else if (time - *moving_since_ >= window_.duration()) {
      fail("continuous motion during hold: " + blocker);
    }
  }

private:
  ArrivalWindow window_;
  bool from_arrival_;
  std::vector<std::string> names_;
  std::vector<double> target_;
  std::vector<double> errors_ = std::vector<double>(ArrivalWindow::axes);
  std::optional<double> last_, moving_since_;
  std::string error_;
};

}  // namespace pi_arm_manager
