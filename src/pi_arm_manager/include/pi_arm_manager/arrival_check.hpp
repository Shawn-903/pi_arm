#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace pi_arm_manager
{

class ArrivalWindow
{
public:
  static constexpr std::size_t axes = 6;
  static constexpr double max_gap_sec = 0.25;

  ArrivalWindow(double duration, double tolerance, double max_span, double max_drift)
  : duration_(duration), tolerance_(tolerance), max_span_(max_span), max_drift_(max_drift) {}

  void reset(const char * reason = "waiting for fresh feedback", int axis = -1)
  {
    samples_.clear();
    last_independent_ = -std::numeric_limits<double>::infinity();
    reason_ = reason;
    axis_ = axis;
  }

  bool reached() const {return reason_ == nullptr;}
  double duration() const {return duration_;}
  bool violated() const {return axis_ >= 0;}

  std::string blocker() const
  {
    if (reached()) {return {};}
    return axis_ < 0 ? reason_ : "J" + std::to_string(axis_ + 1) + " " + reason_;
  }

  // time 是硬件快照时刻，oldest_age 是六轴所用反馈中最旧一项的年龄。
  void update(double time, double oldest_age, const std::vector<double> & errors,
    const std::vector<double> & velocities, bool holding = false)
  {
    if (!std::isfinite(time) || !std::isfinite(oldest_age) || oldest_age < 0.0 ||
      oldest_age > max_gap_sec || errors.size() != axes || velocities.size() != axes)
    {
      reset();
      return;
    }
    for (std::size_t i = 0; i < axes; ++i) {
      if (!std::isfinite(errors[i]) || !std::isfinite(velocities[i])) {
        reset("invalid joint feedback", i);
        return;
      }
      if (std::abs(errors[i]) > tolerance_) {
        reset("outside position tolerance", i);
        return;
      }
    }
    if (!samples_.empty()) {
      const double gap = time - samples_.back().time;
      if (gap < 0.0 || gap > max_gap_sec) {
        reset();
      } else if (gap == 0.0) {
        return;
      }
    }
    // 保留每帧的角度波动，六轴都更新过的快照才计入独立样本数。
    const bool independent = time - last_independent_ > oldest_age;
    if (independent) {last_independent_ = time;}
    Sample sample{time, independent, {}, {}};
    std::copy(errors.begin(), errors.end(), sample.errors.begin());
    std::copy(velocities.begin(), velocities.end(), sample.velocities.begin());
    samples_.push_back(sample);
    while (samples_.size() > 1 && samples_[1].time <= time - duration_) {
      samples_.pop_front();
    }
    reason_ = "insufficient continuous feedback";
    axis_ = -1;
    const bool complete = time - samples_.front().time >= duration_ &&
      std::count_if(samples_.begin(), samples_.end(), [](const Sample & s) {return s.independent;}) >= 4;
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
      double low = samples_.front().errors[i], high = low, covariance = 0.0;
      double min_speed = samples_.front().velocities[i], max_speed = min_speed;
      for (const auto & s : samples_) {
        low = std::min(low, s.errors[i]);
        high = std::max(high, s.errors[i]);
        covariance += ((s.time - origin) - mean_time) * (s.errors[i] - samples_.front().errors[i]);
        min_speed = std::min(min_speed, s.velocities[i]);
        max_speed = std::max(max_speed, s.velocities[i]);
      }
      axis_ = static_cast<int>(i);
      if (high - low > max_span_) {reason_ = "position span exceeds limit"; return;}
      if (!complete) {continue;}
      // 小台阶位于窗口中间时，拟合斜率可超过实际跨度对应的平均速度。
      // 同时检查跨度，避免把一个量化台阶当成持续漂移。
      if (high - low > max_drift_ * duration_ + 1e-12 &&
        std::abs(covariance) > max_drift_ * time_variance)
      {
        reason_ = "position is drifting";
        return;
      }
      if (min_speed > max_drift_ || max_speed < -max_drift_) {
        reason_ = "sustained velocity in one direction";
        return;
      }
    }
    if (complete) {reason_ = nullptr;}
    axis_ = -1;
  }

private:
  struct Sample
  {
    double time;
    bool independent;
    std::array<double, axes> errors, velocities;
  };

  double duration_, tolerance_, max_span_, max_drift_;
  std::deque<Sample> samples_;
  double last_independent_ = -std::numeric_limits<double>::infinity();
  const char * reason_ = "waiting for fresh feedback";
  int axis_ = -1;
};

// 会话内沿用到位窗口，短暂运动标志单独观察。异常保留到会话结束，
// 避免两次 ROS 状态发布之间发生的位移被后续正常反馈覆盖。
class SessionHold
{
public:
  SessionHold(ArrivalWindow window, const std::vector<std::string> & names,
    const std::vector<double> & target)
  : window_(std::move(window)), names_(names), target_(target) {}

  void fail(const std::string & reason)
  {
    if (error_.empty()) {error_ = reason;}
  }
  const std::string & error() const {return error_;}

  void update(double time, double oldest_age, const std::vector<std::string> & names,
    const std::vector<double> & positions, const std::vector<double> & velocities, bool moving)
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
    window_.update(time, oldest_age, errors_, velocities, true);
    if (window_.violated()) {fail(window_.blocker());}
    if (!moving) {
      moving_since_.reset();
    } else if (!moving_since_) {
      moving_since_ = time;
    } else if (time - *moving_since_ >= window_.duration()) {
      fail("continuous motion during hold");
    }
  }

private:
  ArrivalWindow window_;
  std::vector<std::string> names_;
  std::vector<double> target_;
  std::vector<double> errors_ = std::vector<double>(ArrivalWindow::axes);
  std::optional<double> last_, moving_since_;
  std::string error_;
};

}  // namespace pi_arm_manager
