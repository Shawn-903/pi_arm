#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace pi_arm_hardware
{

// 根据位置变化和持续速度判断运动，对运动标志进行时间防抖。
// 输入位置/速度保持原值；时间使用单调时钟记录的传感器回包时刻，单位秒，
// 以便重复读取同一缓存时保留原有证据时间。
class MotionDetector
{
public:
  static constexpr double position_window_sec = 0.5;
  static constexpr double position_confirm_sec = 0.04;
  static constexpr double speed_confirm_sec = 0.15;
  static constexpr double settle_sec = 0.3;
  static constexpr double max_sample_gap_sec = 0.25;
  static constexpr double output_span_rad = 0.02 * 3.14159265358979323846 / 180.0;

  void reset() { *this = MotionDetector{}; }

  bool update(
    double position, double position_time, double speed, double speed_time,
    double now, bool fresh, double position_deadband, double speed_threshold,
    double span_limit = output_span_rad)
  {
    if (!fresh || !std::isfinite(position) || !std::isfinite(speed) ||
      !std::isfinite(position_time) || !std::isfinite(speed_time) || !std::isfinite(now) ||
      !std::isfinite(position_deadband) || position_deadband < 0.0 ||
      !std::isfinite(span_limit) || span_limit < 0.0 ||
      !std::isfinite(speed_threshold) || speed_threshold < 0.0 ||
      position_time > now || speed_time > now ||
      now - position_time > max_sample_gap_sec || now - speed_time > max_sample_gap_sec)
    {
      reset();
      return true;  // Unknown cannot establish stationary feedback.
    }
    if (initialized_ && (position_time < position_time_ || speed_time < speed_time_ ||
      position_time - position_time_ > max_sample_gap_sec ||
      speed_time - speed_time_ > max_sample_gap_sec))
    {
      reset();
    }
    if (!initialized_) {
      initialized_ = true;
      position_time_ = position_time;
      speed_time_ = speed_time;
      last_motion_time_ = std::max(position_time, speed_time);
      history_.push_back({position_time, position});
      speed_evidence_.update(speed_sign(speed, speed_threshold), speed_time, speed_confirm_sec);
      return true;  // Require fresh observations before first reporting still.
    }

    if (position_time > position_time_) {
      position_time_ = position_time;
      // Retain one reference at/before the window boundary.
      while (history_.size() > 1 &&
        history_[1].time <= position_time - position_window_sec)
      {
        history_.pop_front();
      }
      const double elapsed = position_time - history_.front().time;
      history_.push_back({position_time, position});
      // A net first-to-last displacement can miss oscillation with the same
      // period as the window. Use its span, discarding one extreme at either
      // end so a single bad position sample cannot establish motion.
      double low = std::numeric_limits<double>::infinity(), second_low = low;
      double high = -low, second_high = high;
      for (const auto & observation : history_) {
        const double value = observation.position;
        if (value <= low) {second_low = low; low = value;}
        else if (value < second_low) {second_low = value;}
        if (value >= high) {second_high = high; high = value;}
        else if (value > second_high) {second_high = value;}
      }
      const double displacement = history_.size() >= 4 ? second_high - second_low : 0.0;
      const double threshold = std::max(position_deadband, speed_threshold * elapsed);
      const bool beyond_ticks = speed_sign(displacement, threshold) != 0;
      const bool excursion = beyond_ticks && speed_sign(displacement, span_limit) != 0;
      const bool drift = beyond_ticks && !excursion &&
        directed_drift(second_low, second_high, speed_threshold);
      const bool confirmed = position_evidence_.update(
        excursion || drift ? 1 : 0, position_time, position_confirm_sec);
      // 位置跨度已覆盖 500 ms。旧位移留在窗口内时，不能逐帧重启停稳计时。
      if (confirmed && (!position_active_ || drift)) {
        last_motion_time_ = std::max(last_motion_time_, position_time);
      }
      position_active_ = confirmed;
    }
    if (speed_time > speed_time_) {
      speed_time_ = speed_time;
      if (speed_evidence_.update(speed_sign(speed, speed_threshold), speed_time, speed_confirm_sec)) {
        last_motion_time_ = std::max(last_motion_time_, speed_time);
      }
    }
    return position_active_ || std::min(position_time, speed_time) - last_motion_time_ < settle_sec;
  }

private:
  // 低速时协议速度可能量化为零。用完整窗口的趋势区分持续漂移和小幅往返。
  bool directed_drift(double low, double high, double speed_threshold) const
  {
    if (history_.back().time - history_.front().time + 1e-12 < position_window_sec) {
      return false;
    }
    double t = 0, x = 0, tt = 0, tx = 0, xx = 0;
    for (const auto & sample : history_) {
      const double dt = sample.time - history_.front().time;
      const double dx = std::clamp(sample.position, low, high) - low;
      t += dt;
      x += dx;
      tt += dt * dt;
      tx += dt * dx;
      xx += dx * dx;
    }
    const double count = history_.size();
    tt -= t * t / count;
    tx -= t * x / count;
    xx -= x * x / count;
    // 拟合斜率超过速度阈值，且线性趋势能解释至少 90% 的位置变化。
    return std::abs(tx) > speed_threshold * tt && tx * tx >= 0.90 * tt * xx;
  }

  static int speed_sign(double value, double threshold)
  {
    // Avoid a floating-point roundoff turning exactly two encoder ticks into
    // displacement evidence. This epsilon is far below encoder resolution.
    return std::abs(value) > threshold + 1e-12 ? (value > 0.0 ? 1 : -1) : 0;
  }

  struct Evidence
  {
    int sign{0};
    double since{0.0};
    bool update(int direction, double time, double duration)
    {
      if (direction != sign) {sign = direction; since = time;}
      return sign != 0 && time - since + 1e-12 >= duration;
    }
  };
  struct Observation {double time; double position;};
  std::deque<Observation> history_;
  Evidence position_evidence_, speed_evidence_;
  bool initialized_{false};
  bool position_active_{false};
  double position_time_{0.0}, speed_time_{0.0}, last_motion_time_{0.0};
};

}  // namespace pi_arm_hardware
