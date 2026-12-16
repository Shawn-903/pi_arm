#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace pi_arm_transmission
{

// 每个反馈流独立保存历史。反求电机位置、预览和编码试算只读取历史。
class J2Prediction
{
public:
  using Points = std::vector<std::array<double, 2>>;
  struct History
  {
    double x{0.0};
    double weight{0.5};
    bool valid{false};
  };

  J2Prediction(const Points & increasing, const Points & decreasing, double reversal_travel_deg)
  : up_(increasing, true), down_(decreasing), travel_(reversal_travel_deg)
  {
    if (!std::isfinite(travel_) || travel_ <= 0.0 ||
      increasing.front() != std::array<double, 2>{0.0, 0.0} ||
      increasing.back()[0] != increasing.back()[1] ||
      down_.first <= up_.first || down_.last >= up_.last)
    {
      throw std::invalid_argument("invalid J2 reference or reversal travel");
    }
    build_bounds(increasing, decreasing);
  }

  static constexpr double degrees = 180.0 / 3.14159265358979323846;

  History advance(double x, const History & h) const noexcept
  {
    if (!std::isfinite(x)) {return {};}
    if (x <= up_.first) {return {x, 0.0, true};}
    if (x >= up_.last) {return {x, 1.0, true};}
    return {x, h.valid ? std::clamp(h.weight + (h.x - x) / travel_, 0.0, 1.0) : 0.5, true};
  }

  // manager 从同一帧的输出轴和已补偿关节角恢复权重，避免低频订阅遗漏换向。
  History from_feedback(double x, double q) const noexcept
  {
    auto h = advance(x, {});
    if (!h.valid || !std::isfinite(q)) {return {};}
    if (x <= up_.first || x >= up_.last) {return h;}
    const auto pair = branches(x);
    const double gap = pair[1] - pair[0];
    if (std::abs(gap) > 1e-12) {h.weight = std::clamp((q - pair[0]) / gap, 0.0, 1.0);}
    return h;
  }

  double predict_deg(double x, const History & h) const noexcept
  {
    if (!std::isfinite(x) || x <= up_.first || x >= up_.last) {return x;}
    const auto pair = branches(x);
    return pair[0] + advance(x, h).weight * (pair[1] - pair[0]);
  }

  double inverse_deg(double q, const History & h) const noexcept
  {
    if (!std::isfinite(q) || q <= up_.first || q >= up_.last) {return q;}
    double lo = up_.first, hi = up_.last;
    for (int i = 0; i < 40; ++i) {
      const double x = (lo + hi) * 0.5;
      if (predict_deg(x, h) < q) {lo = x;} else {hi = x;}
    }
    return (lo + hi) * 0.5;
  }

  // w 在 0 或 1 处有折点，沿当前运动方向取单侧导数。
  double slope(double x, double direction, const History & h) const noexcept
  {
    const double step = std::copysign(1e-5, direction);
    return (predict_deg(x + step, h) - predict_deg(x, h)) / step;
  }

  double inverse_gain_bound(double q0_rad, double q1_rad) const noexcept
  {
    const double lo = degrees * std::min(q0_rad, q1_rad);
    const double hi = degrees * std::max(q0_rad, q1_rad);
    double gain = 1.0;
    for (const auto & b : bounds_) {
      if (b.hi >= lo && b.lo <= hi) {gain = std::max(gain, b.gain);}
    }
    return gain;
  }

private:
  std::array<double, 2> branches(double x) const noexcept
  {

    const double up = up_(x);
    // 回程只测到约 28°～96°。端部把两方向之差平滑收至零，避免外推三次多项式。
    const double bound = std::clamp(x, down_.first, down_.last);
    if (bound == x) {return {up, down_(x)};}
    const double end = x < bound ? up_.first : up_.last;
    const double s = (x - end) / (bound - end);
    return {up, up + s * s * (3.0 - 2.0 * s) * (down_(bound) - up_(bound))};
  }

  void build_bounds(const Points & increasing, const Points & decreasing);
  struct Spline
  {
    struct Segment {double x, a, b, c, d;};
    std::vector<Segment> pieces;
    double first, last;

    explicit Spline(const Points & points, bool packing_anchor = false)
    {
      if (points.size() < (packing_anchor ? 3U : 2U)) {
        throw std::invalid_argument("missing J2 spline points");
      }
      for (std::size_t i = 0; i < points.size(); ++i) {
        if (!std::isfinite(points[i][0]) || !std::isfinite(points[i][1]) ||
          (i && (points[i][0] <= points[i - 1][0] || points[i][1] <= points[i - 1][1])))
        {
          throw std::invalid_argument("J2 spline points must be finite and increasing");
        }
      }
      first = points.front()[0];
      last = points.back()[0];
      const auto n = points.size() - (packing_anchor ? 1U : 0U);
      // 自然三次样条的端点二阶导数为零。启动时解一次三对角方程。
      std::vector<double> h(n - 1), slope(n - 1), upper(n), m(n);
      for (std::size_t i = 0; i + 1 < n; ++i) {
        h[i] = points[i + 1][0] - points[i][0];
        slope[i] = (points[i + 1][1] - points[i][1]) / h[i];
      }
      for (std::size_t i = 1; i + 1 < n; ++i) {
        const double diag = 2.0 * (h[i - 1] + h[i]) - h[i - 1] * upper[i - 1];
        upper[i] = h[i] / diag;
        m[i] = (6.0 * (slope[i] - slope[i - 1]) - h[i - 1] * m[i - 1]) / diag;
      }
      for (std::size_t i = n - 1; i > 0; --i) {m[i - 1] -= upper[i - 1] * m[i];}
      pieces.reserve(n - 1);
      for (std::size_t i = 0; i + 1 < n; ++i) {
        pieces.push_back({points[i][0], points[i][1],
          slope[i] - h[i] * (2 * m[i] + m[i + 1]) / 6, m[i] / 2,
          (m[i + 1] - m[i]) / (6 * h[i])});
      }
      if (packing_anchor) {
        // 打包位是几何约束。单独接一段切线连续的曲线，避免把约束误差传回实测区。
        const double x = points[n - 1][0], y = points[n - 1][1];
        const double dx = last - x;
        const double tangent = slope.back() + h.back() * m[n - 2] / 6;
        const double delta = ((points.back()[1] - y) / dx - tangent) / 2;
        pieces.push_back({x, y, tangent, 3 * delta / dx, -delta / (dx * dx)});
      }
    }

    double operator()(double x) const noexcept
    {
      const auto next = std::upper_bound(pieces.begin(), pieces.end(), x,
        [](double v, const Segment & s) {return v < s.x;});
      const auto & p = *(next - 1);
      const double t = x - p.x;
      return ((p.d * t + p.c) * t + p.b) * t + p.a;
    }
  };

  Spline up_, down_;
  double travel_;
  struct Bound {double lo, hi, gain;};
  std::vector<Bound> bounds_;
};

}  // namespace pi_arm_transmission
