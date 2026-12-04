#include "xpi_realtime/odometry.hpp"

#include <cmath>

namespace xpi_realtime
{

Pose2D integrate(const Pose2D & p, double d_left, double d_right, double wheel_separation)
{
  const double d = (d_left + d_right) / 2.0;
  const double d_theta = (d_right - d_left) / wheel_separation;
  Pose2D out = p;
  if (std::abs(d_theta) < 1e-9) {
    out.x += d * std::cos(p.theta);
    out.y += d * std::sin(p.theta);
    return out;
  }
  const double r = d / d_theta;
  const double theta = p.theta + d_theta;
  out.x += r * (std::sin(theta) - std::sin(p.theta));
  out.y -= r * (std::cos(theta) - std::cos(p.theta));
  out.theta = std::atan2(std::sin(theta), std::cos(theta));
  return out;
}

double WheelSpeed::update(int64_t count, int64_t last_edge_ns, int64_t now_ns)
{
  if (!have_) {
    have_ = true;
    count_ = count;
    edge_ns_ = last_edge_ns;
    v_ = 0.0;
    return v_;
  }
  if (count != count_ && last_edge_ns > edge_ns_) {
    v_ = static_cast<double>(count - count_) * m_per_tick_ /
      (static_cast<double>(last_edge_ns - edge_ns_) * 1e-9);
    count_ = count;
    edge_ns_ = last_edge_ns;
    return v_;
  }
  if (count != count_) {        // same timestamp (should not happen): take the count, keep v
    count_ = count;
    return v_;
  }
  // no new edge: at the old speed one would have come after m_per_tick / |v|
  const double since = static_cast<double>(now_ns - edge_ns_) * 1e-9;
  if (v_ != 0.0 && since > 0.0) {
    const double bound = m_per_tick_ / since;
    if (std::abs(v_) > bound) {
      v_ = std::copysign(bound, v_);
    }
    if (std::abs(v_) < m_per_tick_ * 0.1) {     // < 1 tick per 10 s: standing
      v_ = 0.0;
    }
  }
  return v_;
}

}  // namespace xpi_realtime
