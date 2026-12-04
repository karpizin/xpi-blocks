// Differential-drive odometry: pose from wheel counts, wheel speed from edge timestamps.
#pragma once

#include <cstdint>

namespace xpi_realtime
{

struct Pose2D
{
  double x = 0.0, y = 0.0, theta = 0.0;
};

// Pose after the wheels moved d_left / d_right metres (exact arc for a constant turn).
Pose2D integrate(const Pose2D & p, double d_left, double d_right, double wheel_separation);

// Speed of one wheel from its count and the kernel timestamp of its last edge.
//
// Counting ticks per publish period (count / period) aliases: a period sees 2 ticks, the next
// 3, at constant speed. Here the speed is the ticks between two edges over the time between
// those two edges, so it is exact at any speed. Without new edges the speed decays as the time
// since the last edge grows (a tick would have come by now at the old speed), down to 0.
class WheelSpeed
{
public:
  explicit WheelSpeed(double m_per_tick) : m_per_tick_(m_per_tick) {}
  // count: ticks so far; last_edge_ns: timestamp of the edge that made it; now_ns: the time
  // of this estimate. Returns m/s (signed like the count).
  double update(int64_t count, int64_t last_edge_ns, int64_t now_ns);
  double speed() const {return v_;}

private:
  double m_per_tick_;
  bool have_ = false;
  int64_t count_ = 0, edge_ns_ = 0;
  double v_ = 0.0;
};

}  // namespace xpi_realtime
