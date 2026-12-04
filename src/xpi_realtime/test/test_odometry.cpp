// Odometry math and the wheel-speed estimator.
#include <gtest/gtest.h>

#include <cmath>

#include "xpi_realtime/odometry.hpp"

using namespace xpi_realtime;

TEST(Odometry, StraightTurnAndArc)
{
  Pose2D p = integrate(Pose2D{}, 1.0, 1.0, 0.2);
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 0.0, 1e-12);
  // in place: a quarter turn left
  const double q = M_PI / 2 * 0.1;
  p = integrate(Pose2D{}, -q, q, 0.2);
  EXPECT_NEAR(p.theta, M_PI / 2, 1e-12);
  EXPECT_NEAR(p.x, 0.0, 1e-12);
  // a half circle of radius 1 m: ends 2 m to the left, facing back
  const double sep = 0.2;
  p = integrate(Pose2D{}, M_PI * (1.0 - sep / 2), M_PI * (1.0 + sep / 2), sep);
  EXPECT_NEAR(p.x, 0.0, 1e-9);
  EXPECT_NEAR(p.y, 2.0, 1e-9);
  EXPECT_NEAR(std::abs(p.theta), M_PI, 1e-9);
}

TEST(Odometry, SpeedIsExactWhereCountingAliases)
{
  // 2.5 ticks per 50 ms period at a constant speed: a count per period gives 2, 3, 2, 3...
  const double mpt = 0.001;
  const int64_t tick_ns = 20000000;   // 50 ticks/s -> 0.05 m/s
  WheelSpeed s(mpt);
  int64_t count = 0, edge = 0;
  for (int period = 0; period < 20; ++period) {
    const int64_t now = static_cast<int64_t>(period) * 50000000;
    while ((count + 1) * tick_ns <= now) {
      ++count;
      edge = count * tick_ns;
    }
    const double v = s.update(count, edge, now);
    if (period >= 2) {
      EXPECT_NEAR(v, 0.05, 1e-9) << "period " << period;
    }
  }
}

TEST(Odometry, SpeedDecaysWhenTheWheelStops)
{
  WheelSpeed s(0.001);
  s.update(0, 0, 0);
  s.update(10, 100000000, 100000000);        // 10 ticks in 100 ms: 0.1 m/s
  EXPECT_NEAR(s.speed(), 0.1, 1e-9);
  EXPECT_NEAR(s.update(10, 100000000, 105000000), 0.1, 1e-9);   // a tick is not due yet
  EXPECT_NEAR(s.update(10, 100000000, 140000000), 0.025, 1e-9); // 40 ms without a tick
  EXPECT_EQ(s.update(10, 100000000, 100000000 + 20000000000), 0.0);  // 20 s: standing
}

TEST(Odometry, SpeedBackwards)
{
  WheelSpeed s(0.002);
  s.update(100, 0, 0);
  EXPECT_NEAR(s.update(90, 50000000, 60000000), -0.4, 1e-9);   // 10 ticks back in 50 ms
}
