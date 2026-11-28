#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "xpi_realtime/motion_profile.hpp"

using xpi_realtime::MotionProfile;

namespace
{
struct Trace
{
  std::vector<int> dirs;
  std::vector<double> intervals;
  double time = 0.0;
};

Trace drain(MotionProfile & p, size_t max_steps = 1000000)
{
  Trace t;
  for (size_t i = 0; i < max_steps; ++i) {
    const auto s = p.next();
    if (s.direction == 0) {
      break;
    }
    t.dirs.push_back(s.direction);
    t.intervals.push_back(s.interval);
    t.time += s.interval;
  }
  return t;
}
}  // namespace

TEST(MotionProfile, NoAccelerationRunsAtFullSpeed)
{
  MotionProfile p;
  p.configure(1000.0, 0.0);
  p.move_by(500);
  const auto t = drain(p);
  ASSERT_EQ(t.dirs.size(), 500u);
  for (double i : t.intervals) {
    EXPECT_DOUBLE_EQ(i, 0.001);
  }
  EXPECT_EQ(p.position(), 500);
  EXPECT_TRUE(p.idle());
}

TEST(MotionProfile, TrapezoidStopsExactlyOnTarget)
{
  const double vmax = 2000.0, a = 4000.0;
  MotionProfile p;
  p.configure(vmax, a);
  p.move_by(5000);
  const auto t = drain(p);
  EXPECT_EQ(p.position(), 5000);
  EXPECT_EQ(t.dirs.size(), 5000u);
  EXPECT_TRUE(p.idle());

  // Never faster than vmax; speed changes by at most `a` per second.
  double prev_v = 0.0;
  for (double iv : t.intervals) {
    const double v = 1.0 / iv;  // mean speed over the step
    EXPECT_LE(v, vmax * 1.0001);
    EXPECT_LE(std::abs(v - prev_v) / iv, a * 2.2);  // mean-speed estimate: allow slack
    prev_v = v;
  }
  // First step from rest takes sqrt(2/a).
  EXPECT_NEAR(t.intervals.front(), std::sqrt(2.0 / a), 1e-9);
  // Total time of a trapezoid: d/vmax + vmax/a.
  EXPECT_NEAR(t.time, 5000.0 / vmax + vmax / a, 0.01);
  EXPECT_NEAR(std::abs(p.speed()), 0.0, 1e-9);
}

TEST(MotionProfile, ShortMoveIsTriangular)
{
  const double a = 1000.0;
  MotionProfile p;
  p.configure(1e6, a);
  p.move_by(100);
  const auto t = drain(p);
  EXPECT_EQ(p.position(), 100);
  EXPECT_NEAR(t.time, 2.0 * std::sqrt(100.0 / a), 0.02);  // accelerate 50, decelerate 50
}

TEST(MotionProfile, NegativeMove)
{
  MotionProfile p;
  p.configure(500.0, 2000.0);
  p.move_by(-300);
  const auto t = drain(p);
  EXPECT_EQ(p.position(), -300);
  for (int d : t.dirs) {
    EXPECT_EQ(d, -1);
  }
}

TEST(MotionProfile, ReversalDeceleratesFirst)
{
  const double a = 1000.0;
  MotionProfile p;
  p.configure(1000.0, a);
  p.set_speed(1000.0);
  for (int i = 0; i < 2000; ++i) {
    p.next();
  }
  ASSERT_NEAR(p.speed(), 1000.0, 1e-6);
  p.set_speed(-1000.0);
  int forward = 0;
  MotionProfile::Step s{};
  do {
    s = p.next();
    forward += s.direction > 0;
  } while (s.direction > 0);
  // Stopping from 1000 steps/s at 1000 steps/s^2 takes v^2 / 2a = 500 steps.
  EXPECT_NEAR(forward, 500, 2);
  EXPECT_EQ(s.direction, -1);
}

TEST(MotionProfile, ZeroSpeedStopsSmoothly)
{
  MotionProfile p;
  p.configure(1000.0, 1000.0);
  p.set_speed(500.0);
  for (int i = 0; i < 1000; ++i) {
    p.next();
  }
  p.set_speed(0.0);
  const auto t = drain(p);
  EXPECT_NEAR(static_cast<double>(t.dirs.size()), 500.0 * 500.0 / 2000.0, 2.0);  // v^2 / 2a
  EXPECT_TRUE(p.idle());
}

TEST(MotionProfile, SpeedIsClamped)
{
  MotionProfile p;
  p.configure(100.0, 0.0);
  p.set_speed(1e9);
  EXPECT_DOUBLE_EQ(p.next().interval, 0.01);
  p.set_speed(NAN);
  EXPECT_EQ(p.next().direction, 0);
}

TEST(MotionProfile, MoveAfterSpeedModeStartsFromCurrentPosition)
{
  MotionProfile p;
  p.configure(100.0, 0.0);
  p.set_speed(100.0);
  for (int i = 0; i < 7; ++i) {
    p.next();
  }
  p.move_by(3);
  drain(p);
  EXPECT_EQ(p.position(), 10);
}

TEST(MotionProfile, HaltStopsAtOnce)
{
  MotionProfile p;
  p.configure(100.0, 10.0);
  p.move_by(1000);
  p.next();
  p.halt();
  EXPECT_EQ(p.next().direction, 0);
  EXPECT_TRUE(p.idle());
}
