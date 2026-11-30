#include "xpi_realtime/motion_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace xpi_realtime
{

namespace
{
int sign(double v) {return (v > 0) - (v < 0);}
int sign(int64_t v) {return (v > 0) - (v < 0);}
}  // namespace

void MotionProfile::configure(double max_speed, double acceleration)
{
  if (!(max_speed > 0.0)) {
    throw std::invalid_argument("max_speed must be > 0");
  }
  max_speed_ = max_speed;
  accel_ = acceleration > 0.0 ? acceleration : 0.0;
  target_speed_ = std::clamp(target_speed_, -max_speed_, max_speed_);
}

void MotionProfile::move_by(int64_t steps)
{
  if (!position_mode_) {
    position_mode_ = true;
    target_ = position_;
  }
  target_ += steps;
}

void MotionProfile::set_speed(double speed)
{
  position_mode_ = false;
  target_speed_ = std::isfinite(speed) ? std::clamp(speed, -max_speed_, max_speed_) : 0.0;
}

void MotionProfile::halt()
{
  speed_ = 0.0;
  target_speed_ = 0.0;
  target_ = position_;
  position_mode_ = true;
}

bool MotionProfile::idle() const
{
  if (speed_ != 0.0) {
    return false;
  }
  return position_mode_ ? position_ == target_ : target_speed_ == 0.0;
}

double MotionProfile::accelerate(double from, double to) const
{
  if (to > from) {
    return std::min(std::sqrt(from * from + 2.0 * accel_), to);
  }
  return std::max(std::sqrt(std::max(from * from - 2.0 * accel_, 0.0)), to);
}

MotionProfile::Step MotionProfile::next()
{
  int want_dir = 0;
  double want_speed = 0.0;
  if (position_mode_) {
    const int64_t remaining = target_ - position_;
    if (remaining == 0) {
      speed_ = 0.0;
      return {0, 0.0};
    }
    want_dir = sign(remaining);
    want_speed = max_speed_;
  } else {
    want_dir = sign(target_speed_);
    want_speed = std::abs(target_speed_);
  }

  int dir = 0;
  double new_speed = 0.0;
  double interval = 0.0;

  if (accel_ == 0.0) {
    if (want_speed == 0.0) {
      speed_ = 0.0;
      return {0, 0.0};
    }
    dir = want_dir;
    new_speed = want_speed;
    interval = 1.0 / new_speed;
  } else {
    const double s = std::abs(speed_);
    const int moving = sign(speed_);
    if (s == 0.0 && want_speed == 0.0) {
      return {0, 0.0};
    }
    double goal = want_speed;
    if (moving != 0 && moving != want_dir) {
      goal = 0.0;  // slow down first, then reverse
    } else if (position_mode_ &&
      s * s >= 2.0 * accel_ * static_cast<double>(std::llabs(target_ - position_)) * (1.0 - 1e-9))
    {
      goal = 0.0;  // the stopping distance has reached the target (tolerance: sqrt rounding)
    }
    dir = moving != 0 ? moving : want_dir;
    new_speed = accelerate(s, goal);
    interval = 2.0 / (s + new_speed);
  }

  position_ += dir;
  speed_ = dir * new_speed;
  return {dir, interval};
}

}  // namespace xpi_realtime
