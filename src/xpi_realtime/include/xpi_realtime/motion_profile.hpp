// Trapezoidal speed profile for a stepper motor, computed one step at a time.
//
// Units are steps, steps/s and steps/s^2. The step thread calls next() each time a step
// is due; it returns the direction of the step to take now and how long to wait before
// the next call. Speed changes by at most `acceleration` per second, including when
// reversing, and a move to a position decelerates so that it stops exactly there.
//
// With constant acceleration a, the speed after travelling one step from speed v0 is
// sqrt(v0^2 + 2a) and the step takes 2 / (v0 + v1) seconds.
#pragma once

#include <cstdint>

namespace xpi_realtime
{

class MotionProfile
{
public:
  struct Step
  {
    int direction;    // +1, -1, or 0 when idle
    double interval;  // seconds until next() should be called again (0 when idle)
  };

  // max_speed > 0; acceleration <= 0 means none (speed changes instantly).
  void configure(double max_speed, double acceleration);

  // Position mode: move by `steps` relative to the current target (or to the current
  // position when the motor was in speed mode).
  void move_by(int64_t steps);
  // Speed mode: run at `speed` steps/s (signed, clamped to max_speed). 0 decelerates to a stop.
  void set_speed(double speed);
  // Stop now, without deceleration (emergency, shutdown).
  void halt();

  Step next();

  int64_t position() const {return position_;}
  int64_t target() const {return target_;}
  double speed() const {return speed_;}
  double max_speed() const {return max_speed_;}
  bool idle() const;

private:
  double accelerate(double from, double to) const;  // one step from |from| toward |to|

  double max_speed_ = 1.0;
  double accel_ = 0.0;
  bool position_mode_ = true;
  int64_t position_ = 0;
  int64_t target_ = 0;
  double target_speed_ = 0.0;
  double speed_ = 0.0;  // signed, steps/s
};

}  // namespace xpi_realtime
