// Step generation in a dedicated (real-time when allowed) thread.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "xpi_realtime/gpio.hpp"
#include "xpi_realtime/motion_profile.hpp"

namespace xpi_realtime
{

// What a step means for a particular driver.
class StepperDriver
{
public:
  virtual ~StepperDriver() = default;
  virtual void step(int direction) = 0;   // one (micro)step, +1 or -1
  virtual void energize(bool on) = 0;     // coils powered / driver enabled
};

// STEP/DIR drivers: A4988, DRV8825 and compatibles.
class StepDirDriver : public StepperDriver
{
public:
  // enable may be null (EN tied low). EN is active low; the driver starts disabled.
  StepDirDriver(
    std::unique_ptr<OutputLine> step, std::unique_ptr<OutputLine> dir,
    std::unique_ptr<OutputLine> enable, int64_t pulse_ns, bool invert_direction);
  void step(int direction) override;
  void energize(bool on) override;

private:
  std::unique_ptr<OutputLine> step_, dir_, enable_;
  int64_t pulse_ns_;
  bool invert_;
  int last_dir_ = 0;
};

// Microstep select levels (MS1..MS3 / M0..M2) for `driver` ("a4988" or "drv8825").
// Throws std::invalid_argument for a setting the driver does not support.
std::vector<bool> microstep_levels(const std::string & driver, int microsteps);

// Four-phase unipolar motors through a ULN2003 (28BYJ-48 and similar).
class UnipolarDriver : public StepperDriver
{
public:
  // sequence: "wave" (one coil, 4 steps), "full" (two coils, 4 steps, more torque),
  // "half" (8 half steps, twice the steps per revolution).
  UnipolarDriver(std::vector<std::unique_ptr<OutputLine>> coils, const std::string & sequence);
  void step(int direction) override;
  void energize(bool on) override;
  int phase() const {return phase_;}

private:
  void apply();
  std::vector<std::unique_ptr<OutputLine>> coils_;
  std::vector<std::vector<bool>> seq_;
  int phase_ = 0;
  bool on_ = false;
};

// Bipolar motors on a dual H-bridge without a step sequencer: L298N, L293D. IN1/IN2 drive
// coil A, IN3/IN4 coil B; the optional enable lines (ENA, ENB; active high) switch the bridges.
class HBridgeDriver : public StepperDriver
{
public:
  // sequence: "wave" (one coil, 4 steps), "full" (both coils, 4 steps, more torque),
  // "half" (8 half steps, twice the steps per revolution).
  HBridgeDriver(
    std::vector<std::unique_ptr<OutputLine>> inputs,
    std::vector<std::unique_ptr<OutputLine>> enables, const std::string & sequence);
  void step(int direction) override;
  void energize(bool on) override;
  int phase() const {return phase_;}
  size_t steps_per_cycle() const {return seq_.size();}

private:
  void apply();
  std::vector<std::unique_ptr<OutputLine>> in_, en_;
  std::vector<std::vector<bool>> seq_;   // IN1..IN4 per phase
  int phase_ = 0;
  bool on_ = false;
};

struct StepperConfig
{
  double max_speed = 1000.0;     // steps/s
  double acceleration = 0.0;     // steps/s^2, 0 = none
  int rt_priority = 80;          // SCHED_FIFO priority of the step thread, 0 = normal
  int64_t spin_ns = 0;           // busy-wait before each step for lower jitter
  bool release_when_idle = true; // de-energize when the motor stops
};

class StepperEngine
{
public:
  StepperEngine(std::shared_ptr<StepperDriver> driver, const StepperConfig & cfg);
  ~StepperEngine();
  StepperEngine(const StepperEngine &) = delete;
  StepperEngine & operator=(const StepperEngine &) = delete;

  void move_by(int64_t steps);
  void set_speed(double steps_per_s);
  void halt();

  int64_t position() const;
  bool idle() const;
  double max_speed() const {return cfg_.max_speed;}
  // Why the thread did not get real-time priority (empty when it did, or was not asked to).
  std::string rt_error() const;

private:
  void run();
  void notify();

  std::shared_ptr<StepperDriver> driver_;
  StepperConfig cfg_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  MotionProfile profile_;
  bool changed_ = false;
  bool running_ = true;
  std::string rt_error_;
  std::thread thread_;
};

}  // namespace xpi_realtime
