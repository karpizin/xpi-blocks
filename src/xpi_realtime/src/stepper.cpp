#include "xpi_realtime/stepper.hpp"

#include <chrono>
#include <stdexcept>

#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

namespace
{
constexpr int64_t kDirSetupNs = 1000;           // A4988: 200 ns, DRV8825: 650 ns
constexpr int64_t kEnableWakeNs = 1000000;      // let the driver settle after EN
constexpr int64_t kLongWaitNs = 5000000;        // waits longer than this can be cut by a command
constexpr int64_t kMaxLatenessNs = 20000000;    // further behind than this: do not catch up

std::chrono::steady_clock::time_point to_steady(int64_t ns)
{
  return std::chrono::steady_clock::time_point(std::chrono::nanoseconds(ns));
}
}  // namespace

// ---------------------------------------------------------------- STEP/DIR

StepDirDriver::StepDirDriver(
  std::unique_ptr<OutputLine> step, std::unique_ptr<OutputLine> dir,
  std::unique_ptr<OutputLine> enable, int64_t pulse_ns, bool invert_direction)
: step_(std::move(step)), dir_(std::move(dir)), enable_(std::move(enable)),
  pulse_ns_(pulse_ns), invert_(invert_direction)
{
  energize(false);
}

void StepDirDriver::step(int direction)
{
  if (direction != last_dir_) {
    dir_->set((direction > 0) != invert_);
    last_dir_ = direction;
    busy_wait_ns(kDirSetupNs);
  }
  step_->set(true);
  busy_wait_ns(pulse_ns_);
  step_->set(false);
}

void StepDirDriver::energize(bool on)
{
  if (enable_) {
    enable_->set(!on);  // active low
  }
}

std::vector<bool> microstep_levels(const std::string & driver, int microsteps)
{
  if (driver == "a4988") {  // MS1 MS2 MS3
    switch (microsteps) {
      case 1: return {false, false, false};
      case 2: return {true, false, false};
      case 4: return {false, true, false};
      case 8: return {true, true, false};
      case 16: return {true, true, true};
    }
  } else if (driver == "drv8825") {  // M0 M1 M2
    switch (microsteps) {
      case 1: return {false, false, false};
      case 2: return {true, false, false};
      case 4: return {false, true, false};
      case 8: return {true, true, false};
      case 16: return {false, false, true};
      case 32: return {true, false, true};
    }
  } else {
    throw std::invalid_argument("driver must be 'a4988' or 'drv8825', not '" + driver + "'");
  }
  throw std::invalid_argument(
          driver + " does not support 1/" + std::to_string(microsteps) + " microstepping");
}

// ---------------------------------------------------------------- unipolar

UnipolarDriver::UnipolarDriver(
  std::vector<std::unique_ptr<OutputLine>> coils, const std::string & sequence)
: coils_(std::move(coils))
{
  if (coils_.size() != 4) {
    throw std::invalid_argument("a unipolar stepper needs 4 coil outputs");
  }
  if (sequence == "wave") {
    seq_ = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
  } else if (sequence == "full") {
    seq_ = {{1, 1, 0, 0}, {0, 1, 1, 0}, {0, 0, 1, 1}, {1, 0, 0, 1}};
  } else if (sequence == "half") {
    seq_ = {{1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
      {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};
  } else {
    throw std::invalid_argument("sequence must be 'wave', 'full' or 'half', not '" + sequence + "'");
  }
  energize(false);
}

void UnipolarDriver::apply()
{
  for (size_t i = 0; i < 4; ++i) {
    coils_[i]->set(on_ && seq_[phase_][i]);
  }
}

void UnipolarDriver::step(int direction)
{
  const int n = static_cast<int>(seq_.size());
  phase_ = ((phase_ + (direction > 0 ? 1 : -1)) % n + n) % n;
  apply();
}

void UnipolarDriver::energize(bool on)
{
  on_ = on;
  apply();
}

// ---------------------------------------------------------------- dual H-bridge (L298, L293)

HBridgeDriver::HBridgeDriver(
  std::vector<std::unique_ptr<OutputLine>> inputs,
  std::vector<std::unique_ptr<OutputLine>> enables, const std::string & sequence)
: in_(std::move(inputs)), en_(std::move(enables))
{
  if (in_.size() != 4) {
    throw std::invalid_argument("an H-bridge stepper needs 4 inputs (IN1..IN4)");
  }
  // A+ = IN1 high / IN2 low, A- = IN1 low / IN2 high; B likewise on IN3 / IN4.
  if (sequence == "wave") {          // A+, B+, A-, B-
    seq_ = {{1, 0, 0, 0}, {0, 0, 1, 0}, {0, 1, 0, 0}, {0, 0, 0, 1}};
  } else if (sequence == "full") {   // A+B+, A-B+, A-B-, A+B-
    seq_ = {{1, 0, 1, 0}, {0, 1, 1, 0}, {0, 1, 0, 1}, {1, 0, 0, 1}};
  } else if (sequence == "half") {
    seq_ = {{1, 0, 1, 0}, {0, 0, 1, 0}, {0, 1, 1, 0}, {0, 1, 0, 0},
      {0, 1, 0, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}, {1, 0, 0, 0}};
  } else {
    throw std::invalid_argument("sequence must be 'wave', 'full' or 'half', not '" + sequence + "'");
  }
  energize(false);
}

void HBridgeDriver::apply()
{
  for (size_t i = 0; i < 4; ++i) {
    in_[i]->set(on_ && seq_[phase_][i]);
  }
}

void HBridgeDriver::step(int direction)
{
  const int n = static_cast<int>(seq_.size());
  phase_ = ((phase_ + (direction > 0 ? 1 : -1)) % n + n) % n;
  apply();
}

void HBridgeDriver::energize(bool on)
{
  on_ = on;
  if (!on) {
    apply();                        // inputs low first: both bridge sides off
  }
  for (auto & e : en_) {
    e->set(on);
  }
  if (on) {
    apply();
  }
}

// ---------------------------------------------------------------- engine

StepperEngine::StepperEngine(std::shared_ptr<StepperDriver> driver, const StepperConfig & cfg)
: driver_(std::move(driver)), cfg_(cfg)
{
  profile_.configure(cfg_.max_speed, cfg_.acceleration);
  thread_ = std::thread(&StepperEngine::run, this);
}

StepperEngine::~StepperEngine()
{
  {
    std::lock_guard<std::mutex> lk(mu_);
    running_ = false;
  }
  cv_.notify_all();
  thread_.join();
  driver_->energize(false);
}

void StepperEngine::notify()
{
  changed_ = true;
  cv_.notify_all();
}

void StepperEngine::move_by(int64_t steps)
{
  std::lock_guard<std::mutex> lk(mu_);
  profile_.move_by(steps);
  notify();
}

void StepperEngine::set_speed(double steps_per_s)
{
  std::lock_guard<std::mutex> lk(mu_);
  profile_.set_speed(steps_per_s);
  notify();
}

void StepperEngine::halt()
{
  std::lock_guard<std::mutex> lk(mu_);
  profile_.halt();
  notify();
}

int64_t StepperEngine::position() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return profile_.position();
}

bool StepperEngine::idle() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return profile_.idle();
}

std::string StepperEngine::rt_error() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return rt_error_;
}

void StepperEngine::run()
{
  std::string err;
  if (!make_realtime(cfg_.rt_priority, &err)) {
    std::lock_guard<std::mutex> lk(mu_);
    rt_error_ = err.empty() ? "unknown error" : err;
  }

  bool energized = false;
  int64_t next_t = monotonic_ns();
  std::unique_lock<std::mutex> lk(mu_);
  while (running_) {
    const MotionProfile::Step st = profile_.next();
    changed_ = false;
    if (st.direction == 0) {
      if (energized && cfg_.release_when_idle) {
        driver_->energize(false);
        energized = false;
      }
      cv_.wait_for(lk, std::chrono::milliseconds(200), [this] {return changed_ || !running_;});
      next_t = monotonic_ns();
      continue;
    }
    lk.unlock();

    if (!energized) {
      driver_->energize(true);
      energized = true;
      next_t = monotonic_ns() + kEnableWakeNs;
    }
    sleep_until_ns(next_t, cfg_.spin_ns);
    driver_->step(st.direction);

    next_t += static_cast<int64_t>(st.interval * 1e9);
    const int64_t now = monotonic_ns();
    if (now - next_t > kMaxLatenessNs) {
      next_t = now;  // preempted for a long time: no burst of catch-up steps
    }

    lk.lock();
    if (next_t - now > kLongWaitNs) {
      // Slow speed: wait on the condition variable so a new command is not delayed
      // by up to a whole step interval.
      if (cv_.wait_until(lk, to_steady(next_t - kLongWaitNs / 2), [this] {return changed_ || !running_;})) {
        next_t = monotonic_ns();
      }
    }
  }
}

}  // namespace xpi_realtime
