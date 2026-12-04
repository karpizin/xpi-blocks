#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include "xpi_realtime/gpio.hpp"
#include "xpi_realtime/realtime.hpp"
#include "xpi_realtime/stepper.hpp"

using namespace xpi_realtime;

namespace
{
bool wait_for(const std::function<bool()> & cond, double seconds)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < end) {
    if (cond()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return cond();
}

// Records step times for timing checks.
class RecordingDriver : public StepperDriver
{
public:
  void step(int dir) override
  {
    times.push_back(monotonic_ns());
    pos += dir;
  }
  void energize(bool on) override {energized = on;}
  std::vector<int64_t> times;
  std::atomic<int64_t> pos{0};
  std::atomic<bool> energized{false};
};
}  // namespace

TEST(StepDir, PulsesAndDirection)
{
  auto chip = std::make_shared<FakeGpioChip>();
  StepDirDriver d(chip->output(17, false), chip->output(27, false), chip->output(22, true), 2000, false);
  EXPECT_TRUE(chip->level(22));  // disabled (active low)
  d.energize(true);
  EXPECT_FALSE(chip->level(22));
  for (int i = 0; i < 5; ++i) {
    d.step(+1);
  }
  EXPECT_TRUE(chip->level(27));
  d.step(-1);
  EXPECT_FALSE(chip->level(27));
  EXPECT_EQ(chip->rising_edges(17), 6u);
  EXPECT_FALSE(chip->level(17));  // pulse ended
}

TEST(StepDir, MicrostepTables)
{
  EXPECT_EQ(microstep_levels("a4988", 16), (std::vector<bool>{true, true, true}));
  EXPECT_EQ(microstep_levels("drv8825", 16), (std::vector<bool>{false, false, true}));
  EXPECT_EQ(microstep_levels("drv8825", 32), (std::vector<bool>{true, false, true}));
  EXPECT_THROW(microstep_levels("a4988", 32), std::invalid_argument);
  EXPECT_THROW(microstep_levels("tmc", 1), std::invalid_argument);
}

TEST(Unipolar, Sequences)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto make = [&](unsigned base) {
      std::vector<std::unique_ptr<OutputLine>> c;
      for (unsigned i = 0; i < 4; ++i) {
        c.push_back(chip->output(base + i, false));
      }
      return c;
    };
  UnipolarDriver half(make(0), "half");
  half.energize(true);
  half.step(+1);  // phase 1: coils 1+2
  EXPECT_TRUE(chip->level(0));
  EXPECT_TRUE(chip->level(1));
  half.step(-1);
  half.step(-1);  // phase 7: coils 4+1
  EXPECT_EQ(half.phase(), 7);
  EXPECT_TRUE(chip->level(3));
  EXPECT_TRUE(chip->level(0));
  half.energize(false);
  for (unsigned i = 0; i < 4; ++i) {
    EXPECT_FALSE(chip->level(i));
  }
  EXPECT_THROW(UnipolarDriver(make(10), "quarter"), std::invalid_argument);
}

TEST(HBridge, FullStepSequenceAndEnables)
{
  auto chip = std::make_shared<FakeGpioChip>();
  std::vector<std::unique_ptr<OutputLine>> in, en;
  for (unsigned i = 0; i < 4; ++i) {
    in.push_back(chip->output(i, false));
  }
  en.push_back(chip->output(10, false));
  en.push_back(chip->output(11, false));
  HBridgeDriver d(std::move(in), std::move(en), "full");
  auto levels = [&] {
      return std::vector<bool>{chip->level(0), chip->level(1), chip->level(2), chip->level(3)};
    };
  EXPECT_EQ(levels(), (std::vector<bool>{false, false, false, false}));
  EXPECT_FALSE(chip->level(10));
  d.energize(true);
  EXPECT_TRUE(chip->level(10));
  EXPECT_TRUE(chip->level(11));
  EXPECT_EQ(levels(), (std::vector<bool>{true, false, true, false}));   // A+ B+
  d.step(+1);
  EXPECT_EQ(levels(), (std::vector<bool>{false, true, true, false}));   // A- B+
  d.step(+1);
  EXPECT_EQ(levels(), (std::vector<bool>{false, true, false, true}));   // A- B-
  d.step(-1);
  d.step(-1);
  d.step(-1);
  EXPECT_EQ(d.phase(), 3);
  EXPECT_EQ(levels(), (std::vector<bool>{true, false, false, true}));   // A+ B-
  d.energize(false);
  EXPECT_EQ(levels(), (std::vector<bool>{false, false, false, false}));
  EXPECT_FALSE(chip->level(10));
  EXPECT_FALSE(chip->level(11));
}

TEST(HBridge, NeverShortsABridge)
{
  // IN1 and IN2 (or IN3 and IN4) high together would brake the coil and waste current.
  for (const char * seq : {"wave", "full", "half"}) {
    auto chip = std::make_shared<FakeGpioChip>();
    std::vector<std::unique_ptr<OutputLine>> in;
    for (unsigned i = 0; i < 4; ++i) {
      in.push_back(chip->output(i, false));
    }
    HBridgeDriver d(std::move(in), {}, seq);
    d.energize(true);
    for (size_t k = 0; k < 2 * d.steps_per_cycle(); ++k) {
      EXPECT_FALSE(chip->level(0) && chip->level(1)) << seq;
      EXPECT_FALSE(chip->level(2) && chip->level(3)) << seq;
      EXPECT_TRUE(chip->level(0) || chip->level(1) || chip->level(2) || chip->level(3)) << seq;
      d.step(+1);
    }
  }
}

TEST(HBridge, HalfStepAndErrors)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto make = [&](unsigned base, unsigned n) {
      std::vector<std::unique_ptr<OutputLine>> c;
      for (unsigned i = 0; i < n; ++i) {
        c.push_back(chip->output(base + i, false));
      }
      return c;
    };
  HBridgeDriver half(make(0, 4), {}, "half");
  EXPECT_EQ(half.steps_per_cycle(), 8u);
  half.energize(true);
  half.step(+1);   // B+ only
  EXPECT_FALSE(chip->level(0));
  EXPECT_FALSE(chip->level(1));
  EXPECT_TRUE(chip->level(2));
  EXPECT_THROW(HBridgeDriver(make(10, 4), {}, "micro"), std::invalid_argument);
  EXPECT_THROW(HBridgeDriver(make(20, 3), {}, "full"), std::invalid_argument);
}

TEST(Engine, MovesAndReleases)
{
  auto drv = std::make_shared<RecordingDriver>();
  StepperConfig cfg;
  cfg.max_speed = 4000.0;
  cfg.acceleration = 20000.0;
  cfg.rt_priority = 0;
  StepperEngine e(drv, cfg);
  e.move_by(800);
  ASSERT_TRUE(wait_for([&] {return e.idle();}, 3.0));
  EXPECT_EQ(e.position(), 800);
  EXPECT_EQ(drv->pos, 800);
  ASSERT_TRUE(wait_for([&] {return !drv->energized;}, 1.0));
}

TEST(Engine, StepTimingAtSpeed)
{
  // 2000 steps/s without ramp: intervals of 500 us. Generous bounds, CI machines are busy.
  auto drv = std::make_shared<RecordingDriver>();
  StepperConfig cfg;
  cfg.max_speed = 2000.0;
  cfg.rt_priority = 0;
  StepperEngine e(drv, cfg);
  e.move_by(1000);
  ASSERT_TRUE(wait_for([&] {return e.idle();}, 3.0));
  ASSERT_EQ(drv->times.size(), 1000u);
  const double total = (drv->times.back() - drv->times.front()) / 1e9;
  EXPECT_NEAR(total, 999 * 0.0005, 0.05);  // no drift: absolute deadlines
}

TEST(Engine, SpeedCommandAndStop)
{
  auto drv = std::make_shared<RecordingDriver>();
  StepperConfig cfg;
  cfg.max_speed = 1000.0;
  cfg.acceleration = 5000.0;
  cfg.rt_priority = 0;
  StepperEngine e(drv, cfg);
  e.set_speed(-1000.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_LT(e.position(), -50);
  e.set_speed(0.0);
  ASSERT_TRUE(wait_for([&] {return e.idle();}, 2.0));
  const int64_t stopped = e.position();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(e.position(), stopped);
}

TEST(Engine, SlowSpeedDoesNotDelayCommands)
{
  auto drv = std::make_shared<RecordingDriver>();
  StepperConfig cfg;
  cfg.max_speed = 1000.0;
  cfg.rt_priority = 0;
  StepperEngine e(drv, cfg);
  e.set_speed(0.5);  // one step every 2 s
  ASSERT_TRUE(wait_for([&] {return drv->pos == 1;}, 1.0));
  e.set_speed(1000.0);
  EXPECT_TRUE(wait_for([&] {return drv->pos > 20;}, 0.5));  // reacts at once, not in 2 s
}
