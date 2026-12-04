// HC-SR04 ranging on a fake chip whose echo pulses have exact kernel-like timestamps.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>

#include "xpi_realtime/realtime.hpp"
#include "xpi_realtime/sonar.hpp"

using namespace xpi_realtime;

namespace
{
constexpr unsigned kTrig = 23, kEcho = 24;

// The module: on the falling edge of TRIG, after `delay_ns`, an echo `echo_ns` long
// (echo_ns < 0: no echo at all; echo_ns == 0: the echo starts and never ends).
std::shared_ptr<FakeGpioChip> module(int64_t echo_ns, int64_t delay_ns = 450000)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto high = std::make_shared<bool>(false);   // a trigger pulse is high -> low, not just low
  chip->on_output([chip_w = std::weak_ptr<FakeGpioChip>(chip), echo_ns, delay_ns, high](unsigned off, bool level) {
      auto c = chip_w.lock();
      if (!c || off != kTrig) {
        return;
      }
      const bool pulse_end = *high && !level;
      *high = level;
      if (!pulse_end || echo_ns < 0) {
        return;
      }
      const int64_t t = monotonic_ns() + delay_ns;
      c->drive_at(kEcho, true, t);
      if (echo_ns > 0) {
        c->drive_at(kEcho, false, t + echo_ns);
      }
    });
  return chip;
}

Hcsr04 sensor(FakeGpioChip & chip)
{
  return Hcsr04(chip.output(kTrig, false), chip.edges({kEcho}, Bias::kPullDown));
}
}  // namespace

TEST(Sonar, SpeedOfSound)
{
  EXPECT_NEAR(speed_of_sound(20.0), 343.52, 0.01);
  EXPECT_DOUBLE_EQ(speed_of_sound(0.0), 331.4);
  EXPECT_NEAR(speed_of_sound(20.0, 1.0) - speed_of_sound(20.0, 0.0), 1.24, 1e-9);
}

TEST(Sonar, DistanceFromTheEchoLength)
{
  // 1 m at 343.5 m/s: 5822 us there and back
  auto chip = module(5822000);
  auto s = sensor(*chip);
  const auto r = s.measure(343.5, 0.02, 2.0);
  ASSERT_EQ(r.status, SonarReading::Status::kOk);
  EXPECT_EQ(r.echo_ns, 5822000);
  EXPECT_NEAR(r.distance, 1.0, 0.0005);
  EXPECT_EQ(chip->rising_edges(kTrig), 1u);
}

TEST(Sonar, TooCloseAndOutOfRange)
{
  {
    auto chip = module(80000);          // 1.4 cm
    auto s = sensor(*chip);
    EXPECT_EQ(s.measure(343.5, 0.02, 2.0).status, SonarReading::Status::kTooClose);
  }
  {
    auto chip = module(30000000);       // the ~38 ms "nothing seen" pulse, shortened
    auto s = sensor(*chip);
    const auto r = s.measure(343.5, 0.02, 2.0);
    EXPECT_EQ(r.status, SonarReading::Status::kOutOfRange);
    EXPECT_GT(r.distance, 2.0);
  }
}

TEST(Sonar, NoEchoAndStuckEcho)
{
  {
    auto chip = module(-1);
    auto s = sensor(*chip);
    const int64_t t = monotonic_ns();
    EXPECT_EQ(s.measure(343.5, 0.02, 2.0).status, SonarReading::Status::kNoEcho);
    EXPECT_LT(monotonic_ns() - t, 100000000);       // gives up after ~20 ms
  }
  {
    auto chip = module(0);
    auto s = sensor(*chip);
    EXPECT_EQ(s.measure(343.5, 0.02, 2.0).status, SonarReading::Status::kEchoStuck);
  }
}

TEST(Sonar, StaleEdgesAreIgnored)
{
  // edges left over from before the trigger (noise, a late echo) must not be taken
  auto chip = module(2911000);          // 0.5 m
  auto s = sensor(*chip);
  chip->drive(kEcho, true);
  chip->drive(kEcho, false);
  const auto r = s.measure(343.5, 0.02, 2.0);
  ASSERT_EQ(r.status, SonarReading::Status::kOk);
  EXPECT_NEAR(r.distance, 0.5, 0.001);
}

TEST(Sonar, Median)
{
  MedianFilter m(3);
  EXPECT_DOUBLE_EQ(m.push(1.0), 1.0);
  EXPECT_DOUBLE_EQ(m.push(3.0), 2.0);
  EXPECT_DOUBLE_EQ(m.push(9.0), 3.0);    // a spike does not pass
  EXPECT_DOUBLE_EQ(m.push(3.0), 3.0);
  const double inf = std::numeric_limits<double>::infinity();
  MedianFilter n(2);
  n.push(1.0);
  EXPECT_TRUE(std::isinf(n.push(inf)));  // no mean of inf and a number
  MedianFilter off(1);
  EXPECT_DOUBLE_EQ(off.push(7.0), 7.0);
  EXPECT_DOUBLE_EQ(off.push(5.0), 5.0);
}
