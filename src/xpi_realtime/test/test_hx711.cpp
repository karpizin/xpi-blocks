#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include "hx711_sim.hpp"
#include "xpi_realtime/hx711.hpp"

using namespace xpi_realtime;
using namespace std::chrono_literals;

namespace
{
struct Rig
{
  explicit Rig(int gain = 128)
  : chip(std::make_shared<FakeGpioChip>()), sim(chip, 5, 6),
    adc(chip->input(5, Bias::kAsIs), chip->output(6, false), gain) {}
  std::shared_ptr<FakeGpioChip> chip;
  Hx711Sim sim;
  Hx711 adc;
};
}  // namespace

TEST(Hx711, ReadsSignedValues)
{
  Rig r;
  for (int32_t v : {123456, -1, -8388608, 8388607, 0}) {
    r.sim.push(v);
    int32_t got = 42;
    ASSERT_EQ(r.adc.read(got, 1000ms), Hx711::Result::kOk) << v;
    EXPECT_EQ(got, v);
  }
}

TEST(Hx711, GainSelectsPulseCount)
{
  for (auto [gain, pulses] : {std::pair{128, 25}, {32, 26}, {64, 27}}) {
    Rig r(gain);
    r.sim.push(7);
    int32_t got = 0;
    ASSERT_EQ(r.adc.read(got, 1000ms), Hx711::Result::kOk);
    EXPECT_EQ(r.sim.last_pulses(), pulses) << gain;
  }
  auto chip = std::make_shared<FakeGpioChip>();
  EXPECT_THROW(Hx711(chip->input(5, Bias::kAsIs), chip->output(6, false), 100), std::invalid_argument);
}

TEST(Hx711, NotReadyTimesOut)
{
  auto chip = std::make_shared<FakeGpioChip>();
  chip->drive(5, true);   // DOUT stays high: no chip
  Hx711 adc(chip->input(5, Bias::kAsIs), chip->output(6, false), 128);
  int32_t v = 0;
  EXPECT_EQ(adc.read(v, 50ms), Hx711::Result::kNotReady);
}

TEST(Hx711, LongClockHighRejectsThisAndNextReading)
{
  Rig r;
  r.sim.stretch_pulse(10, 200us);   // as if the thread was preempted mid-reading
  r.sim.push(1000);
  int32_t v = 0;
  EXPECT_EQ(r.adc.read(v, 1000ms), Hx711::Result::kTimingViolated);
  EXPECT_EQ(r.adc.timing_violations(), 1u);
  r.sim.stretch_pulse(0, 0us);
  r.sim.push(2000);
  EXPECT_EQ(r.adc.read(v, 1000ms), Hx711::Result::kDiscarded);   // gain may have been lost
  r.sim.push(3000);
  EXPECT_EQ(r.adc.read(v, 1000ms), Hx711::Result::kOk);
  EXPECT_EQ(v, 3000);
}
