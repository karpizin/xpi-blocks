// The ROS nodes with an injected fake GPIO chip (and the LD19 simulator).
#include <gtest/gtest.h>

#include <atomic>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "hx711_sim.hpp"
#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/realtime.hpp"

using namespace xpi_realtime;
using namespace std::chrono_literals;

namespace
{
class Ros : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    helper_ = std::make_shared<rclcpp::Node>("test_helper");
    exec_->add_node(helper_);
  }

  void TearDown() override
  {
    exec_.reset();
  }

  bool spin_until(const std::function<bool()> & cond, std::chrono::duration<double> timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      exec_->spin_some(10ms);
      if (cond()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return cond();
  }

  static rclcpp::NodeOptions opts(std::vector<rclcpp::Parameter> params)
  {
    params.emplace_back("rt_priority", 0);
    return rclcpp::NodeOptions().parameter_overrides(params);
  }

  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  rclcpp::Node::SharedPtr helper_;
};

void quadrature(FakeGpioChip & chip, unsigned a, unsigned b, int cycles, bool forward)
{
  static const bool seq[4][2] = {{true, false}, {true, true}, {false, true}, {false, false}};
  for (int c = 0; c < cycles; ++c) {
    for (int i = 0; i < 4; ++i) {
      const int k = forward ? i : (2 - i + 4) % 4;
      chip.drive(a, seq[k][0]);
      chip.drive(b, seq[k][1]);
    }
  }
}
}  // namespace

TEST_F(Ros, EncoderCountsX4Burst)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<RotaryEncoderNode>(opts({{"pin_a", 5}, {"pin_b", 6}}), chip);
  exec_->add_node(node);
  int32_t last = 0;
  auto sub = helper_->create_subscription<std_msgs::msg::Int32>("/rotary_encoder_node/ticks", 10,
      [&](std_msgs::msg::Int32::ConstSharedPtr m) {last = m->data;});
  // Pull-ups: both lines start high (state 11). B then A falls: two steps backward (-2).
  chip->drive(6, false);
  chip->drive(5, false);
  // 20000 edges in one burst, faster than any callback-per-edge reader could follow.
  quadrature(*chip, 5, 6, 5000, true);
  ASSERT_TRUE(spin_until([&] {return node->ticks() == 20000 - 2;}, 5s)) << node->ticks();
  EXPECT_EQ(node->errors(), 0u);
  EXPECT_TRUE(spin_until([&] {return last == node->ticks();}, 2s));
  exec_->remove_node(node);
}

TEST_F(Ros, EncoderReverseParameter)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<RotaryEncoderNode>(
    opts({{"pin_a", 5}, {"pin_b", 6}, {"reverse", true}, {"pull_up", false}, {"mode", 1}}), chip);
  quadrature(*chip, 5, 6, 10, true);
  EXPECT_TRUE(spin_until([&] {return node->ticks() == -10;}, 2s)) << node->ticks();
}

TEST_F(Ros, EncoderMockModeMoves)
{
  auto node = std::make_shared<RotaryEncoderNode>(
    opts({{"mock_hardware", true}, {"mock_edges_per_s", 2000.0}}));
  EXPECT_TRUE(spin_until([&] {return node->ticks() > 100;}, 2s));
}

TEST_F(Ros, A4988StepsAndPins)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<A4988DriverNode>(opts({
      {"step_pin", 17}, {"dir_pin", 27}, {"enable_pin", 22},
      {"microstep_pins", std::vector<int64_t>{23, 24, 25}}, {"microstep_setting", 8},
      {"motor_max_rpm", 300}, {"acceleration_rpm_per_s", 3000.0}}), chip);
  exec_->add_node(node);
  EXPECT_TRUE(chip->level(23));  // 1/8 on A4988: MS1 MS2 high, MS3 low
  EXPECT_TRUE(chip->level(24));
  EXPECT_FALSE(chip->level(25));
  EXPECT_TRUE(chip->level(22));  // disabled while idle

  auto pub = helper_->create_publisher<std_msgs::msg::Int32>("/a4988_driver_node/cmd_steps", 10);
  int32_t pos = 0;
  auto sub = helper_->create_subscription<std_msgs::msg::Int32>("/a4988_driver_node/position", 10,
      [&](std_msgs::msg::Int32::ConstSharedPtr m) {pos = m->data;});
  ASSERT_TRUE(spin_until([&] {return pub->get_subscription_count() > 0;}, 2s));
  std_msgs::msg::Int32 m;
  m.data = -1600;
  pub->publish(m);
  ASSERT_TRUE(spin_until([&] {return node->engine().position() == -1600 && node->engine().idle();}, 5s));
  EXPECT_EQ(chip->rising_edges(17), 1600u);
  EXPECT_FALSE(chip->level(27));  // reverse
  EXPECT_TRUE(spin_until([&] {return pos == -1600;}, 2s));
  EXPECT_TRUE(spin_until([&] {return chip->level(22);}, 2s));  // released again
  exec_->remove_node(node);
}

TEST_F(Ros, A4988AcceptsLegacyLaunchValues)
{
  // The old launch file passed enable_pin 'None', microstep_pins [] and integer numbers.
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<A4988DriverNode>(opts({
      {"enable_pin", "None"}, {"microstep_pins", std::vector<std::string>{}},
      {"step_delay_s", 0.001}, {"motor_max_rpm", 60}, {"microstep_setting", 16}}), chip);
  EXPECT_FALSE(chip->is_output(22));
  EXPECT_DOUBLE_EQ(node->engine().max_speed(), 1000.0);  // capped by step_delay_s
}

TEST_F(Ros, A4988RejectsUnsupportedMicrostep)
{
  auto chip = std::make_shared<FakeGpioChip>();
  EXPECT_THROW(A4988DriverNode(opts({{"microstep_setting", 32}}), chip), std::invalid_argument);
}

TEST_F(Ros, UnipolarSpeedCommand)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<UnipolarStepperNode>(opts({{"step_delay_ms", 1}, {"sequence", "full"}}), chip);
  exec_->add_node(node);
  auto pub = helper_->create_publisher<std_msgs::msg::Float32>("/unipolar_stepper_node/cmd_speed", 10);
  ASSERT_TRUE(spin_until([&] {return pub->get_subscription_count() > 0;}, 2s));
  std_msgs::msg::Float32 m;
  m.data = 1.0f;
  pub->publish(m);
  EXPECT_TRUE(spin_until([&] {return node->engine().position() > 200;}, 3s));
  m.data = 0.0f;
  pub->publish(m);
  ASSERT_TRUE(spin_until([&] {return node->engine().idle();}, 3s));
  // Coils off when idle (the step thread does it right after stopping).
  EXPECT_TRUE(spin_until([&] {
      return !chip->level(17) && !chip->level(27) && !chip->level(22) && !chip->level(23);
    }, 2s));
  exec_->remove_node(node);
}

TEST_F(Ros, L298StepsReleasesAndLegacyParameters)
{
  // Parameters as the old Python stepper mode had them ('None' = no enable pin).
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<L298StepperNode>(opts({
      {"stepper_enable_pin", 5}, {"stepper_steps_per_revolution", 200},
      {"stepper_step_delay_s", 0.001}, {"stepper_motor_max_rpm", 120},
      {"acceleration_rpm_per_s", 6000.0}}), chip);
  exec_->add_node(node);
  EXPECT_DOUBLE_EQ(node->engine().max_speed(), 400.0);   // 120 rpm x 200 < 1 / 1 ms
  EXPECT_FALSE(chip->level(5));                            // off while idle
  auto pub = helper_->create_publisher<std_msgs::msg::Int32>("/l298_stepper_node/cmd_steps", 10);
  ASSERT_TRUE(spin_until([&] {return pub->get_subscription_count() > 0;}, 2s));
  std_msgs::msg::Int32 m;
  m.data = 50;
  pub->publish(m);
  EXPECT_TRUE(spin_until([&] {return chip->level(5);}, 2s));  // enabled while moving
  ASSERT_TRUE(spin_until([&] {return node->engine().position() == 50 && node->engine().idle();}, 5s));
  EXPECT_TRUE(spin_until([&] {
      return !chip->level(5) && !chip->level(17) && !chip->level(27) && !chip->level(22) &&
      !chip->level(23);
    }, 2s));
  exec_->remove_node(node);

  auto legacy = std::make_shared<FakeGpioChip>();
  L298StepperNode old(opts({{"stepper_enable_pin", "None"}, {"sequence", "half"},
      {"stepper_step_delay_s", 0.0}, {"stepper_motor_max_rpm", 60}}), legacy);
  EXPECT_FALSE(legacy->is_output(5));
  EXPECT_DOUBLE_EQ(old.engine().max_speed(), 400.0);      // half steps: 400 per revolution
  EXPECT_THROW(L298StepperNode(opts({{"sequence", "quarter"}}), std::make_shared<FakeGpioChip>()),
    std::invalid_argument);
  EXPECT_THROW(L298StepperNode(opts({{"stepper_motor_max_rpm", 0}}), std::make_shared<FakeGpioChip>()),
    std::invalid_argument);
}

TEST_F(Ros, L298SpeedWatchdog)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<L298StepperNode>(opts({{"cmd_timeout", 0.3},
      {"stepper_step_delay_s", 0.002}, {"acceleration_rpm_per_s", 0.0}}), chip);
  exec_->add_node(node);
  auto pub = helper_->create_publisher<std_msgs::msg::Float32>("/l298_stepper_node/cmd_speed", 10);
  ASSERT_TRUE(spin_until([&] {return pub->get_subscription_count() > 0;}, 2s));
  std_msgs::msg::Float32 m;
  m.data = 0.5f;
  pub->publish(m);
  EXPECT_TRUE(spin_until([&] {return node->engine().position() > 20;}, 2s));
  // the publisher goes silent: the motor stops after cmd_timeout
  EXPECT_TRUE(spin_until([&] {return node->engine().idle();}, 2s));
  const int64_t stopped = node->engine().position();
  spin_until([] {return false;}, 300ms);
  EXPECT_EQ(node->engine().position(), stopped);
  exec_->remove_node(node);
}

TEST_F(Ros, SonarPublishesRangeAlertAndDiagnostics)
{
  // A module that answers every trigger with a 0.3 m echo (1747 us at 343.5 m/s).
  auto chip = std::make_shared<FakeGpioChip>();
  chip->on_output([w = std::weak_ptr<FakeGpioChip>(chip)](unsigned off, bool level) {
      auto c = w.lock();
      if (c && off == 23 && !level) {
        const int64_t t = xpi_realtime::monotonic_ns() + 400000;
        c->drive_at(24, true, t);
        c->drive_at(24, false, t + 1747000);
      }
    });
  auto node = std::make_shared<SonarNode>(opts({{"update_rate", 16.0}, {"alert_source", "~/range"},
      {"alert_below", 0.5}, {"diagnostics_period", 0.2}, {"temperature", 20.0}}), chip);
  exec_->add_node(node);
  std::vector<float> ranges;
  bool alert = false;
  uint8_t level = 255;
  auto rs = helper_->create_subscription<sensor_msgs::msg::Range>("/sonar_node/range", 10,
      [&](sensor_msgs::msg::Range::ConstSharedPtr m) {ranges.push_back(m->range);});
  auto as = helper_->create_subscription<std_msgs::msg::Bool>("/sonar_node/alert", 10,
      [&](std_msgs::msg::Bool::ConstSharedPtr m) {alert = m->data;});
  auto ds = helper_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {level = m->status[0].level;});
  ASSERT_TRUE(spin_until([&] {return ranges.size() >= 3 && level != 255;}, 3s));
  EXPECT_NEAR(ranges.back(), 0.3, 0.002);
  EXPECT_TRUE(alert);
  EXPECT_EQ(level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  exec_->remove_node(node);
}

TEST_F(Ros, SonarRep117AndNoEcho)
{
  auto chip = std::make_shared<FakeGpioChip>();   // nobody answers: no echo at all
  auto node = std::make_shared<SonarNode>(opts({{"median_window", 1}, {"stale_timeout", 0.3},
      {"diagnostics_period", 0.1}, {"max_distance", 1.5}}), chip);
  exec_->add_node(node);
  std::vector<float> ranges;
  uint8_t level = 255;
  auto rs = helper_->create_subscription<sensor_msgs::msg::Range>("/sonar_node/range", 10,
      [&](sensor_msgs::msg::Range::ConstSharedPtr m) {ranges.push_back(m->range);});
  auto ds = helper_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {level = m->status[0].level;});
  ASSERT_TRUE(spin_until([&] {return level == diagnostic_msgs::msg::DiagnosticStatus::ERROR;}, 3s));
  EXPECT_TRUE(ranges.empty());                    // nothing invented
  EXPECT_GT(node->no_echo_count(), 0u);

  SonarReading far;
  far.status = SonarReading::Status::kOutOfRange;
  far.distance = 3.0;
  node->handle(far);
  SonarReading near;
  near.status = SonarReading::Status::kTooClose;
  node->handle(near);
  ASSERT_TRUE(spin_until([&] {return ranges.size() >= 2;}, 1s));
  EXPECT_TRUE(std::isinf(ranges[0]) && ranges[0] > 0);   // nothing within range
  EXPECT_TRUE(std::isinf(ranges[1]) && ranges[1] < 0);   // closer than 2 cm
  exec_->remove_node(node);

  auto legacy = std::make_shared<SonarNode>(opts({{"out_of_range", "max"}, {"median_window", 1},
      {"max_distance", 1.5}}), std::make_shared<FakeGpioChip>());
  exec_->add_node(legacy);
  float got = 0;
  auto ls = helper_->create_subscription<sensor_msgs::msg::Range>("/sonar_node/range", 10,
      [&](sensor_msgs::msg::Range::ConstSharedPtr m) {got = m->range;});
  legacy->handle(far);
  EXPECT_TRUE(spin_until([&] {return got == 1.5f;}, 1s));   // as the old gpiozero node
  exec_->remove_node(legacy);
}

TEST_F(Ros, SonarTemperatureAndParameters)
{
  auto node = std::make_shared<SonarNode>(opts({{"mock_hardware", true},
      {"temperature_topic", "/bme280/temperature"}, {"humidity_topic", "/bme280/humidity"}}));
  exec_->add_node(node);
  EXPECT_NEAR(node->speed(), 343.52, 0.01);
  auto tp = helper_->create_publisher<sensor_msgs::msg::Temperature>("/bme280/temperature", 10);
  auto hp = helper_->create_publisher<sensor_msgs::msg::RelativeHumidity>("/bme280/humidity", 10);
  ASSERT_TRUE(spin_until([&] {return tp->get_subscription_count() > 0 && hp->get_subscription_count() > 0;}, 2s));
  sensor_msgs::msg::Temperature t;
  t.temperature = 30.0;
  tp->publish(t);
  ASSERT_TRUE(spin_until([&] {return std::abs(node->speed() - 349.58) < 0.01;}, 2s));
  t.temperature = std::numeric_limits<double>::quiet_NaN();
  tp->publish(t);
  t.temperature = 500.0;
  tp->publish(t);
  sensor_msgs::msg::RelativeHumidity h;
  h.relative_humidity = 0.5;
  hp->publish(h);
  ASSERT_TRUE(spin_until([&] {return std::abs(node->speed() - 350.2) < 0.01;}, 2s));
  exec_->remove_node(node);
  for (auto bad : std::vector<rclcpp::Parameter>{{"max_distance", 9.0}, {"update_rate", 0.0},
      {"median_window", 0}, {"out_of_range", "zero"}, {"temperature", 200.0},
      {"alert_source", "temperature"}}) {
    EXPECT_THROW(SonarNode(opts({{"mock_hardware", true}, bad})), std::invalid_argument) << bad.get_name();
  }
  EXPECT_THROW(SonarNode(opts({{"mock_hardware", true}, {"alert_source", "~/range"}})),
    std::invalid_argument);
}

TEST_F(Ros, Tcs3200ColourFromTheFilters)
{
  // A sensor that answers each filter (S2, S3) with its own frequency, exact timestamps.
  auto chip = std::make_shared<FakeGpioChip>();
  std::atomic<int64_t> half_ns{500000};
  std::atomic<bool> run{true};
  chip->on_output([&](unsigned off, bool) {
      if (off != 25 && off != 8) {
        return;
      }
      const bool s2 = chip->level(25), s3 = chip->level(8);
      const double hz = (!s2 && !s3) ? 1200 : (s2 && s3) ? 900 : (!s2 && s3) ? 600 : 3000;
      half_ns = static_cast<int64_t>(5e8 / hz);
    });
  auto node = std::make_shared<Tcs3200Node>(opts({{"sample_duration", 0.03}, {"settle_time", 0.002},
      {"publish_rate", 5.0}}), chip);
  std::thread wave([&] {
      int64_t t = xpi_realtime::monotonic_ns();
      bool level = false;
      while (run) {
        t += half_ns.load();
        while (run && xpi_realtime::monotonic_ns() < t) {
          std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
        level = !level;
        chip->drive_at(7, level, t);
      }
    });
  EXPECT_TRUE(chip->level(24));     // S1: 2 % scaling
  EXPECT_FALSE(chip->level(23));
  EXPECT_TRUE(chip->level(12));     // LEDs on
  exec_->add_node(node);
  std::vector<int32_t> freqs;
  std_msgs::msg::ColorRGBA color;
  auto fs = helper_->create_subscription<std_msgs::msg::Int32MultiArray>("/tcs3200_node/raw_frequencies", 10,
      [&](std_msgs::msg::Int32MultiArray::ConstSharedPtr m) {freqs = m->data;});
  auto cs = helper_->create_subscription<std_msgs::msg::ColorRGBA>("/tcs3200_node/color", 10,
      [&](std_msgs::msg::ColorRGBA::ConstSharedPtr m) {color = *m;});
  // the first round may start before the subscriptions: wait for one that is fully seen
  ASSERT_TRUE(spin_until([&] {return freqs.size() == 4 && color.a == 1.0f;}, 3s));
  run = false;
  wave.join();
  // a filter switch inside a sample window can blur one channel: allow 2 %
  EXPECT_NEAR(freqs[0], 1200, 24);
  EXPECT_NEAR(freqs[1], 900, 18);
  EXPECT_NEAR(freqs[2], 600, 12);
  EXPECT_NEAR(freqs[3], 3000, 60);
  EXPECT_NEAR(color.r, 0.4, 0.02);
  EXPECT_NEAR(color.b, 0.2, 0.01);
  exec_->remove_node(node);
  node.reset();
  EXPECT_FALSE(chip->level(12));    // LEDs off at exit
}

TEST_F(Ros, Tcs3200DarkSensorAndParameters)
{
  auto chip = std::make_shared<FakeGpioChip>();   // OUT never toggles
  auto node = std::make_shared<Tcs3200Node>(opts({{"sample_duration", 0.01}, {"settle_time", 0.0},
      {"publish_rate", 20.0}, {"stale_timeout", 0.2}, {"diagnostics_period", 0.1}}), chip);
  exec_->add_node(node);
  uint8_t level = 255;
  std_msgs::msg::ColorRGBA color;
  color.a = 5.0f;
  auto ds = helper_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {level = m->status[0].level;});
  auto cs = helper_->create_subscription<std_msgs::msg::ColorRGBA>("/tcs3200_node/color", 10,
      [&](std_msgs::msg::ColorRGBA::ConstSharedPtr m) {color = *m;});
  EXPECT_TRUE(spin_until([&] {return level == diagnostic_msgs::msg::DiagnosticStatus::ERROR;}, 3s));
  EXPECT_TRUE(spin_until([&] {return color.a == 0.0f;}, 2s));   // dark: no colour invented
  exec_->remove_node(node);
  for (auto bad : std::vector<rclcpp::Parameter>{{"frequency_scaling", 50}, {"sample_duration", 0.0},
      {"publish_rate", -1.0}}) {
    EXPECT_THROW(Tcs3200Node(opts({{"mock_hardware", true}, bad})), std::invalid_argument)
      << bad.get_name();
  }
  auto mock = std::make_shared<Tcs3200Node>(opts({{"mock_hardware", true}, {"sample_duration", 0.01},
      {"settle_time", 0.0}}));
  exec_->add_node(mock);
  std::vector<int32_t> freqs;
  auto fs = helper_->create_subscription<std_msgs::msg::Int32MultiArray>("/tcs3200_node/raw_frequencies", 10,
      [&](std_msgs::msg::Int32MultiArray::ConstSharedPtr m) {freqs = m->data;});
  EXPECT_TRUE(spin_until([&] {return freqs.size() == 4 && freqs[3] > 2000;}, 3s));
  exec_->remove_node(mock);
}

TEST_F(Ros, WheelOdometryFromTwoEncoders)
{
  auto chip = std::make_shared<FakeGpioChip>();
  auto node = std::make_shared<WheelOdometryNode>(opts({{"ticks_per_revolution", 400.0},
      {"wheel_radius", 0.05}, {"wheel_separation", 0.2}, {"invert_right", true},
      {"publish_rate", 50.0}, {"pull_up", false}}), chip);   // lines start low: state 00
  exec_->add_node(node);
  nav_msgs::msg::Odometry odom;
  int n = 0;
  auto os = helper_->create_subscription<nav_msgs::msg::Odometry>("/odom", 10,
      [&](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom = *m; ++n;});
  // both wheels forward at 1000 counts/s (the right encoder is mounted mirrored: it counts down)
  static const bool seq[4][2] = {{true, false}, {true, true}, {false, true}, {false, false}};
  std::atomic<bool> run{true};
  std::thread wheels([&] {
      int64_t t = xpi_realtime::monotonic_ns();
      for (int k = 0; run && k < 400; ++k) {
        t += 1000000;
        while (xpi_realtime::monotonic_ns() < t) {
          std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        const bool * f = seq[k % 4];
        const bool * r = seq[(2 - k % 4 + 4) % 4];   // the same cycle backwards from 00
        chip->drive_at(17, f[0], t);
        chip->drive_at(27, f[1], t);
        chip->drive_at(22, r[0], t);
        chip->drive_at(23, r[1], t);
      }
    });
  // mid-run: the speed is the true one (1000 counts/s x 0.785 mm = 0.785 m/s), no aliasing
  ASSERT_TRUE(spin_until([&] {return n > 12;}, 3s));
  const double mpt = 2 * M_PI * 0.05 / 400;
  EXPECT_NEAR(odom.twist.twist.linear.x, 1000 * mpt, 1000 * mpt * 0.02);
  EXPECT_NEAR(odom.twist.twist.angular.z, 0.0, 0.05);
  wheels.join();
  ASSERT_TRUE(spin_until([&] {return node->count(0) == 400 && node->count(1) == 400;}, 2s));
  ASSERT_TRUE(spin_until([&] {return std::abs(odom.pose.pose.position.x - 400 * mpt) < 1e-9;}, 2s));
  EXPECT_NEAR(odom.pose.pose.position.y, 0.0, 1e-9);
  EXPECT_EQ(odom.header.frame_id, "odom");
  EXPECT_EQ(odom.child_frame_id, "base_link");
  run = false;
  exec_->remove_node(node);
}

TEST_F(Ros, WheelOdometryMockAndParameters)
{
  auto node = std::make_shared<WheelOdometryNode>(opts({{"mock_hardware", true}, {"publish_tf", false}}));
  exec_->add_node(node);
  nav_msgs::msg::Odometry odom;
  auto os = helper_->create_subscription<nav_msgs::msg::Odometry>("/odom", 10,
      [&](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom = *m;});
  EXPECT_TRUE(spin_until([&] {return odom.pose.pose.position.x > 0.01 && odom.twist.twist.angular.z < 0.0;}, 3s));
  exec_->remove_node(node);
  for (auto bad : std::vector<rclcpp::Parameter>{{"wheel_radius", 0.0}, {"ticks_per_revolution", -1.0},
      {"publish_rate", 0.0}, {"wheel_separation", 0.0}}) {
    EXPECT_THROW(WheelOdometryNode(opts({{"mock_hardware", true}, bad})), std::invalid_argument)
      << bad.get_name();
  }
}

TEST_F(Ros, MissingHardwareIsFatal)
{
  // No mock, no injected chip, and no such GPIO chip: refuse instead of inventing data.
  EXPECT_THROW(RotaryEncoderNode(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(A4988DriverNode(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(L298StepperNode(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(Ld19Node(opts({{"port", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(Hx711Node(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(SonarNode(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(Tcs3200Node(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(WheelOdometryNode(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
}

TEST_F(Ros, Ld19MockPublishesFixedScans)
{
  auto node = std::make_shared<Ld19Node>(opts({{"mock_hardware", true}, {"num_bins", 400}}));
  exec_->add_node(node);
  std::vector<sensor_msgs::msg::LaserScan> scans;
  auto sub = helper_->create_subscription<sensor_msgs::msg::LaserScan>("/ld19_node/scan", 10,
      [&](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {scans.push_back(*m);});
  ASSERT_TRUE(spin_until([&] {return scans.size() >= 3;}, 5s));
  for (const auto & s : scans) {
    ASSERT_EQ(s.ranges.size(), 400u);
    EXPECT_NEAR(s.scan_time, 0.1, 1e-3);
    // 4 x 4 m room around the lidar: every bin between 2 m and 2.83 m.
    for (float r : s.ranges) {
      EXPECT_GE(r, 1.99f);
      EXPECT_LE(r, 2.84f);
    }
  }
  EXPECT_EQ(node->parser().crc_errors(), 0u);
  exec_->remove_node(node);
}

TEST_F(Ros, Hx711TareAndWeight)
{
  auto chip = std::make_shared<FakeGpioChip>();
  Hx711Sim sim(chip, 5, 6);
  // More empty-scale readings than tare_samples: under load a reading can be rejected
  // (clock high too long), and the tare must still see only the empty scale.
  for (int i = 0; i < 12; ++i) {
    sim.push(1000);
  }
  for (int i = 0; i < 200; ++i) {
    sim.push(1500);
  }
  auto node = std::make_shared<Hx711Node>(opts({{"tare_samples", 3}, {"publish_rate", 50.0},
      {"reference_unit", 10.0}, {"calibration_file", ""}}), chip);
  exec_->add_node(node);
  float weight = -1.0f;
  auto sub = helper_->create_subscription<std_msgs::msg::Float32>("/hx711_node/weight", 10,
      [&](std_msgs::msg::Float32::ConstSharedPtr m) {weight = m->data;});
  EXPECT_TRUE(spin_until([&] {return weight == 50.0f;}, 5s)) << weight;   // (1500 - 1000) / 10
  exec_->remove_node(node);
}

TEST_F(Ros, Hx711CalibrateSaveAndLoad)
{
  const std::string file = ::testing::TempDir() + "xpi_hx711_test/calibration.yaml";
  std::remove(file.c_str());
  {
    auto chip = std::make_shared<FakeGpioChip>();
    Hx711Sim sim(chip, 5, 6);
    for (int i = 0; i < 30; ++i) {
      sim.push(1000);   // empty scale; used up within ~0.3 s
    }
    auto node = std::make_shared<Hx711Node>(opts({{"tare_samples", 3}, {"publish_rate", 100.0},
        {"tare_on_start", false}, {"calibration_file", file}}), chip);
    std::string msg;
    EXPECT_FALSE(node->calibrate(500.0, 2s, msg));
    EXPECT_NE(msg.find("tare the empty scale first"), std::string::npos) << msg;
    ASSERT_TRUE(node->tare(5s));
    EXPECT_DOUBLE_EQ(node->offset(), 1000.0);
    EXPECT_FALSE(node->calibrate(0.0, 2s, msg));                 // no weight given
    EXPECT_FALSE(node->calibrate(500.0, 5s, msg));               // nothing on the scale
    EXPECT_NE(msg.find("did not change"), std::string::npos) << msg;
    for (int i = 0; i < 400; ++i) {
      sim.push(26000);   // 500 g on the scale
    }
    std::this_thread::sleep_for(1500ms);   // the reading thread may be waiting on an empty queue
    ASSERT_TRUE(node->calibrate(500.0, 5s, msg)) << msg;
    EXPECT_NEAR(node->reference_unit(), 50.0, 1e-9);            // (26000 - 1000) / 500
  }
  std::ifstream in(file);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_NE(text.str().find("offset: 1000"), std::string::npos) << text.str();
  EXPECT_NE(text.str().find("reference_unit: 50"), std::string::npos) << text.str();

  // a new node takes both from the file and weighs at once, without a tare
  auto chip = std::make_shared<FakeGpioChip>();
  Hx711Sim sim(chip, 5, 6);
  for (int i = 0; i < 200; ++i) {
    sim.push(11000);
  }
  auto node = std::make_shared<Hx711Node>(opts({{"publish_rate", 50.0}, {"tare_on_start", false},
      {"calibration_file", file}}), chip);
  EXPECT_DOUBLE_EQ(node->reference_unit(), 50.0);
  exec_->add_node(node);
  float weight = -1.0f;
  auto sub = helper_->create_subscription<std_msgs::msg::Float32>("/hx711_node/weight", 10,
      [&](std_msgs::msg::Float32::ConstSharedPtr m) {weight = m->data;});
  EXPECT_TRUE(spin_until([&] {return weight == 200.0f;}, 5s)) << weight;   // (11000 - 1000) / 50
  exec_->remove_node(node);
}

TEST_F(Ros, Hx711MockPublishesRaw)
{
  auto node = std::make_shared<Hx711Node>(opts({{"mock_hardware", true}, {"tare_samples", 1},
      {"calibration_file", ""}}));
  exec_->add_node(node);
  int32_t raw = 0;
  auto sub = helper_->create_subscription<std_msgs::msg::Int32>("/hx711_node/raw", 10,
      [&](std_msgs::msg::Int32::ConstSharedPtr m) {raw = m->data;});
  EXPECT_TRUE(spin_until([&] {return raw > 49000;}, 3s));
  exec_->remove_node(node);
}
