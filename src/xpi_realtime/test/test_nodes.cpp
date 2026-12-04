// The ROS nodes with an injected fake GPIO chip (and the LD19 simulator).
#include <gtest/gtest.h>

#include <atomic>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <chrono>
#include <functional>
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
  EXPECT_THROW(Ld19Node(opts({{"port", "/dev/does-not-exist"}})), HardwareUnavailable);
  EXPECT_THROW(Hx711Node(opts({{"gpio_chip", "/dev/does-not-exist"}})), HardwareUnavailable);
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
