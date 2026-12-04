// The ROS 2 nodes of this package. Each constructor takes an optional GPIO chip so tests
// can inject a FakeGpioChip; by default the node opens the real chip, or a fake one
// when mock_hardware is true.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "xpi_realtime/gpio.hpp"
#include "xpi_realtime/hx711.hpp"
#include "xpi_realtime/ld19_protocol.hpp"
#include "xpi_realtime/odometry.hpp"
#include "xpi_realtime/quadrature.hpp"
#include "xpi_realtime/stepper.hpp"

namespace xpi_realtime
{

// Hardware could not be opened and mock_hardware is false: the node refuses to run on
// invented data (same policy as xpi_commons.hardware.hardware_unavailable in Python).
class HardwareUnavailable : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class RotaryEncoderNode : public rclcpp::Node
{
public:
  explicit RotaryEncoderNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<GpioChip> chip = nullptr);
  ~RotaryEncoderNode() override;

  int64_t ticks() const {return ticks_.load();}
  uint64_t errors() const {return errors_.load();}

private:
  void edge_thread();
  void mock_thread();
  void publish();

  unsigned pin_a_, pin_b_;
  int sign_;
  bool init_a_ = false, init_b_ = false;
  std::shared_ptr<GpioChip> chip_;
  std::shared_ptr<FakeGpioChip> mock_chip_;
  std::unique_ptr<EdgeInput> input_;
  QuadratureDecoder decoder_;
  std::atomic<int64_t> ticks_{0};
  std::atomic<uint64_t> errors_{0};
  std::atomic<bool> running_{true};
  double mock_rate_ = 0.0;
  int rt_priority_ = 0;
  std::thread thread_, mock_;

  int64_t last_ticks_ = 0;
  rclcpp::Time last_time_;
  uint64_t reported_errors_ = 0;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr ticks_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// Shared ROS side of the stepper nodes: ~/cmd_steps, ~/cmd_speed, ~/position.
class StepperNodeBase : public rclcpp::Node
{
public:
  StepperEngine & engine() {return *engine_;}

protected:
  StepperNodeBase(const std::string & name, const rclcpp::NodeOptions & options);
  // Subclasses build the driver, then call start().
  void start(std::shared_ptr<StepperDriver> driver, double max_speed, double acceleration,
    bool release_when_idle);
  std::shared_ptr<GpioChip> open_chip(std::shared_ptr<GpioChip> injected, const char * what);
  std::unique_ptr<OutputLine> claim(GpioChip & chip, int64_t pin, bool initial, const char * role);
  // Stops the step thread and de-energizes; subclasses call it first in their destructor,
  // while their GPIO lines and chip still exist.
  void stop_engine() {engine_.reset();}

  bool mock_ = false;

private:
  std::unique_ptr<StepperEngine> engine_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr steps_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pos_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int rt_priority_ = 0;
  int64_t spin_ns_ = 0;
  double publish_rate_ = 10.0;
};

class A4988DriverNode : public StepperNodeBase
{
public:
  explicit A4988DriverNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<GpioChip> chip = nullptr);
  ~A4988DriverNode() override;

private:
  std::shared_ptr<GpioChip> chip_;
  std::vector<std::unique_ptr<OutputLine>> ms_lines_;
};

class UnipolarStepperNode : public StepperNodeBase
{
public:
  explicit UnipolarStepperNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<GpioChip> chip = nullptr);
  ~UnipolarStepperNode() override;

private:
  std::shared_ptr<GpioChip> chip_;
};

class Hx711Node : public rclcpp::Node
{
public:
  explicit Hx711Node(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<GpioChip> chip = nullptr);
  ~Hx711Node() override;

  // Averages the next tare_samples readings into the zero offset; false on timeout.
  bool tare(std::chrono::milliseconds timeout);
  // With `weight` (in the unit ~/weight should have) on the scale: averages the next
  // tare_samples readings and sets reference_unit = (mean - offset) / weight. The message
  // says what happened. Needs a tare first.
  bool calibrate(double weight, std::chrono::milliseconds timeout, std::string & message);
  double offset() const;
  double reference_unit() const;
  const Hx711 * adc() const {return adc_.get();}

private:
  void run();
  bool read_one(int32_t & raw);
  // Waits for the mean of the next tare_samples readings; false on timeout / shutdown.
  bool measure(std::chrono::milliseconds timeout, double & mean);
  bool load_calibration();
  void save_calibration();

  std::shared_ptr<GpioChip> chip_;
  std::unique_ptr<Hx711> adc_;   // null in mock mode
  bool mock_ = false;
  int average_ = 1;
  int tare_samples_ = 15;
  int rt_priority_ = 50;
  int64_t period_ns_ = 0;
  std::string calibration_file_;   // empty: nothing saved

  mutable std::mutex mu_;
  std::condition_variable cv_;
  bool running_ = true;
  // averaging of the next readings, for a tare or a calibration
  int collect_left_ = 0;
  double collect_sum_ = 0.0;
  double collect_mean_ = 0.0;
  bool collect_is_start_tare_ = false;   // tare_on_start: apply without anyone waiting
  uint64_t collect_done_ = 0;            // counts finished averages
  double offset_ = 0.0;
  double ref_unit_ = 1.0;
  bool have_offset_ = false;
  std::thread thread_;

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr raw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr weight_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tare_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calibrate_srv_;
};

// Wheel odometry of a differential drive from two quadrature encoders on GPIO, in one node:
// counts from kernel edge events (as rotary_encoder_node), odometry at publish_rate with the
// wheel speeds from the edge timestamps.
class WheelOdometryNode : public rclcpp::Node
{
public:
  explicit WheelOdometryNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<GpioChip> chip = nullptr);
  ~WheelOdometryNode() override;

  Pose2D pose() const;
  int64_t count(int side) const;
  void publish();

private:
  struct Wheel
  {
    unsigned pin_a, pin_b;
    int sign;
    bool a = false, b = false;
    QuadratureDecoder decoder;
    int64_t last_edge_ns = 0;
    explicit Wheel(int mode) : decoder(mode) {}
  };
  void edge_thread();
  void mock_thread();

  std::shared_ptr<GpioChip> chip_;
  std::shared_ptr<FakeGpioChip> mock_chip_;
  std::unique_ptr<EdgeInput> input_;
  std::vector<Wheel> wheels_;
  mutable std::mutex mu_;                 // wheels_ counts / timestamps, pose_
  double m_per_tick_, separation_;
  std::string odom_frame_, base_frame_;
  double mock_rate_ = 0.0;
  int rt_priority_ = 50;
  Pose2D pose_;
  int64_t used_[2] = {0, 0};
  WheelSpeed speed_[2];
  uint64_t reported_errors_ = 0;
  std::atomic<bool> running_{true};
  std::thread thread_, mock_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr ticks_pub_[2];
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class Ld19Node : public rclcpp::Node
{
public:
  explicit Ld19Node(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~Ld19Node() override;

  // Bytes as they come from the serial port (the reader thread and the tests call this).
  void feed(const uint8_t * data, size_t len);
  const ld19::Parser & parser() const {return parser_;}

private:
  void serial_thread();
  void mock_thread();
  bool open_port();

  std::string port_;
  int baudrate_;
  std::string frame_id_;
  ld19::Parser parser_;
  std::unique_ptr<ld19::ScanAssembler> assembler_;
  rclcpp::Time scan_start_;
  bool have_start_ = false;
  int fd_ = -1;
  std::atomic<bool> running_{true};
  std::thread thread_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  uint64_t last_crc_errors_ = 0;
};

}  // namespace xpi_realtime
