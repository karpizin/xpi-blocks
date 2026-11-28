// Quadrature encoder (wheel or knob): counts edges from libgpiod in its own thread.
//
// Edges are queued by the kernel with timestamps, so none are lost while this process is
// busy, and both channels are decoded in their real order (X4: four counts per cycle).
#include <chrono>
#include <cmath>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"
#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

RotaryEncoderNode::RotaryEncoderNode(
  const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: rclcpp::Node("rotary_encoder_node", options),
  decoder_(static_cast<int>(declare_int(*this, "mode", 4, "counts per quadrature cycle: 1, 2 or 4")))
{
  pin_a_ = static_cast<unsigned>(declare_int(*this, "pin_a", 17, "GPIO (BCM) of channel A"));
  pin_b_ = static_cast<unsigned>(declare_int(*this, "pin_b", 27, "GPIO (BCM) of channel B"));
  sign_ = declare_bool(*this, "reverse", false, "invert the counting direction") ? -1 : 1;
  const double rate = declare_number(*this, "publish_rate", 20.0, "Hz");
  const bool pull_up = declare_bool(*this, "pull_up", true, "enable the internal pull-ups");
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 50,
      "SCHED_FIFO priority of the edge thread, 0 = normal"));
  const bool mock = declare_bool(*this, "mock_hardware", false);
  mock_rate_ = declare_number(*this, "mock_edges_per_s", 400.0,
      "mock mode: simulated edges per second (forward rotation)");
  if (!(rate > 0.0)) {
    throw std::invalid_argument("publish_rate must be > 0");
  }

  if (chip) {
    chip_ = std::move(chip);
  } else if (mock) {
    mock_chip_ = std::make_shared<FakeGpioChip>();
    chip_ = mock_chip_;
    RCLCPP_WARN(get_logger(), "MOCK mode: simulated encoder at %.0f edges/s, no GPIO used", mock_rate_);
  } else {
    try {
      chip_ = open_gpio_chip(chip_name, "xpi rotary_encoder");
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "encoder GPIO: %s. Not falling back to simulated data; "
        "start with mock_hardware:=true to run without hardware.", e.what());
      throw HardwareUnavailable(e.what());
    }
  }
  input_ = chip_->edges({pin_a_, pin_b_}, pull_up ? Bias::kPullUp : Bias::kAsIs);
  // Levels right after the request: edges from now on are queued, so decoding starts
  // from a state consistent with them.
  const auto lv = input_->levels();
  init_a_ = lv[0];
  init_b_ = lv[1];

  ticks_pub_ = create_publisher<std_msgs::msg::Int32>("~/ticks", 10);
  vel_pub_ = create_publisher<std_msgs::msg::Float32>("~/velocity", 10);
  last_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {publish();});

  thread_ = std::thread(&RotaryEncoderNode::edge_thread, this);
  if (mock_chip_) {
    mock_ = std::thread(&RotaryEncoderNode::mock_thread, this);
  }
  RCLCPP_INFO(get_logger(), "encoder X%d on GPIO %u/%u (%s)", decoder_.mode(), pin_a_, pin_b_,
    chip_->name().c_str());
}

RotaryEncoderNode::~RotaryEncoderNode()
{
  running_ = false;
  if (mock_.joinable()) {
    mock_.join();
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

void RotaryEncoderNode::edge_thread()
{
  std::string err;
  if (!make_realtime(rt_priority_, &err)) {
    RCLCPP_WARN(get_logger(), "edge thread without real-time priority (%s); "
      "edges are still timestamped by the kernel, only latency grows", err.c_str());
  }
  bool a = init_a_, b = init_b_;
  decoder_.reset(a, b);
  std::vector<EdgeEvent> events;
  while (running_) {
    events.clear();
    try {
      if (!input_->wait(std::chrono::milliseconds(100), events)) {
        continue;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "%s; encoder stopped", e.what());
      return;
    }
    for (const auto & ev : events) {
      // The level comes from the event itself, not from a later read of the line.
      if (ev.offset == pin_a_) {
        a = ev.rising;
      } else if (ev.offset == pin_b_) {
        b = ev.rising;
      }
      decoder_.update(a, b);
    }
    ticks_ = decoder_.count() * sign_;
    errors_ = decoder_.errors();
  }
}

void RotaryEncoderNode::mock_thread()
{
  // A leads B: (A,B) = 10, 11, 01, 00, ...
  static const bool seq[4][2] = {{true, false}, {true, true}, {false, true}, {false, false}};
  const int64_t period = static_cast<int64_t>(1e9 / std::max(mock_rate_, 1.0));
  int64_t t = monotonic_ns();
  int i = 0;
  while (running_) {
    t += period;
    sleep_until_ns(t);
    const bool * s = seq[i];
    mock_chip_->drive(pin_a_, s[0]);
    mock_chip_->drive(pin_b_, s[1]);
    i = (i + 1) % 4;
  }
}

void RotaryEncoderNode::publish()
{
  const int64_t t = ticks_.load();
  std_msgs::msg::Int32 m;
  m.data = static_cast<int32_t>(t);
  ticks_pub_->publish(m);

  const rclcpp::Time now = rclcpp::Clock(RCL_STEADY_TIME).now();
  const double dt = (now - last_time_).seconds();
  if (dt > 0.0) {
    std_msgs::msg::Float32 v;
    v.data = static_cast<float>(static_cast<double>(t - last_ticks_) / dt);
    vel_pub_->publish(v);
  }
  last_ticks_ = t;
  last_time_ = now;

  const uint64_t e = errors_.load();
  if (e != reported_errors_) {
    RCLCPP_WARN(get_logger(), "%lu impossible transitions so far (both channels changed at "
      "once): edges are being missed, check wiring/noise or lower the encoder rate",
      static_cast<unsigned long>(e));
    reported_errors_ = e;
  }
}

}  // namespace xpi_realtime
