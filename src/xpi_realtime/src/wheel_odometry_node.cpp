// Wheel odometry of a differential drive from two quadrature encoders on the Pi's GPIO.
//
// The same parameters and output as xpi_navigation's diff_drive_odometry_node, but the counts
// come straight from the kernel's edge events (as in rotary_encoder_node) instead of two
// ~/ticks topics: the topics and the odometry timer are not in step, so a period saw 0, 1 or 2
// new counts and the speed in odom jumped. Here the pose comes from the counts at publish time
// and the speeds from the edge timestamps (odometry.hpp).
//
//   odom          nav_msgs/Odometry   pose and twist, odom_frame -> base_frame
//   TF            odom_frame -> base_frame (publish_tf)
//   ~/left_ticks, ~/right_ticks  std_msgs/Int32   the counts (sign as configured)
#include <cmath>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"
#include "xpi_realtime/realtime.hpp"

namespace xpi_realtime
{

WheelOdometryNode::WheelOdometryNode(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: rclcpp::Node("wheel_odometry", options), speed_{WheelSpeed(1.0), WheelSpeed(1.0)}
{
  const int64_t pins[4] = {
    declare_int(*this, "left_pin_a", 17), declare_int(*this, "left_pin_b", 27),
    declare_int(*this, "right_pin_a", 22), declare_int(*this, "right_pin_b", 23)};
  const int mode = static_cast<int>(declare_int(*this, "mode", 4, "counts per quadrature cycle: 1, 2 or 4"));
  const bool pull_up = declare_bool(*this, "pull_up", true, "enable the internal pull-ups");
  const double tpr = declare_number(*this, "ticks_per_revolution", 1440.0,
      "counts per wheel turn (gearbox and the mode included)");
  const double radius = declare_number(*this, "wheel_radius", 0.033, "m");
  separation_ = declare_number(*this, "wheel_separation", 0.15, "m, as diff_drive_node");
  const bool inv_l = declare_bool(*this, "invert_left", false, "the encoder counts down going forward");
  const bool inv_r = declare_bool(*this, "invert_right", false);
  const double rate = declare_number(*this, "publish_rate", 20.0, "Hz");
  odom_frame_ = declare_string(*this, "odom_frame", "odom");
  base_frame_ = declare_string(*this, "base_frame", "base_link");
  const bool publish_tf = declare_bool(*this, "publish_tf", true);
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 50,
      "SCHED_FIFO priority of the edge thread, 0 = normal"));
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  const bool mock = declare_bool(*this, "mock_hardware", false);
  mock_rate_ = declare_number(*this, "mock_edges_per_s", 400.0,
      "mock mode: edges per second of the left wheel (the right one turns 10 % slower)");
  if (!(tpr > 0.0) || !(radius > 0.0) || !(separation_ > 0.0) || !(rate > 0.0)) {
    throw std::invalid_argument("ticks_per_revolution, wheel_radius, wheel_separation and "
            "publish_rate must be positive");
  }
  m_per_tick_ = 2.0 * M_PI * radius / tpr;
  speed_[0] = WheelSpeed(m_per_tick_);
  speed_[1] = WheelSpeed(m_per_tick_);
  for (int i = 0; i < 2; ++i) {
    Wheel w(mode);
    w.pin_a = static_cast<unsigned>(pins[2 * i]);
    w.pin_b = static_cast<unsigned>(pins[2 * i + 1]);
    w.sign = (i == 0 ? inv_l : inv_r) ? -1 : 1;
    wheels_.push_back(std::move(w));
  }

  if (chip) {
    chip_ = std::move(chip);
  } else if (mock) {
    mock_chip_ = std::make_shared<FakeGpioChip>();
    chip_ = mock_chip_;
    RCLCPP_WARN(get_logger(), "MOCK mode: simulated wheels (left %.0f edges/s), no GPIO used", mock_rate_);
  } else {
    try {
      chip_ = open_gpio_chip(chip_name, "xpi wheel_odometry");
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "encoder GPIO: %s. Not falling back to simulated data; "
        "start with mock_hardware:=true to run without hardware.", e.what());
      throw HardwareUnavailable(e.what());
    }
  }
  try {
    input_ = chip_->edges({wheels_[0].pin_a, wheels_[0].pin_b, wheels_[1].pin_a, wheels_[1].pin_b},
        pull_up ? Bias::kPullUp : Bias::kAsIs);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "encoder pins: %s", e.what());
    throw HardwareUnavailable(e.what());
  }
  // levels right after the request: decoding starts consistent with the queued edges
  const auto lv = input_->levels();
  for (int i = 0; i < 2; ++i) {
    wheels_[i].a = lv[2 * i];
    wheels_[i].b = lv[2 * i + 1];
    wheels_[i].decoder.reset(wheels_[i].a, wheels_[i].b);
  }

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  ticks_pub_[0] = create_publisher<std_msgs::msg::Int32>("~/left_ticks", 10);
  ticks_pub_[1] = create_publisher<std_msgs::msg::Int32>("~/right_ticks", 10);
  if (publish_tf) {
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {publish();});
  thread_ = std::thread(&WheelOdometryNode::edge_thread, this);
  if (mock_chip_) {
    mock_ = std::thread(&WheelOdometryNode::mock_thread, this);
  }
  RCLCPP_INFO(get_logger(), "wheel odometry: encoders X%d on GPIO %u/%u and %u/%u, %.3f mm per tick",
    mode, wheels_[0].pin_a, wheels_[0].pin_b, wheels_[1].pin_a, wheels_[1].pin_b, m_per_tick_ * 1000.0);
}

WheelOdometryNode::~WheelOdometryNode()
{
  running_ = false;
  if (mock_.joinable()) {
    mock_.join();
  }
  if (thread_.joinable()) {
    thread_.join();
  }
}

void WheelOdometryNode::edge_thread()
{
  std::string err;
  if (!mock_chip_ && !make_realtime(rt_priority_, &err)) {
    RCLCPP_WARN(get_logger(), "edge thread without real-time priority (%s); edges are still "
      "timestamped by the kernel, only latency grows", err.c_str());
  }
  std::vector<EdgeEvent> events;
  while (running_) {
    events.clear();
    try {
      if (!input_->wait(std::chrono::milliseconds(100), events)) {
        continue;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "%s; odometry stopped", e.what());
      return;
    }
    std::lock_guard<std::mutex> lk(mu_);
    for (const auto & ev : events) {
      for (auto & w : wheels_) {
        if (ev.offset != w.pin_a && ev.offset != w.pin_b) {
          continue;
        }
        (ev.offset == w.pin_a ? w.a : w.b) = ev.rising;   // the level from the event itself
        if (w.decoder.update(w.a, w.b) != 0) {
          w.last_edge_ns = ev.timestamp_ns;
        }
      }
    }
  }
}

void WheelOdometryNode::mock_thread()
{
  // both wheels forward, the right one 10 % slower: a gentle right-hand curve
  static const bool seq[4][2] = {{true, false}, {true, true}, {false, true}, {false, false}};
  const double rates[2] = {std::max(mock_rate_, 1.0), std::max(mock_rate_ * 0.9, 1.0)};
  int64_t next[2];
  int phase[2] = {0, 0};
  next[0] = next[1] = monotonic_ns();
  while (running_) {
    const int i = next[0] <= next[1] ? 0 : 1;
    sleep_until_ns(next[i]);
    const bool * s = seq[phase[i]];
    mock_chip_->drive_at(wheels_[i].pin_a, s[0], next[i]);
    mock_chip_->drive_at(wheels_[i].pin_b, s[1], next[i]);
    phase[i] = (phase[i] + 1) % 4;
    next[i] += static_cast<int64_t>(1e9 / rates[i]);
  }
}

Pose2D WheelOdometryNode::pose() const
{
  std::lock_guard<std::mutex> lk(mu_);
  return pose_;
}

int64_t WheelOdometryNode::count(int side) const
{
  std::lock_guard<std::mutex> lk(mu_);
  return wheels_[side].decoder.count() * wheels_[side].sign;
}

void WheelOdometryNode::publish()
{
  int64_t counts[2], edges[2];
  uint64_t errors = 0;
  Pose2D p;
  double v[2];
  const int64_t now_ns = monotonic_ns();
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (int i = 0; i < 2; ++i) {
      counts[i] = wheels_[i].decoder.count() * wheels_[i].sign;
      edges[i] = wheels_[i].last_edge_ns;
      errors += wheels_[i].decoder.errors();
    }
    const double dl = static_cast<double>(counts[0] - used_[0]) * m_per_tick_;
    const double dr = static_cast<double>(counts[1] - used_[1]) * m_per_tick_;
    used_[0] = counts[0];
    used_[1] = counts[1];
    pose_ = integrate(pose_, dl, dr, separation_);
    p = pose_;
    for (int i = 0; i < 2; ++i) {
      v[i] = speed_[i].update(counts[i], edges[i], now_ns);
    }
  }

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = now();
  msg.header.frame_id = odom_frame_;
  msg.child_frame_id = base_frame_;
  msg.pose.pose.position.x = p.x;
  msg.pose.pose.position.y = p.y;
  msg.pose.pose.orientation.z = std::sin(p.theta / 2.0);
  msg.pose.pose.orientation.w = std::cos(p.theta / 2.0);
  msg.twist.twist.linear.x = (v[0] + v[1]) / 2.0;
  msg.twist.twist.angular.z = (v[1] - v[0]) / separation_;
  // planar robot: z, roll and pitch fixed (tiny variance), x / y / yaw drift (larger)
  const double cov[6] = {0.01, 0.01, 1e-6, 1e-6, 1e-6, 0.03};
  for (int i = 0; i < 6; ++i) {
    msg.pose.covariance[i * 7] = cov[i];
    msg.twist.covariance[i * 7] = cov[i];
  }
  odom_pub_->publish(msg);
  if (tf_) {
    geometry_msgs::msg::TransformStamped t;
    t.header = msg.header;
    t.child_frame_id = base_frame_;
    t.transform.translation.x = p.x;
    t.transform.translation.y = p.y;
    t.transform.rotation = msg.pose.pose.orientation;
    tf_->sendTransform(t);
  }
  for (int i = 0; i < 2; ++i) {
    std_msgs::msg::Int32 m;
    m.data = static_cast<int32_t>(counts[i]);
    ticks_pub_[i]->publish(m);
  }
  if (errors != reported_errors_) {
    RCLCPP_WARN(get_logger(), "%lu impossible encoder transitions so far: edges are being missed "
      "(wiring, noise, or an encoder faster than the GPIO)", static_cast<unsigned long>(errors));
    reported_errors_ = errors;
  }
}

}  // namespace xpi_realtime
