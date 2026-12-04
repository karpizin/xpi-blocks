// Stepper motor nodes: A4988/DRV8825 (STEP/DIR) and ULN2003 unipolar motors.
//
// Topics (same as the former Python nodes):
//   ~/cmd_steps  std_msgs/Int32    move by N steps at full speed (relative, accumulates)
//   ~/cmd_speed  std_msgs/Float32  run continuously at -1..1 of the maximum speed (0 stops)
//   ~/position   std_msgs/Int32    steps counted since start
// With cmd_timeout > 0, continuous rotation stops when ~/cmd_speed goes silent for that long
// (a crashed or disconnected publisher must not leave the motor running). Moves by
// ~/cmd_steps are not affected.
// Speed changes follow the acceleration limit, so the motor does not stall or skip.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"

namespace xpi_realtime
{

// ---------------------------------------------------------------- common

StepperNodeBase::StepperNodeBase(const std::string & name, const rclcpp::NodeOptions & options,
  double default_cmd_timeout)
: rclcpp::Node(name, options)
{
  cmd_timeout_ = declare_number(*this, "cmd_timeout", default_cmd_timeout,
      "s: stop continuous rotation when ~/cmd_speed is silent this long; 0 = off");
  if (!(cmd_timeout_ >= 0.0)) {
    throw std::invalid_argument("cmd_timeout must be >= 0");
  }
  mock_ = declare_bool(*this, "mock_hardware", false);
  rt_priority_ = static_cast<int>(declare_int(*this, "rt_priority", 80,
      "SCHED_FIFO priority of the step thread, 0 = normal scheduler"));
  spin_ns_ = static_cast<int64_t>(declare_number(*this, "busy_wait_us", 0.0,
      "busy-wait this long before each step for less jitter (costs CPU)") * 1000.0);
  publish_rate_ = declare_number(*this, "publish_rate", 10.0, "Hz of ~/position");
}

std::shared_ptr<GpioChip> StepperNodeBase::open_chip(std::shared_ptr<GpioChip> injected, const char * what)
{
  const std::string chip_name = declare_string(*this, "gpio_chip", "",
      "gpiochip name or path; empty = the Raspberry Pi header chip");
  if (injected) {
    return injected;
  }
  if (mock_) {
    RCLCPP_WARN(get_logger(), "MOCK mode: no GPIO used");
    return std::make_shared<FakeGpioChip>();
  }
  try {
    return open_gpio_chip(chip_name, std::string("xpi ") + get_name());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "%s GPIO: %s. Start with mock_hardware:=true to run without "
      "hardware.", what, e.what());
    throw HardwareUnavailable(e.what());
  }
}

std::unique_ptr<OutputLine> StepperNodeBase::claim(GpioChip & chip, int64_t pin, bool initial, const char * role)
{
  if (pin < 0) {
    return nullptr;
  }
  try {
    return chip.output(static_cast<unsigned>(pin), initial);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "%s pin GPIO %ld: %s", role, static_cast<long>(pin), e.what());
    throw HardwareUnavailable(e.what());
  }
}

void StepperNodeBase::start(std::shared_ptr<StepperDriver> driver, double max_speed,
  double acceleration, bool release_when_idle)
{
  StepperConfig cfg;
  cfg.max_speed = max_speed;
  cfg.acceleration = acceleration;
  cfg.rt_priority = rt_priority_;
  cfg.spin_ns = spin_ns_;
  cfg.release_when_idle = release_when_idle;
  engine_ = std::make_unique<StepperEngine>(std::move(driver), cfg);

  steps_sub_ = create_subscription<std_msgs::msg::Int32>("~/cmd_steps", 10,
      [this](std_msgs::msg::Int32::ConstSharedPtr m) {
        if (engine_) {engine_->move_by(m->data);}
      });
  speed_sub_ = create_subscription<std_msgs::msg::Float32>("~/cmd_speed", 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        if (!engine_) {return;}
        double f = std::isfinite(m->data) ? std::clamp(static_cast<double>(m->data), -1.0, 1.0) : 0.0;
        {
          std::lock_guard<std::mutex> lk(speed_mu_);
          speed_running_ = f != 0.0;
          speed_time_ = std::chrono::steady_clock::now();
        }
        engine_->set_speed(f * engine_->max_speed());
      });
  if (cmd_timeout_ > 0.0) {
    const double period = std::min(0.1, cmd_timeout_ / 5.0);
    watchdog_timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] {
          bool stale;
          {
            std::lock_guard<std::mutex> lk(speed_mu_);
            stale = speed_running_ && std::chrono::steady_clock::now() - speed_time_ >
            std::chrono::duration<double>(cmd_timeout_);
            if (stale) {
              speed_running_ = false;
            }
          }
          if (stale && engine_) {
            RCLCPP_WARN(get_logger(), "no ~/cmd_speed for %.2f s: stopping", cmd_timeout_);
            engine_->set_speed(0.0);
          }
        });
  }
  pos_pub_ = create_publisher<std_msgs::msg::Int32>("~/position", 10);
  if (publish_rate_ > 0.0) {
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / publish_rate_), [this] {
          if (!engine_) {return;}
          std_msgs::msg::Int32 m;
          m.data = static_cast<int32_t>(engine_->position());
          pos_pub_->publish(m);
        });
  }

  // The thread sets its priority right away; give it a moment, then report.
  for (int i = 0; i < 50 && engine_->rt_error().empty() && rt_priority_ > 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const std::string rt = engine_->rt_error();
  if (!rt.empty()) {
    RCLCPP_WARN(get_logger(), "step thread without real-time priority (%s): step timing will "
      "jitter under load. Grant CAP_SYS_NICE (docker: cap_add: [SYS_NICE]) or set rt_priority:=0 "
      "to silence this.", rt.c_str());
  }
  RCLCPP_INFO(get_logger(), "max %.0f steps/s, acceleration %.0f steps/s^2", max_speed, acceleration);
}

}  // namespace xpi_realtime
