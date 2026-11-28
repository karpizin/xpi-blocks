// A4988 / DRV8825 STEP/DIR stepper driver. Topics: see stepper_node_base.cpp.
#include <algorithm>
#include <cmath>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"

namespace xpi_realtime
{

// ---------------------------------------------------------------- A4988 / DRV8825

A4988DriverNode::A4988DriverNode(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: StepperNodeBase("a4988_driver_node", options)
{
  const int64_t step_pin = declare_int(*this, "step_pin", 17, "GPIO (BCM) of STEP");
  const int64_t dir_pin = declare_int(*this, "dir_pin", 27, "GPIO (BCM) of DIR");
  const int64_t enable_pin = declare_int(*this, "enable_pin", -1, "GPIO of EN (active low), -1 = not wired");
  const auto ms_pins = declare_int_list(*this, "microstep_pins", "MS1..MS3 (A4988) / M0..M2 (DRV8825), "
      "empty when set by jumpers");
  const int64_t microsteps = declare_int(*this, "microstep_setting", 1, "1, 2, 4, 8, 16 (32 on DRV8825)");
  const std::string driver = declare_string(*this, "driver", "a4988", "'a4988' or 'drv8825'");
  const int64_t full_steps = declare_int(*this, "steps_per_revolution_fullstep", 200);
  const double max_rpm = declare_number(*this, "motor_max_rpm", 60.0, "speed of cmd_speed 1.0 and of cmd_steps");
  const double min_interval = declare_number(*this, "step_delay_s", 0.0001,
      "minimum time between steps, caps the step rate");
  const double accel_rpm = declare_number(*this, "acceleration_rpm_per_s", 120.0,
      "speed ramp; 0 = change speed instantly (as the old Python node did)");
  const double pulse_us = declare_number(*this, "pulse_width_us", 2.0,
      "STEP high time (A4988 >= 1 us, DRV8825 >= 1.9 us)");
  const bool invert = declare_bool(*this, "invert_direction", false);
  const bool release = declare_bool(*this, "disable_when_idle", true,
      "pull EN high when stopped (no holding torque, no heat)");

  if (!ms_pins.empty() && ms_pins.size() != 3) {
    throw std::invalid_argument("microstep_pins needs 3 pins (MS1, MS2, MS3) or none");
  }
  const std::vector<bool> ms_levels = microstep_levels(driver, static_cast<int>(microsteps));

  chip_ = open_chip(std::move(chip), "A4988");
  auto step = claim(*chip_, step_pin, false, "STEP");
  auto dir = claim(*chip_, dir_pin, false, "DIR");
  auto en = claim(*chip_, enable_pin, true, "EN");  // high = disabled
  if (!step || !dir) {
    throw std::invalid_argument("step_pin and dir_pin are required");
  }
  for (size_t i = 0; i < ms_pins.size(); ++i) {
    ms_lines_.push_back(claim(*chip_, ms_pins[i], ms_levels[i], "microstep"));
  }

  const double steps_per_rev = static_cast<double>(full_steps * microsteps);
  double max_speed = max_rpm / 60.0 * steps_per_rev;
  if (min_interval > 0.0) {
    max_speed = std::min(max_speed, 1.0 / min_interval);
  }
  auto drv = std::make_shared<StepDirDriver>(std::move(step), std::move(dir), std::move(en),
      static_cast<int64_t>(pulse_us * 1000.0), invert);
  start(drv, max_speed, accel_rpm / 60.0 * steps_per_rev, release);
  RCLCPP_INFO(get_logger(), "%s on STEP %ld / DIR %ld, 1/%ld microstepping", driver.c_str(),
    static_cast<long>(step_pin), static_cast<long>(dir_pin), static_cast<long>(microsteps));
}

A4988DriverNode::~A4988DriverNode() {stop_engine();}  // before the GPIO lines go

}  // namespace xpi_realtime
