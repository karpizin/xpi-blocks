// Bipolar stepper on an L298N / L293D dual H-bridge. Topics: see stepper_node_base.cpp.
// Replaces the stepper mode of the Python l298_driver_node (which stepped from a Python thread
// with time.sleep): the same topics and parameter names, steps from the real-time thread, an
// acceleration ramp and the ~/cmd_speed watchdog.
#include <algorithm>
#include <cmath>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"

namespace xpi_realtime
{

L298StepperNode::L298StepperNode(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: StepperNodeBase("l298_stepper_node", options, 0.5)
{
  const int64_t pins[4] = {
    declare_int(*this, "stepper_in1_pin", 17, "IN1 (coil A)"),
    declare_int(*this, "stepper_in2_pin", 27, "IN2 (coil A)"),
    declare_int(*this, "stepper_in3_pin", 22, "IN3 (coil B)"),
    declare_int(*this, "stepper_in4_pin", 23, "IN4 (coil B)")};
  const int64_t ena = declare_int(*this, "stepper_enable_pin", -1,
      "ENA (active high), -1 = jumpered on");
  const int64_t enb = declare_int(*this, "stepper_enable_b_pin", -1, "ENB when wired separately, -1 = none");
  const int64_t steps_per_rev = declare_int(*this, "stepper_steps_per_revolution", 200,
      "full steps per revolution (1.8 deg motor: 200); doubled internally for 'half'");
  const double min_delay = declare_number(*this, "stepper_step_delay_s", 0.005,
      "minimum time between steps (caps the step rate)");
  const double max_rpm = declare_number(*this, "stepper_motor_max_rpm", 60.0,
      "speed of cmd_speed 1.0 and of cmd_steps");
  const std::string sequence = declare_string(*this, "sequence", "full",
      "'full' (both coils, most torque), 'wave' (one coil, less current) or 'half' (half steps)");
  const double accel_rpm = declare_number(*this, "acceleration_rpm_per_s", 120.0,
      "speed ramp; 0 = change speed instantly (as the old Python node did)");
  const bool release = declare_bool(*this, "release_when_idle", true,
      "switch the coils off when stopped (no holding torque; an L298 gets hot holding)");
  if (!(min_delay >= 0.0) || !(max_rpm > 0.0) || steps_per_rev <= 0) {
    throw std::invalid_argument(
            "stepper_step_delay_s must be >= 0, stepper_motor_max_rpm > 0 and "
            "stepper_steps_per_revolution > 0");
  }

  chip_ = open_chip(std::move(chip), "L298");
  std::vector<std::unique_ptr<OutputLine>> inputs, enables;
  for (int i = 0; i < 4; ++i) {
    auto line = claim(*chip_, pins[i], false, "IN");
    if (!line) {
      throw std::invalid_argument("stepper_in1_pin .. stepper_in4_pin are required");
    }
    inputs.push_back(std::move(line));
  }
  for (int64_t pin : {ena, enb}) {
    if (auto line = claim(*chip_, pin, false, "EN")) {
      enables.push_back(std::move(line));
    }
  }
  auto drv = std::make_shared<HBridgeDriver>(std::move(inputs), std::move(enables), sequence);
  // steps per revolution of the sequence in use: half steps are twice as many
  const double steps = static_cast<double>(steps_per_rev) * (sequence == "half" ? 2.0 : 1.0);
  double max_speed = max_rpm / 60.0 * steps;
  if (min_delay > 0.0) {
    max_speed = std::min(max_speed, 1.0 / min_delay);
  }
  start(drv, max_speed, accel_rpm / 60.0 * steps, release);
  RCLCPP_INFO(get_logger(), "L298 on IN %ld/%ld/%ld/%ld, '%s' sequence", static_cast<long>(pins[0]),
    static_cast<long>(pins[1]), static_cast<long>(pins[2]), static_cast<long>(pins[3]), sequence.c_str());
}

L298StepperNode::~L298StepperNode() {stop_engine();}  // before the GPIO lines go

}  // namespace xpi_realtime
