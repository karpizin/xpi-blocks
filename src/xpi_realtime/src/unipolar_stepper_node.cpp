// ULN2003 + 4-phase unipolar stepper (28BYJ-48). Topics: see stepper_node_base.cpp.
#include <algorithm>
#include <cmath>

#include "xpi_realtime/nodes.hpp"
#include "xpi_realtime/params.hpp"

namespace xpi_realtime
{

// ---------------------------------------------------------------- ULN2003 unipolar

UnipolarStepperNode::UnipolarStepperNode(const rclcpp::NodeOptions & options, std::shared_ptr<GpioChip> chip)
: StepperNodeBase("unipolar_stepper_node", options)
{
  const int64_t pins[4] = {
    declare_int(*this, "in1_pin", 17), declare_int(*this, "in2_pin", 27),
    declare_int(*this, "in3_pin", 22), declare_int(*this, "in4_pin", 23)};
  const int64_t steps_per_rev = declare_int(*this, "steps_per_revolution", 2048,
      "28BYJ-48: 2048 with 'wave'/'full', 4096 with 'half'");
  const double delay_ms = declare_number(*this, "step_delay_ms", 2.0,
      "minimum time between steps (sets the maximum speed)");
  const std::string sequence = declare_string(*this, "sequence", "wave",
      "'wave' (one coil), 'full' (two coils, more torque) or 'half' (half steps)");
  const double accel_rpm = declare_number(*this, "acceleration_rpm_per_s", 30.0,
      "speed ramp; 0 = change speed instantly");
  const bool release = declare_bool(*this, "release_when_idle", true,
      "switch the coils off when stopped (no holding torque, no heat)");
  if (!(delay_ms > 0.0)) {
    throw std::invalid_argument("step_delay_ms must be > 0");
  }

  chip_ = open_chip(std::move(chip), "ULN2003");
  std::vector<std::unique_ptr<OutputLine>> coils;
  for (int i = 0; i < 4; ++i) {
    coils.push_back(claim(*chip_, pins[i], false, "coil"));
  }
  auto drv = std::make_shared<UnipolarDriver>(std::move(coils), sequence);
  start(drv, 1000.0 / delay_ms, accel_rpm / 60.0 * static_cast<double>(steps_per_rev), release);
}

UnipolarStepperNode::~UnipolarStepperNode() {stop_engine();}

}  // namespace xpi_realtime
