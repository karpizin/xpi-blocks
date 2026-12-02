# RC Interpreter

The RC Interpreter block converts raw RC channel arrays into higher-level robot
commands such as `geometry_msgs/Twist` and discrete action topics. It is
designed to sit after SBUS, CRSF, or PPM receiver nodes and normalize channel
behavior with deadzone, expo, scaling, and optional mode switches.

## Typical Use

Use this block when you already have a receiver node publishing channel data and
you want stable semantic control outputs for driving, steering, camera pan/tilt,
or mode selection.

## Key Capabilities

* Map throttle and steering channels into `Twist`
* Apply deadzone and exponential response curves
* Convert auxiliary channels into booleans or discrete states
* Keep downstream control nodes independent from receiver protocol details

## Implementation

The current implementation lives in:

* `src/xpi_inputs/xpi_inputs/rc_interpreter_node.py`

## Related Blocks

* `blocks/inputs/rc_sbus/README.md`
* `blocks/inputs/rc_crsf/README.md`
* `blocks/inputs/rc_ppm/README.md`
* `blocks/inputs/joy_mapper/README.md`

## Parameters (safety)
*   `deadzone` (float, default: `0.05`): stick travel ignored around the centre (0..<1); the
    rest of the travel is rescaled so there is no jump at its edge.
*   `signal_timeout` (float, default: `0.3`): seconds without a `Joy` message (receiver gone,
    signal lost) before one zero `Twist` is sent, so the robot stops at once; afterwards the
    input stays silent and `cmd_vel_mux` falls back to the next input. 0 = off.

Stick values that are NaN count as centred; values outside ±1 are clamped.
