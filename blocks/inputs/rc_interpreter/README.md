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

## 🚀 Quick Start

The receiver node publishes the sticks as `sensor_msgs/Joy` on its `~/joy`;
`rc_interpreter.launch.py` listens on the receiver you name:

```bash
ros2 launch xpi_inputs sbus.launch.py                      # or crsf.launch.py, ppm.launch.py
ros2 launch xpi_inputs rc_interpreter.launch.py receiver:=sbus max_linear_speed:=0.5
ros2 topic echo /cmd_vel/rc
```
`receiver` is `sbus`, `crsf` or `ppm`: the input is `/<receiver>_receiver/joy`, the name the
receiver's launch file gives it. Started on its own, the node listens on `/sbus_receiver/joy`;
for other topics or switch bindings set the parameters:

```bash
ros2 run xpi_inputs rc_interpreter_node --ros-args \
    -p input_joy_topic:=/crsf_receiver/joy -p switch_bindings:="['4:/rc/arm:Bool:0.5']"
```

## 📡 Interface
### Subscribers
*   `input_joy_topic` (`sensor_msgs/Joy`): channels as `axes`, -1..1.

### Publishers
*   `cmd_vel/rc` (`geometry_msgs/Twist`): an input of [cmd_vel_mux](../../actuators/cmd_vel_mux/README.md)
    (its priorities and the emergency stop apply).
*   One topic per `switch_bindings` entry (`std_msgs/Bool` or `std_msgs/Int32`), published when
    the switch changes.

### Parameters
*   `input_joy_topic` (string, default: `/sbus_receiver/joy`).
*   `ch_throttle` (int, default: `2`), `ch_steering` (int, default: `0`): indices in `axes`
    (CH3 and CH1 on most transmitters).
*   `max_linear_speed` (float, default: `1.0`, m/s), `max_angular_speed` (float, default: `2.0`, rad/s).
*   `expo_throttle` (float, default: `0.0`), `expo_steering` (float, default: `0.2`): 0 = linear,
    1 = very soft around the centre.
*   `switch_bindings` (string list, default: `[]`): `"channel:topic:Bool|Int32[:threshold]"`, e.g.
    `"4:/rc/arm:Bool:0.5"`; the switch is on above the threshold (default 0.5).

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
