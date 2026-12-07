# Actuator Lifecycle: Configure, Activate, Guaranteed Stop

The nodes that move things are ROS 2 **managed (lifecycle) nodes**, derived from
`xpi_commons.actuator.ActuatorNode`:

| Node | Block |
| :--- | :--- |
| `tb6612_driver_node` | [DC motors (TB6612)](../blocks/actuators/motors_dc/README.md) |
| `l298_driver_node` (DC mode) | [DC motors (L298)](../blocks/actuators/motors_dc/README.md) |
| `vnh2sp30_node` | [VNH2SP30](../blocks/actuators/motors_dc/vnh2sp30.md) |
| `pca9685_motor_node` | [I2C motor HAT](../blocks/actuators/motors_i2c/README.md) |
| `esc_driver` | [ESC](../blocks/actuators/motors_esc/README.md) |
| `pca9685_node` | [Servos / PWM (PCA9685)](../blocks/actuators/servos/README.md) |
| `direct_servo_node` | [Servo on a GPIO](../blocks/actuators/servos/direct_gpio/README.md) |

The C++ stepper nodes (`xpi_realtime`) follow in a later release.

## 🔄 States

| State | Hardware | Outputs | Commands |
| :--- | :--- | :--- | :--- |
| **unconfigured** | not opened: no pin is touched | — | ignored |
| **inactive** | opened | stopped and disabled (STBY / EN low, servos without pulses, ESC at its stop value) | ignored |
| **active** | opened | driven by the commands | accepted |
| **finalized** | closed | stopped, then released | ignored |

| Transition | What the node does |
| :--- | :--- |
| `configure` | opens the GPIOs / I2C bus with every output stopped and disabled |
| `activate` | enables the outputs (TB6612 STBY and VNH2SP30 EN high, the servo moves to `initial_value`) |
| `deactivate` | **stops and disables, always first**: the state changes before the stop, so no command slips through; if the stop fails the transition is an error, and the error handling stops, disables and closes again |
| `cleanup` | closes the hardware |
| `shutdown` | stop, disable, close, from any state |

Ctrl-C and `ros2 launch` stopping the node do not run a transition: the node then stops,
disables and closes in `destroy_node`, as before. The command watchdog (`cmd_timeout`) still
stops a motor whose commands stop coming while the node is active (motor drivers, and `pca9685_node` and
`direct_servo_node` when `cmd_timeout` > 0).

A command that arrives while the node is not active is dropped, with one warning per period:
`command ignored: the node is inactive (ros2 lifecycle set /motor_driver activate)`.

## 🚀 Starting

`autostart` (default `true`) configures and activates the node as soon as it starts, so
`ros2 run` and the launch files behave as before; missing hardware still ends the process with
one error line and exit code 1.

With `autostart:=false` the node waits, unconfigured, and touches no pin until something brings
it up, for example after the e-stop, the sensors or the mux are ready:

```bash
ros2 launch xpi_actuators tb6612.launch.py autostart:=false
ros2 lifecycle set /motor_driver configure     # GPIOs opened, motors stopped, STBY low
ros2 lifecycle set /motor_driver activate      # STBY high, commands accepted
ros2 lifecycle set /motor_driver deactivate    # motors stopped, STBY low
ros2 lifecycle get /motor_driver
```

Any lifecycle manager works: launch_ros `LifecycleNode` with `ChangeState` events, or
`nav2_lifecycle_manager` (set `bond_timeout: 0.0`, these nodes do not create a bond).

The project's own manager, `estop_lifecycle_manager_node`, ties the drivers to the emergency
stop: it deactivates them while the e-stop of `cmd_vel_mux_node` holds or the mux is silent,
and activates them again when it is released (see the
[cmd_vel mux block](../blocks/actuators/cmd_vel_mux/README.md#-drivers-off-during-a-stop-estop_lifecycle_manager)).
The rover launch file starts it.

## 🦾 Servos: hold or release

When deactivated, `pca9685_node` turns every channel off and `direct_servo_node` stops its
pulses: the servos go limp. An arm under load would drop, so both have `hold_on_deactivate`
(default `false`): with `true` the pulses stay on when deactivated and the servos keep their
position; commands are still ignored. `cleanup`, `shutdown` and the end of the process release
them in any case.

An ESC or a motor on a PCA9685 channel needs the node's command watchdog: `cmd_timeout`,
`watched_channels`, `failsafe_value` (see the [servo block](../blocks/actuators/servos/README.md)).
Watched channels stop on `deactivate` even with `hold_on_deactivate:=true`.

`pca9685_node` also turns every channel off when it is configured: the chip keeps generating
its last pulses after the node has exited, so a restart used to resume the old positions.

## 🧱 Writing an actuator node

```python
from xpi_commons.actuator import ActuatorNode

class MyMotorNode(ActuatorNode):
    def __init__(self):
        super().__init__('my_motor_node')
        # declare and check parameters here: a bad value stops the node at start
        self.create_subscription(Float32, '~/cmd', self.cmd, 10)

    def open_hardware(self):      # outputs in their stopped state; raise on failure
        ...
    def stop_outputs(self):       # idempotent; self.stop_reason says why
        ...
    def enable_outputs(self):     # optional: enable pins, pulses
        ...
    def disable_outputs(self):    # optional
        ...
    def close_hardware(self):     # must cope with a half-opened state
        ...

    def cmd(self, msg):
        if not self.accept_command():
            return
        ...
```

Timers that drive outputs check `self.active`. `xpi_commons.actuator.started(node)` configures
and activates a node in a test or a script, as `run_node` does.
