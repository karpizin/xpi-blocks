# cmd_vel Mux and Emergency Stop

`cmd_vel_mux_node` decides **which source drives the robot**, and holds an **emergency stop**
that overrides all of them. Without it every teleop and autonomy node publishes to the same
`/cmd_vel`, the commands interleave, and the last one wins: a stop from the gamepad is
overwritten by the next message from the web page or the LLM agent.

```
RC receiver   ─► cmd_vel/rc      (100) ┐
gamepad       ─► cmd_vel/gamepad  (90) │
web joystick  ─► cmd_vel/web      (80) │               estop (Bool) ──┐
BLE           ─► cmd_vel/ble      (70) ├─► cmd_vel_mux_node ◄─────────┤ stop button (GPIO)
gestures      ─► cmd_vel/gesture  (60) │        │                     │
LLM agent     ─► cmd_vel/agent    (50) │        ▼                     └ ~/release_estop (service)
swarm         ─► cmd_vel/swarm    (40) ┘   cmd_vel_safe ─► diff_drive_node ─► motors
```

## 🧠 How it works
* The output follows the **highest-priority input that is active** (sent a command within its
  timeout). An operator holding the RC sticks still (zeros) still has control: presence wins.
* No input active → the output is **zero**, streamed at `publish_rate`.
* **Emergency stop latch.** `true` on `estop`, or the stop button, engages it: the output goes to
  zero at once and stays there whatever the inputs send. `false` does **not** release it; only
  the service does:
  ```bash
  ros2 service call /cmd_vel_mux_node/release_estop std_srvs/srv/Trigger
  ```
  The release is refused while the button is still pressed (or its wire is open).
* **Re-arming.** After a release each input is ignored until it sends a stop (a zero command)
  once, so a joystick held forward or an agent in the middle of a move cannot drive off the
  moment the stop is released.
* **Safety inputs** (`safety_inputs`, Bool topics such as a radar's "person too close"): while
  one says `true`, or has been silent for longer than its timeout, the output is zero. Unlike
  the emergency stop they release by themselves, without re-arming: the robot carries on when
  every safety input says `false` again. Example with the
  [mmWave radar](../../sensors/movement/mmwave_radar/README.md):
  ```bash
  ros2 run xpi_actuators cmd_vel_mux_node --ros-args \
      -p safety_inputs:="['radar:/mmwave_radar/stop:0.5']"
  ```
  Any sensor node can feed one too: its `~/alert` turns a threshold on a value (a cliff
  sensor's range, a bumper distance) into such a Bool — see
  [sensor alerts](../../../docs/SENSOR_DIAGNOSTICS.md).
* `~/estop_active` (Bool, latched) and `~/active_input` (String: `web`, `rc`, `none`, `estop`,
  `safety:<name>`) report the state.

## 🔌 Stop button
A **normally closed** mushroom button between a GPIO and GND (`estop_gpio`, internal pull-up):
pressing it opens the circuit → stop. A cut wire or an unplugged button also reads as open, so
it stops the robot too, and the node starts latched if the circuit is open at startup. For a
normally open button set `estop_normally_closed:=false` (then a broken wire is *not* detected).

The button acts through software (this node and the motor drivers). For a robot that can hurt
someone, also cut the motor power with a hardware switch or relay.

## 🛑 Drivers off during a stop: estop_lifecycle_manager
The mux stops its output, but if the mux process dies with the stop pressed, nothing publishes
zero any more, and a driver fed from another topic never stopped. `estop_lifecycle_manager_node`
works next to the mux and **deactivates the lifecycle drivers** (motors, ESCs, servos, see
[actuator lifecycle](../../../docs/ACTUATOR_LIFECYCLE.md)) through their `change_state` service:

* the e-stop engaged (`/cmd_vel_mux_node/estop_active`) → `deactivate` at once (outputs stopped
  and disabled, commands ignored);
* the mux silent (no `cmd_vel_safe` for `heartbeat_timeout` s) or not started yet → the same;
* released and the mux running → `activate` again (`reactivate_on_release:=false`: stay
  inactive until `ros2 lifecycle set /<driver> activate`).

It checks every driver's state every `check_period` s, so a driver restarted by respawn (back
active with `autostart`) is deactivated again while the stop holds, and an unconfigured one is
configured before it is activated. `~/drivers_active` (Bool, latched) says whether all of them
are active. The rover launch file starts it for the motor driver (`estop_manager:=false`: without).

```bash
ros2 launch xpi_actuators estop_lifecycle_manager.launch.py \
    managed_nodes:="['/tb6612_driver_node', '/pca9685_node']"
```

| Parameter | Default | Description |
|---|---|---|
| `managed_nodes` | (required) | Lifecycle driver node names. |
| `estop_topic` | `/cmd_vel_mux_node/estop_active` | Latched Bool from the mux. |
| `heartbeat_topic` | `/cmd_vel_safe` | The mux output (Twist), published at its rate. |
| `heartbeat_timeout` | `1.0` | s without it: the mux is gone; `0` = not watched. |
| `reactivate_on_release` | `true` | Activate the drivers when the stop is released. |
| `check_period` | `0.2` | s between state checks. |
| `service_timeout` | `2.0` | s to wait for a driver's answer before asking again. |

## 🚀 Quick start
```bash
ros2 launch xpi_projects rover_tb6612.launch.py web:=true estop_gpio:=21
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"    # stop
```
The sources publish to their mux input by default (`rc_interpreter` → `cmd_vel/rc`,
`joy_mapper` → `cmd_vel/gamepad`, `web_joystick` → `cmd_vel/web`, `ble_bridge` → `cmd_vel/ble`,
`gesture_control` → `cmd_vel/gesture`, `mcp_agent` → `cmd_vel/agent`, `swarm_controller` →
`cmd_vel/swarm`), and `diff_drive_node` listens only to `cmd_vel_safe`: just start them next to
the mux. A source of your own that publishes plain `cmd_vel` is remapped to an input:
```bash
ros2 run my_pkg my_teleop --ros-args -r cmd_vel:=cmd_vel/gamepad
```
Without the mux nothing reaches the wheels, on purpose. For a bench test without it:
`ros2 launch xpi_actuators diff_drive.launch.py cmd_vel_topic:=cmd_vel/web`.

## ⚙️ Parameters
| Parameter | Default | Description |
|---|---|---|
| `inputs` | 7 inputs above | `'name:topic:priority:timeout'` strings; distinct priorities, higher wins. |
| `safety_inputs` | `['']` (none) | `'name:topic:timeout'` Bool topics; `true` or silence holds the output at zero. |
| `output_topic` | `cmd_vel_safe` | Twist output to the drive node. |
| `publish_rate` | `20.0` | Hz of the output stream. |
| `estop_topic` | `estop` | Bool; `true` engages the stop. |
| `estop_gpio` | `-1` | BCM pin of the stop button, `-1` = none. |
| `estop_normally_closed` | `true` | NC button: open circuit = stop. |
| `estop_on_start` | `false` | Start with the stop engaged; release it before driving. |
| `mock_hardware` | `false` | Simulated GPIO for the button. |
