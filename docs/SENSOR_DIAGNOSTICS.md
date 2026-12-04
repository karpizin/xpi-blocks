# Sensor Health and Threshold Alerts

Every sensor node in `xpi_sensors` is derived from `xpi_commons.sensor_node.SensorNode`, which
adds two things without any code in the node itself:

* **Diagnostics** on `/diagnostics`: is the sensor working, how often it delivers data, how many
  read errors it had.
* **A threshold alert** on `~/alert`: `true` while one of the node's values is above or below a
  limit, for relays, fans, notifications or the cmd_vel mux.

## 🩺 Diagnostics

Each node publishes a `diagnostic_msgs/DiagnosticArray` on `/diagnostics` once per second, with
one status named after the node (`stcc4_node`, `scd4x`, …):

| Level | When |
| :--- | :--- |
| **OK** | Data keeps coming. `starting` until the first value; `(mock hardware)` is added in mock mode. |
| **WARN** | Data comes, but the node logged warnings or errors in the last 10 s (failed reads, CRC errors, an obstructed sensor), or before its first value. The message quotes the last one. |
| **ERROR** | No data for longer than the stale time, no data 15 s after start, or a broken alert setup. |

The stale time is 3× the node's usual interval (at least 3 s), learned from what it publishes;
set `stale_timeout` to fix it. Nodes that publish only on change (RCWL-0516 radar, YAMNet sound
detections) are never stale.

Values in each status: the rate of every topic of the node, the time since the last data, the
number of warnings and errors since start, the last one, and the alert state.

**Watch it:**
```bash
ros2 run rqt_robot_monitor rqt_robot_monitor      # tree of all nodes, colored by level
ros2 topic echo /diagnostics
```

**The MCP server** reads `/diagnostics` too: `get_robot_state` (and the `robot://state`
resource) has `sensor_health`, e.g.
`{"ok": 5, "problems": {"pms5003_node": "ERROR: no data for 9.0 s"}}`. A node that stopped
reporting altogether shows up as `NO REPORT for N s`. So the model can answer "the CO2 sensor is
not responding" instead of quoting an old value.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `diagnostics` | bool | `true` | Publish on `/diagnostics`. |
| `diagnostics_period` | float | `1.0` | s between reports. |
| `stale_timeout` | float | `0.0` | s without data before ERROR; `0` = 3× the usual interval (at least 3 s). |

## 🚨 Threshold Alerts

Name one of the node's topics in `alert_source` and give a limit:

```bash
ros2 run xpi_sensors scd4x_node --ros-args -r __node:=scd4x \
    -p alert_source:=co2 -p alert_above:=1000.0 -p alert_hysteresis:=100.0
ros2 topic echo /scd4x/alert
```
(In a launch file or a parameters YAML the same four parameters work for any sensor node.)

*   `~/alert` (`std_msgs/Bool`) is published with **every** value of that topic: `true` while
    the alert is on.
*   **Hysteresis** keeps it from flickering: with `alert_above: 1000` and `alert_hysteresis: 100`
    it switches on above 1000 ppm and off again below 900 ppm.
*   `alert_below` works the other way round (too cold, too dark, battery low). With both, the
    alert is on outside the range `[alert_below, alert_above]`.
*   `alert_source` is a topic name of the node: `co2` matches `~/co2`; give the full name
    (`~/temperature`) if a short one is ambiguous. The topic must carry a single number:
    `std_msgs` Float32/Int32/Bool…, `Temperature`, `RelativeHumidity` (0–1), `FluidPressure`
    (Pa), `Illuminance`, `Range`. For other messages name the field after a dot:
    `battery_state.percentage`, `battery_state.voltage`. A topic that does not exist turns the node's diagnostics to
    ERROR with the list of its topics; one that has no single value stops the node at start.
*   Turning on and off is logged at info level.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `alert_source` | string | `''` | Topic of the node to watch (`co2`, `~/range`, `battery_state.percentage`); `''` = no alert. |
| `alert_above` | float | `NaN` | Alert while the value is above this. |
| `alert_below` | float | `NaN` | Alert while the value is below this. |
| `alert_hysteresis` | float | `0.0` | How far back the value must come before the alert goes off. |

### Examples

**A fan on a relay when CO2 is high** — `relay_node` listens on `/relay_node/cmd`
(`std_msgs/Bool`), so a remap is enough:
```bash
ros2 run xpi_sensors scd4x_node --ros-args -r __node:=scd4x \
    -p alert_source:=co2 -p alert_above:=1200.0 -p alert_hysteresis:=200.0 \
    -r /scd4x/alert:=/relay_node/cmd
```

**Stop the robot near a cliff or a wall** — a downward VL53L1X whose range grows past 15 cm
means the floor is gone; the alert is a [cmd_vel mux](../blocks/actuators/cmd_vel_mux/README.md)
safety input, so the robot stops while it is on and is silent-safe (no data = stop):
```bash
ros2 run xpi_sensors vl53l1x_node --ros-args -r __node:=cliff \
    -p alert_source:=range -p alert_above:=0.15
ros2 run xpi_actuators cmd_vel_mux_node --ros-args \
    -p safety_inputs:="['cliff:/cliff/alert:0.5']"
```

**Battery low** — on the MAX17048 fuel gauge (`sensor_msgs/BatteryState`, percentage 0–1):
```bash
ros2 run xpi_sensors max17048_node --ros-args \
    -p alert_source:=battery_state.percentage -p alert_below:=0.2 -p alert_hysteresis:=0.05
```

## For node authors

Derive from `SensorNode` instead of `rclpy.node.Node` and call `super().__init__(name)`; publish
and log as usual. Warnings and errors logged through `self.get_logger()` count as problems, so
log a failed read as a warning (throttled), not silently. Set `DIAGNOSTICS_EVENT_DRIVEN = True`
on the class if the node publishes only on change.

Device state that the topics alone do not show (a GPS fix, a sensor's self-test) goes into the
same status: override `extra_diagnostics()` and return `(level, message, [(key, value), ...])`
— the status takes the higher level, and its message and values come first.
