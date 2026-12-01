# mmWave Radar: People Positions (Hi-Link LD2450 / LD6004)

Cheap millimetre-wave radars that report **where people are**, not just "motion": up to three
targets with their coordinates, including people standing still, in the dark, and through thin
non-metallic covers (plastic housings, fabric). The node turns this into ROS topics and into a
**stop signal** for the robot: while somebody is closer than `stop_distance`, the
[cmd_vel mux](../../../actuators/cmd_vel_mux/README.md) holds the robot, and lets it go on when
the person steps back.

| `model` | Module | Band | Targets | Range | UART | Price |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `ld2450` | HLK-LD2450 | 24 GHz | 3, x/y + speed | about 6 m, ±60° | 256000 baud | about $5–8 |
| `ld6004` | HLK-LD6004 (also LD6002B) | 60 GHz | 3, x/y/z | about 6 m | 115200 baud | about $14 |

The HLK-LD2461 (24 GHz, 5 targets) is not supported yet: its serial protocol is not public
enough to decode the coordinates reliably.

## 🧠 How it works
*   The radar streams frames (about 10 per second) with up to three targets. The node converts
    them to the ROS convention of the radar's frame: **x ahead, y left, z up**, in metres.
*   `~/stop` is `true` while a target is closer than `stop_distance` and within `stop_angle` of
    straight ahead, and for `release_time` after that (so a person on the edge does not make the
    robot jerk). It is also `true` when no frame arrived for `data_timeout`: a radar that died
    must not look like an empty room.
*   Radar is not a safety-rated sensor: it can miss a person (behind metal, or right after they
    appear) and can see "ghosts" (reflections). Use it as an extra layer, next to the
    emergency-stop button, not instead of it.

## 📦 Bill of Materials
*   Raspberry Pi
*   HLK-LD2450 or HLK-LD6004 module
*   For the LD2450: 5 V supply (it has a 3.3 V UART); the LD6004 needs 3.3 V at up to 600 mA,
    more than the Pi's 3.3 V pin should give: use a separate regulator.

## 🔌 Wiring
| Radar | Raspberry Pi | Note |
|-------|--------------|------|
| 5V (LD2450) / 3V3 (LD6004) | 5V / external 3.3 V | |
| GND | GND | |
| TX | GPIO 15 (RXD, pin 10) | 3.3 V levels on both modules |
| RX | GPIO 14 (TXD, pin 8) | The node sends configuration at start |

Enable the UART (`raspi-config` → Interface Options → Serial Port: no login shell, hardware port
yes). The port is `/dev/ttyAMA0` on a Pi 5 and usually `/dev/serial0` on older models; a USB-UART
adapter is `/dev/ttyUSB0`. In Docker add the device to `devices:`.

**Mounting:** the antenna side faces forward, roughly at chest height or pointing slightly
upwards. If left and right come out swapped (radar upside down), set `flip_lateral:=true`.
Metal right in front of or around the module blinds it.

## 🚀 Usage
```bash
ros2 launch xpi_sensors mmwave_radar.launch.py model:=ld2450 serial_port:=/dev/ttyAMA0
ros2 topic echo /mmwave_radar/targets
```
Without a radar: `mock_hardware:=true` (a person walking up to 0.3 m and back, every 20 s).

**Stop the robot when someone comes close** — give the radar to the mux as a safety input:
```bash
ros2 launch xpi_sensors mmwave_radar.launch.py stop_distance:=0.8
ros2 run xpi_actuators cmd_vel_mux_node --ros-args \
    -p safety_inputs:="['radar:/mmwave_radar/stop:0.5']"
```
While a person is within 0.8 m, the mux publishes zero (`~/active_input` says `safety:radar`);
if the radar node stops publishing for 0.5 s the robot stops too.

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `model` | string | `ld2450` | `ld2450` or `ld6004`. |
| `serial_port` | string | `/dev/ttyAMA0` | |
| `baudrate` | int | `0` | `0` = the module's default (256000 / 115200). |
| `multi_target` | bool | `true` | LD2450: track up to 3 targets (`false`: one). Sent at start. |
| `mounting` | string | `side` | LD6004: `side` (on a wall or robot) or `top` (on a ceiling). Sent at start. |
| `flip_lateral` | bool | `false` | Swap left and right (radar mounted upside down). |
| `max_range` | float | `6.0` | m; farther targets are ignored. |
| `stop_distance` | float | `0.6` | m; `0` = `~/stop` only reports a lost radar. |
| `stop_angle` | float | `60.0` | Degrees either side of straight ahead that count for the stop. |
| `release_time` | float | `1.0` | s with nobody close before `~/stop` goes back to `false`. |
| `data_timeout` | float | `1.0` | s without a frame before the radar counts as lost (`~/stop` true). |
| `frame_id` | string | `radar_link` | |
| `mock_hardware` | bool | `false` | Simulated person. |

## 📊 Topics
*   `~/targets` (`geometry_msgs/PoseArray`): all targets, x ahead / y left / z up (m).
*   `~/nearest` (`geometry_msgs/PointStamped`): the nearest target, when there is one.
*   `~/distance` (`std_msgs/Float32`): distance to the nearest target, `inf` when nobody.
*   `~/target_count` (`std_msgs/Int32`).
*   `~/stop` (`std_msgs/Bool`): someone is too close, or the radar is lost.

## ⚠️ Notes
*   Distances are straight-line from the module (3D for the LD6004, so a ceiling-mounted one
    includes the height).
*   The LD2450 and LD6004 drivers follow the published frame formats (LD2450 datasheet,
    the MIT-licensed HLK-LD6004 Arduino library); not tried on real modules yet.
