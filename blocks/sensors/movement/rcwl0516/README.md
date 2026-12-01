# RCWL-0516 Doppler Radar Motion Sensor

The RCWL-0516 is a microwave radar sensor that uses Doppler effect to detect moving objects. It can detect movement through walls, glass, and other non-metallic materials.

## 🔌 Wiring
| RCWL-0516 Pin | RPi GPIO (Physical) | Description |
| :--- | :--- | :--- |
| **VIN** | 5V (Pin 2/4) | Power supply (4-28V) |
| **GND** | GND (Pin 6) | Ground |
| **OUT** | GPIO 17 (Pin 11) | Digital Output (High on motion) |
| **3V3** | - | Output only (Not used) |
| **CDS** | - | LDR input (Optional) |

## 🚀 Quick Start
```bash
ros2 run xpi_sensors rcwl0516_node --ros-args -p gpio_pin:=17
```

## 📡 Interface
### Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `~/motion` | `std_msgs/Bool` | Output | `True` when motion is detected; published on change. |
| `~/presence` | `std_msgs/Bool` | Output | Motion within the last `hold_time` s; latched, on change. |

### Parameters
*   `gpio_pin` (int, default: `17`): GPIO pin connected to OUT.
*   `pull_up` (bool, default: `False`): internal pull-up on the input. The RCWL-0516 drives OUT high on motion, so leave it off.

## 🧍 Presence

`~/motion` is the raw output: high only while something moves (plus the module's own delay).
`~/presence` (`std_msgs/Bool`, latched, published on change) stays `true` until there has been
no motion for `hold_time` seconds — a person sitting still keeps the room "occupied", which is
what lights, alarms and "is anyone here" logic want.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `hold_time` | float | `30.0` | Seconds without motion before presence ends. |
| `trigger_count` | int | `1` | Motion onsets needed within `trigger_window` to start presence; 2–3 filters single false triggers. |
| `trigger_window` | float | `10.0` | Seconds. |
| `mock_hardware` | bool | `false` | Simulated: someone passes for 6 s every 40 s, plus a short twitch. |

```bash
ros2 topic echo /rcwl0516_node/presence
```

Switch a relay with it, e.g. a light for as long as someone is in the room:
```bash
ros2 run xpi_sensors rcwl0516_node --ros-args -p hold_time:=120.0 -r ~/presence:=/relay_node/cmd
```

The radar sees through thin walls and reacts to fans, curtains and rain on a window;
`trigger_count:=2` (or 3) ignores single false triggers. Each detection holds OUT high for
about 2 s.
