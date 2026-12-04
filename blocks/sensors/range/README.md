# HC-SR04 Ultrasonic Range Sensor

This block provides a driver for the popular, low-cost HC-SR04 ultrasonic distance sensor.

The node is C++ (`sonar_node` in [`xpi_realtime`](../../../src/xpi_realtime/README.md)). The distance
is the length of the echo pulse (58 µs per cm); both of its edges are timestamped by the kernel
(libgpiod), so the reading does not depend on how fast the program reacts. The former Python node
timed the echo in gpiozero callbacks: 0.1 ms of latency is 1.7 cm, and much more under load.

## 📦 Bill of Materials
*   Raspberry Pi
*   HC-SR04 Module
*   **Voltage Divider** (2 resistors: 1kΩ & 2kΩ) OR Level Shifter
    *   *Warning:* The Echo pin outputs 5V, but Raspberry Pi GPIO handles max 3.3V. **You will fry your Pi without a divider!**

## 🔌 Wiring

| HC-SR04 | Raspberry Pi | Component |
| :--- | :--- | :--- |
| Trig | GPIO 23 (Pin 16) | Direct connection |
| Echo | GPIO 24 (Pin 18) | **Via Voltage Divider!** |
| VCC | 5V (Pin 2) | |
| GND | GND (Pin 6) | Common Ground |

### Voltage Divider Logic
1.  HC-SR04 **Echo** -> 1kΩ Resistor -> RPi **GPIO 24**.
2.  RPi **GPIO 24** -> 2kΩ Resistor -> **GND**.

## 🚀 Quick Start
```bash
ros2 launch xpi_sensors sonar.launch.py trigger_pin:=23 echo_pin:=24
```

## 📡 Interface
### Publishers
*   `~/range` (`sensor_msgs/Range`): Distance in meters, median of the last `median_window`
    readings. REP 117: `+inf` = nothing within `max_distance`, `-inf` = closer than 2 cm. A
    ranging without any echo pulse (wiring, power) publishes nothing and counts in the diagnostics.
*   `~/alert` (`std_msgs/Bool`): with `alert_source:=~/range` and `alert_below` / `alert_above`,
    on every reading (e.g. a `cmd_vel_mux` safety input).
*   `/diagnostics`: ranging rate, missing echoes, time since the last echo; ERROR after
    `stale_timeout` without any echo.

### Parameters
*   `trigger_pin` (int, default: 23)
*   `echo_pin` (int, default: 24)
*   `max_distance` (float, default: 2.0): Max reliable range in meters.
*   `update_rate` (float, default: 10.0): rangings per second; at most ~16 (60 ms per ranging).
*   `frame_id` (string, default: `sonar_link`), `fov` (float, default: 0.52 rad).
*   `temperature` (float, default: 20.0): air temperature in °C for the speed of sound.
*   `temperature_topic` (string, default: `''`): `sensor_msgs/Temperature` to follow instead,
    e.g. `/bme280_env_sensor/temperature`.
*   `humidity_topic` (string, default: `''`): `sensor_msgs/RelativeHumidity` (0..1), a smaller correction.
*   `mock_hardware` (bool, default: false): simulated sweeping distance.
*   `median_window` (int, default: 3): median filter against single bad echoes; `1` = off.
*   `out_of_range` (string, default: `inf`): `inf` (REP 117) or `max` (publish `max_distance`, as
    the old gpiozero node did).
*   `alert_source` (string, default: `''`), `alert_above` / `alert_below` (float, default: NaN =
    none), `alert_hysteresis` (float, default: 0.0): the range alert.
*   `diagnostics` (bool, default: true), `diagnostics_period` (float, default: 1.0),
    `stale_timeout` (float, default: 0.0 = 3 s).
*   `rt_priority` (int, default: 50), `gpio_chip` (string, default: `''`).

## 🌡️ Temperature compensation

The sensor measures the echo time; the distance is time × speed of sound / 2, and sound is about
0.17 % faster per °C (331.4 + 0.606·T + 0.0124·RH% m/s). A fixed 343 m/s (20 °C) reads 2.00 m
as 2.05 m at 5 °C and as 1.96 m at 35 °C. Give the node the air
temperature, or a temperature topic from any sensor nearby:

```bash
ros2 launch xpi_sensors sonar.launch.py temperature_topic:=/bme280_env_sensor/temperature
```

## ⚠️ Troubleshooting
*   **No `~/range` at all, diagnostics "no echo"?** The module never answered: check ECHO, the divider and 5 V.
*   **Always `+inf`?** Nothing within `max_distance`, or the sensor faces open space / soft material.
*   **Sensor reads 0/Max constantly?** Check your wiring. Ensure the sensor has 5V power (not 3.3V), but Echo is level-shifted to 3.3V.
*   **High Latency?** Ultrasonic sensors are slow by physics (sound speed). Do not set `update_rate` > 20Hz for long distances.
