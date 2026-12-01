# Movement: PIR Motion Sensor (GPIO)

Passive Infrared (PIR) sensors are electronic sensors that measure infrared light radiating from objects in their field of view. They are most often used in PIR-based motion detectors.

## 📌 Features
*   **Detection Angle:** ~100-110°.
*   **Range:** Up to 7 meters (adjustable).
*   **Interface:** Digital GPIO (HIGH on motion).
*   **Compatibility:** Works with HC-SR501, AM312, and similar modules.

## 🔌 Wiring Diagram

| PIR Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VCC | 5V (Pin 2) | Red | HC-SR501 usually requires 5V |
| GND | GND (Pin 6) | Black | |
| OUT | GPIO 26 (Pin 37) | Yellow | Logic HIGH (3.3V) when motion is detected |

> **Hardware Adjustment:** For HC-SR501, use the onboard potentiometers to adjust **Sensitivity** (distance) and **Time Delay** (how long it stays HIGH).

## 🚀 Quick Start

1.  **Run the Node:**
    ```bash
    ros2 launch xpi_sensors pir.launch.py
    ```
2.  **Monitor Motion:**
    ```bash
    ros2 topic echo /pir/motion
    ```

## 📊 Published Topics
*   `~/motion` ([std_msgs/Bool](http://docs.ros.org/en/api/std_msgs/html/msg/Bool.html)): `true` if motion is detected, `false` otherwise, at `publish_rate`.
*   `~/presence` (std_msgs/Bool, latched): see below.

## ⚙️ Parameters
*   `gpio_pin` (int, default: `26`), `publish_rate` (float, default: `10.0` Hz).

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
ros2 topic echo /pir/presence
```

Switch a relay with it, e.g. a light for as long as someone is in the room:
```bash
ros2 run xpi_sensors pir_node --ros-args -p hold_time:=120.0 -r ~/presence:=/relay_node/cmd
```

With an HC-SR501, set its own delay potentiometer short (a few seconds) and let `hold_time`
do the holding: it is easier to change, and the node still sees each new movement.

