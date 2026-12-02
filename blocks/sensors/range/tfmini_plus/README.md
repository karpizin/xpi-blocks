# Range: TFmini Plus / TF-Luna LiDAR (UART)

The TFmini Plus is a mini LiDAR module; the cheaper **TF-Luna** (8 m, not waterproof) and the
TFmini / TFmini-S use the same protocol and this node (`model:=tf_luna`). The TFmini Plus is based on Time-of-Flight (ToF) technology. It is designed for outdoor use with an IP65 rated housing and improved compensation for ambient light.

## 📌 Features
*   **Operating Range:** 0.1m - 12m.
*   **Frame Rate:** Up to 1000Hz (default 100Hz).
*   **Enclosure:** IP65 (Water and dust resistant).
*   **Interface:** UART (Serial) / I2C.
*   **Accuracy:** ±5cm @ 6m, ±1% @ 12m.

## 🔌 Wiring Diagram (UART)

| TFmini Plus Pin | Raspberry Pi Pin | Color | Note |
| :--- | :--- | :--- | :--- |
| +5V | 5V (Pin 2/4) | Red | Requires 5V power |
| GND | GND (Pin 6) | Black | |
| TX | RXD (GPIO 15 / Pin 10) | Green | TFmini TX -> RPi RX |
| RX | TXD (GPIO 14 / Pin 8) | White | TFmini RX -> RPi TX |

> **Note:** Remember to disable the Serial Console in `raspi-config` before using UART for sensors.

## 🚀 Quick Start

1.  **Launch the Node:**
    ```bash
    ros2 launch xpi_sensors tfmini_plus.launch.py port:="/dev/ttyS0"
    ```
2.  **Monitor Range:**
    ```bash
    ros2 topic echo /tfmini_plus/range
    ```

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `port` | string | `/dev/ttyS0` | Serial port. |
| `baudrate` | int | `115200` | The sensors' default. |
| `model` | string | `tfmini_plus` | `tf_luna`, `tfmini` (also TFmini-S), `tfmini_plus`, `tf02_pro`, `tf03`: range limits, beam angle, allowed frame rates. |
| `frame_rate` | float | `100.0` | Hz the sensor measures at, set at every start (not saved in the sensor); rounded to what the model can do (TF-Luna 250/n, up to 250 Hz; TFmini family 1000/n, up to 1000 Hz). 0 = leave it as it is. |
| `publish_rate` | float | `20.0` | Hz; each message is the median of the frames received since the previous one, so a higher frame rate means less noise. |
| `min_strength` | int | `100` | Signal strength below which a reading is "no target" (Benewake: below 100 the distance is unreliable). Raise it outdoors in sunlight or against noisy targets. Ignored on the TF03 (no strength output). |
| `frame_id` | string | `tfmini_plus_link` | |
| `mock_hardware` | bool | `false` | Simulated sensor through the same protocol code. |

## 🎯 Readings
*   No target — strength below `min_strength`, or the sensor's own "invalid" codes (0, or the
    TFmini-S's negative values) — is published as `+inf` (REP 117), not as a distance; a cliff or
    obstacle alert with `alert_above` / `alert_below` treats it as beyond every limit.
*   A saturated receiver (strength 65535, e.g. a reflector right in front) is dropped.
*   Frames are checksum-checked; the node reads everything the sensor sent since the last
    message, so there is no growing delay at high frame rates.

## 📊 Published Topics
*   `~/range` ([sensor_msgs/Range](http://docs.ros.org/en/api/sensor_msgs/html/msg/Range.html)): Distance in meters.
*   `~/strength` ([std_msgs/Int32](http://docs.ros.org/en/api/std_msgs/html/msg/Int32.html)): Signal strength (useful for reliability checks).
*   `~/temp` (std_msgs/Float32): sensor temperature in °C (TF-Luna, TFmini family).

TF-Luna: `ros2 launch xpi_sensors tfmini_plus.launch.py model:=tf_luna` (pin 5 open or high = UART mode).
