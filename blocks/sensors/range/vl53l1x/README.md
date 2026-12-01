# Range: VL53L1X Time-of-Flight (ToF) Sensor (I2C)

The VL53L1X is a state-of-the-art, Time-of-Flight (ToF), laser-ranging sensor, enhancing the ST FlightSense™ product family. It is the fastest miniature ToF sensor on the market with accurate ranging up to 4 m and fast ranging frequency up to 50 Hz.

## 📌 Features
*   **Long distance:** Up to 400 cm (4 meters).
*   **Field of View (FoV):** 27°.
*   **Immunity to target color:** Unlike IR proximity sensors, laser ToF measures distance based on the speed of light, not intensity.
*   **Interface:** I2C (Address 0x29).

## 🔌 Wiring Diagram

| VL53L1X Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VIN | 3.3V (Pin 1) | Red | |
| GND | GND (Pin 9) | Black | |
| SCL | SCL (GPIO 3 / Pin 5) | Yellow | |
| SDA | SDA (GPIO 2 / Pin 3) | Blue | |
| XSHUT | Optional GPIO | - | Pull LOW to shutdown/reset |

## 🚀 Quick Start

1.  **Enable I2C:** Use `raspi-config` to enable the I2C interface.
2.  **Install Dependencies:**
    ```bash
    pip install vl53l1x
    ```
3.  **Run the Node:**
    ```bash
    ros2 launch xpi_sensors vl53l1x.launch.py
    ```
4.  **Monitor Range:**
    ```bash
    ros2 topic echo /vl53l1x/range
    ```

## 📊 Published Topics
*   `~/range` ([sensor_msgs/Range](http://docs.ros.org/en/api/sensor_msgs/html/msg/Range.html)): Distance in metres.
    `max_range` follows the distance mode and `field_of_view` the ROI. When the sensor sees no
    target (signal too weak, out of range) the range is `+inf` (REP 117); readings it flags as
    unreliable for other reasons (wrap-around, hardware fail) are not published.

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | |
| `i2c_address` | int | `0x29` | |
| `publish_rate` | float | `10.0` | Hz; also sets the sensor's inter-measurement period. |
| `distance_mode` | string | `long` | `short` (≤ 1.3 m, best in sunlight), `medium` (≤ 3 m), `long` (≤ 4 m indoors). |
| `timing_budget_ms` | int | `50` | Time per measurement: 20 (short only), 33, 50, 100, 200, … 1000. Longer = less noise and more range in long mode, but slower and more current. The rate is capped at about 1000 / (budget + 4) Hz. |
| `roi_width`, `roi_height` | int | `16` | Region of interest on the 16×16 SPAD array, 4..16. 16×16 sees a 27° cone, 8×8 about 20°, 4×4 about 15°. |
| `roi_center_x`, `roi_center_y` | float | `8.0` | Where the ROI sits on the array (0..16; x to the right, y up, as seen from the sensor). |
| `frame_id` | string | `vl53l1x_link` | |
| `mock_hardware` | bool | `false` | Simulated target swinging 0.5–1.5 m. |

## 🎯 Choosing settings

*   **Obstacle avoidance on a moving robot:** `distance_mode:=short timing_budget_ms:=20 publish_rate:=40` —
    fast, and short mode is the least sensitive to sunlight.
*   **Room-scale distance, slow and precise:** `distance_mode:=long timing_budget_ms:=200 publish_rate:=4`.
*   **Narrow beam** (look through a gap, ignore a chassis edge or the floor):
    `roi_width:=4 roi_height:=4`, moved with `roi_center_x` / `roi_center_y`. A small ROI collects less
    light, so the maximum range drops; pair it with a longer timing budget.
*   **Cliff sensor pointing down:** a missing floor reads `+inf`, which counts as above any
    `alert_above` limit (see docs/SENSOR_DIAGNOSTICS.md).

The old `mode` parameter (1 = short, 2 = "long") is replaced by `distance_mode`: in the library 2
was actually medium, and long is 3.
