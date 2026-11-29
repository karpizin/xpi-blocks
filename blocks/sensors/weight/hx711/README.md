# Weight: HX711 24-bit ADC for Load Cells

The HX711 is a precision 24-bit analog-to-digital converter (ADC) designed for weigh scales and industrial control applications to interface directly with a bridge sensor.

## 📌 Features
*   **High Precision:** 24-bit resolution.
*   **Dual Channels:** Supports two differential inputs (Channel A and B).
*   **Programmable Gain:** 32, 64, or 128.
*   **Interface:** 2-wire (Clock and Data) serial interface.

The node is C++ (package `xpi_realtime`, GPIO through libgpiod). The clock is bit-banged,
and the HX711 powers down when PD_SCK stays high for more than 60 us, which corrupts the
reading in progress. The node clocks from a real-time thread (with `SYS_NICE` in Docker),
times every clock pulse, and rejects a reading (and the one after it, whose gain setting may
have been lost) instead of publishing a wrong value. The former Python node could not
guarantee the timing.

## 🔌 Wiring Diagram

| HX711 Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VCC | 3.3V or 5V | Red | |
| GND | GND | Black | |
| DT (Data) | GPIO 5 (Pin 29) | Blue | Serial Data Output |
| SCK (Clock)| GPIO 6 (Pin 31) | Yellow | Serial Clock Input |

### Load Cell to HX711 (Typical 4-wire)
| Load Cell Wire | HX711 Pin | Note |
| :--- | :--- | :--- |
| Red | E+ | Excitation + |
| Black | E- | Excitation - |
| White | A- | Signal - |
| Green | A+ | Signal + |

---

## 🚀 Quick Start

1.  **Run the Node:**
    ```bash
    ros2 launch xpi_sensors hx711.launch.py
    ```
2.  **Tare (Zero out):**
    ```bash
    ros2 service call /hx711/hx711/tare std_srvs/srv/Trigger {}
    ```
3.  **Monitor Weight:**
    ```bash
    ros2 topic echo /hx711/hx711/weight
    ```

## ⚖️ Calibration
To get weight in grams/kg, you must find your **Reference Unit**:
1. Run the node and observe raw values.
2. Place a known weight (e.g., 500g) on the scale.
3. Calculate: `reference_unit = (Measured Raw Value - Tare Value) / Known Weight`.
4. Pass this value as a parameter to the node.

## 📊 Published Topics
*   `~/weight` ([std_msgs/Float32](http://docs.ros.org/en/api/std_msgs/html/msg/Float32.html)): Calculated weight based on reference unit.
*   `~/raw` ([std_msgs/Int32](http://docs.ros.org/en/api/std_msgs/html/msg/Int32.html)): Raw 24-bit ADC value.

`~/weight` is published once the zero offset is known (`tare_on_start`, or a `~/tare` call).

## ⚙️ Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `data_pin` / `clock_pin` | `5` / `6` | GPIO (BCM) of DOUT and PD_SCK. |
| `gain` | `128` | `128` or `64` (channel A), `32` (channel B). |
| `reference_unit` | `1.0` | Raw counts per unit of weight (see Calibration). |
| `publish_rate` | `5.0` | Hz. The HX711 converts at 10 samples/s (RATE pin low) or 80 (high). |
| `average` | `1` | Readings averaged per published value. |
| `tare_samples` | `15` | Values averaged for the zero offset. |
| `tare_on_start` | `true` | Tare when the node starts (the scale must be empty). |
| `rt_priority` | `50` | SCHED_FIFO priority of the reading thread, `0` = normal scheduler. |
| `gpio_chip` | `""` | gpiochip; empty = the Raspberry Pi header chip. |
| `mock_hardware` | `false` | Simulated readings. |

The `~/tare` service answers once the new offset is measured (about `tare_samples` readings).
