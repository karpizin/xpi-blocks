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
    ros2 service call /hx711/tare std_srvs/srv/Trigger {}
    ```
3.  **Monitor Weight:**
    ```bash
    ros2 topic echo /hx711/weight
    ```

## ⚖️ Calibration (once, saved)
The node measures the zero offset (tare) and the scale factor (`reference_unit`, raw counts per
unit of weight) itself and saves both to `calibration_file`; at the next start they are loaded,
so the scale weighs correctly right away.

1.  Empty scale, then tare:
    ```bash
    ros2 service call /hx711/tare std_srvs/srv/Trigger {}
    ```
2.  Put a known weight on it and tell the node how much it is, in the unit you want `~/weight` in
    (here 500 → grams), then calibrate:
    ```bash
    ros2 param set /hx711 calibration_weight 500.0
    ros2 service call /hx711/calibrate std_srvs/srv/Trigger {}
    ```
    The answer shows the new `reference_unit`. (Or start with `calibration_weight:=500.0`.)
3.  Done: `~/weight` reads 500. Both values are in `~/.config/xpi/hx711_calibration.yaml`.

The heavier the calibration weight (up to the load cell's rating), the more precise the scale.
`~/calibrate` refuses without a tare or when the reading did not change (nothing on the scale).

**Tare at start or not:** with `tare_on_start:=true` (default) the zero is measured again at
every start — the scale must be empty then. For a scale that carries a load when the robot starts
(a bin, a hopper), use `tare_on_start:=false`: the saved zero is used.

## 📊 Published Topics
*   `~/weight` ([std_msgs/Float32](http://docs.ros.org/en/api/std_msgs/html/msg/Float32.html)): Calculated weight based on reference unit.
*   `~/raw` ([std_msgs/Int32](http://docs.ros.org/en/api/std_msgs/html/msg/Int32.html)): Raw 24-bit ADC value.

`~/weight` is published once the zero offset is known (`tare_on_start`, or a `~/tare` call).

## ⚙️ Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `data_pin` / `clock_pin` | `5` / `6` | GPIO (BCM) of DOUT and PD_SCK. |
| `gain` | `128` | `128` or `64` (channel A), `32` (channel B). |
| `reference_unit` | `1.0` | Raw counts per unit of weight; a saved calibration replaces it (see Calibration). |
| `calibration_file` | `~/.config/xpi/hx711_calibration.yaml` | Zero offset and `reference_unit`, saved after `~/tare` and `~/calibrate`, loaded at start. Empty = never saved or loaded. |
| `calibration_weight` | `0.0` | Known weight for `~/calibrate`, in the unit `~/weight` should have. Can be set at run time. |
| `publish_rate` | `5.0` | Hz. The HX711 converts at 10 samples/s (RATE pin low) or 80 (high). |
| `average` | `1` | Readings averaged per published value. |
| `tare_samples` | `15` | Values averaged for the zero offset. |
| `tare_on_start` | `true` | Tare when the node starts (the scale must be empty); `false` keeps the saved zero. |
| `rt_priority` | `50` | SCHED_FIFO priority of the reading thread, `0` = normal scheduler. |
| `gpio_chip` | `""` | gpiochip; empty = the Raspberry Pi header chip. |
| `mock_hardware` | `false` | Simulated readings. |

## 🛠 Services
*   `~/tare` (`std_srvs/Trigger`): zero offset from the next `tare_samples` readings; saved.
*   `~/calibrate` (`std_srvs/Trigger`): `reference_unit` from the next `tare_samples` readings with
    `calibration_weight` on the scale; saved.

Both answer once the readings are taken (about `tare_samples` readings).

In Docker, mount the calibration folder (e.g. `-v ~/.config/xpi:/root/.config/xpi`) so it
survives a new container.
