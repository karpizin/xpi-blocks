# Color Sensor: TCS3200 (GY-31)

The TCS3200 is a color-to-frequency converter that combines configurable silicon photodiodes and a current-to-frequency converter on a single monolithic CMOS integrated circuit.

The node is C++ (`tcs3200_node` in [`xpi_realtime`](../../../../src/xpi_realtime/README.md)). Each
filter's frequency is (N − 1) periods over the time between the first and the last rising edge,
both timestamped by the kernel (libgpiod). The former Python node counted pulses over the sample
window, which is off by up to one pulse: at 50 Hz over 100 ms that is ±10 Hz (20 %), so dim
colours were coarse. Only rising edges are requested, half the interrupts.

## 📌 Features
*   **RGB + Clear:** Four types of photodiode filters.
*   **Programmable Frequency Scaling:** 100%, 20%, or 2%.
*   **Output:** Square wave with frequency proportional to light intensity.
*   **Interface:** Digital GPIO (S0-S3, OUT).

## 🔌 Wiring Diagram

| TCS3200 Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VCC | 3.3V or 5V | Red | |
| GND | GND | Black | |
| S0 | GPIO 23 (Pin 16) | White | Frequency Scaling |
| S1 | GPIO 24 (Pin 18) | Grey | Frequency Scaling |
| S2 | GPIO 25 (Pin 22) | Yellow | Photodiode Select |
| S3 | GPIO 8  (Pin 24) | Blue | Photodiode Select |
| OUT | GPIO 7  (Pin 26) | Green | Signal Out |
| LED | GPIO 12 (Pin 32) | Orange | Onboard LEDs Control |

### Logic Table (Photodiode Select)
| S2 | S3 | Photodiode Type |
| :--- | :--- | :--- |
| L | L | Red |
| L | H | Blue |
| H | L | Clear (no filter) |
| H | H | Green |

## 🚀 Quick Start

1.  **Run the Node:**
    ```bash
    ros2 launch xpi_sensors tcs3200.launch.py
    ```
2.  **Monitor Color Data:**
    ```bash
    ros2 topic echo /tcs3200/color
    ```

## 📊 Published Topics
*   `~/color` ([std_msgs/ColorRGBA](http://docs.ros.org/en/api/std_msgs/html/msg/ColorRGBA.html)): Normalized RGB values (0.0 - 1.0).
*   `~/raw_frequencies` ([std_msgs/Int32MultiArray](http://docs.ros.org/en/api/std_msgs/html/msg/Int32MultiArray.html)): Output frequency in Hz for R, G, B and Clear.
*   `/diagnostics`: rounds per second, clear-channel frequency; ERROR when the clear channel stays dark (OUT wiring, power).

`~/color` is all zeros (`a` = 0) while the clear channel is dark: no colour is invented.

## ⚙️ Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `frequency_scaling` | `2` | Output divider in % (S0/S1): `2` (up to ~12 kHz), `20` (~120 kHz) or `100` (~600 kHz). Every rising edge is an interrupt: 2 % is precise enough with timestamps; use 20 % for dim light, avoid 100 % on a Raspberry Pi. |
| `sample_duration` | `0.1` | s per filter. Shorter is fine with timestamps: it needs only two edges. |
| `settle_time` | `0.005` | s waited after switching the filter. |
| `publish_rate` | `2.0` | Hz; one measurement takes 4 x (settle + sample). |
| `s0_pin` ... `led_pin` | see wiring | GPIO (BCM). |
| `mock_hardware` | `false` | Simulated frequencies. |
| `diagnostics` | `true` | Publish `/diagnostics` (`diagnostics_period` 1.0 s, `stale_timeout` 0 = 3 s or 3 rounds). |
| `rt_priority` | `0` | SCHED_FIFO priority of the measuring thread (the edges are timestamped by the kernel anyway). |
| `gpio_chip` | `''` | gpiochip name or path; empty = the Raspberry Pi header chip. |
| `s0_pin` | `23` | GPIO (BCM) of S0 (frequency scaling). |
| `s1_pin` | `24` | GPIO (BCM) of S1 (frequency scaling). |
| `s2_pin` | `25` | GPIO (BCM) of S2 (filter). |
| `s3_pin` | `8` | GPIO (BCM) of S3 (filter). |
| `out_pin` | `7` | GPIO (BCM) of OUT. |

The measurement runs in its own thread. The LEDs are switched off when the node stops.
