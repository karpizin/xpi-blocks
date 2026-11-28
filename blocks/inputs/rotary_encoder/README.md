# Rotary Encoder (GPIO): Quadrature Decoder

This block reads standard **Incremental (Quadrature) Encoders**.
These are commonly found on DC motors (for odometry) or as user input dials.

The node counts "ticks" based on the state changes of pins A and B.

It is a **C++ node** (package `xpi_realtime`): edges come from the kernel through libgpiod,
queued with timestamps, and are decoded in their real order in a dedicated thread. Nothing is
lost while the process is busy, so motor encoders running at tens of kHz count correctly, and
full X4 decoding (4 counts per cycle) is the default. In Docker pass `/dev/gpiochip0`.

## 📋 Supported Devices
This driver works with any **Incremental Quadrature Encoder**:
*   **KY-040:** The standard "knob" module for Arduino/RPi.
*   **Optical Shaft Encoders:** Often attached to the back of DC motors (yellow TT motors with disks, or metal gearmotors).
*   **Generic Mechanical Encoders:** (Bourns, ALPS) commonly used for volume control.

> **Note:** This block is **NOT** for absolute magnetic encoders (like AS5600) which use I2C/PWM. For those, a separate I2C driver is needed.

## ⚡ Wiring (GPIO)

| Encoder Pin | Raspberry Pi Pin | Description |
| :--- | :--- | :--- |
| **VCC** | 3.3V or 5V | Depends on encoder specs. |
| **GND** | GND | Ground. |
| **CLK / A** | GPIO X | Phase A. |
| **DT / B** | GPIO Y | Phase B. |
| **SW** | GPIO Z | (Optional) Push button. |

## 🚀 Usage

### 1. Launch the Node
```bash
ros2 launch xpi_inputs rotary_encoder.launch.py
```

### 2. Verify Data
```bash
ros2 topic echo /left_encoder/ticks
```
*Output: Integers incrementing/decrementing.*

## ⚙️ ROS2 Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `pin_a` | int | `17` | GPIO pin for Phase A (BCM numbering). |
| `pin_b` | int | `27` | GPIO pin for Phase B. |
| `reverse` | bool | `False` | Invert counting direction. |
| `publish_rate` | float | `20.0` | Hz to publish tick count. |
| `mode` | int | `4` | Counts per quadrature cycle: `4` (every edge), `2` (edges of A), `1` (rising edges of A, as the old Python node). |
| `pull_up` | bool | `True` | Internal pull-ups on A and B (KY-040 and open-collector encoders). |
| `gpio_chip` | string | `""` | gpiochip name or path; empty = the Raspberry Pi header chip (Pi 5 included). |
| `rt_priority` | int | `50` | SCHED_FIFO priority of the edge thread (`0` = normal scheduler). |
| `mock_hardware` | bool | `False` | Simulated forward rotation at `mock_edges_per_s` (default 400) instead of GPIO. |

Impossible transitions (both channels changed at once, meaning an edge was missed) are not
counted as motion; the node logs a warning with their number.

## 🧩 Topics Interface

### Publishers
*   `~/ticks` (`std_msgs/msg/Int32`) - Cumulative tick count.
*   `~/velocity` (`std_msgs/msg/Float32`) - Speed in ticks/second.
