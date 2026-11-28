# LDROBOT LD19 / D300 2D LiDAR

The LD19 is a compact, high-performance 2D laser range scanner (LiDAR). It performs a 360-degree scan of the environment and outputs point cloud data over UART.

## 🔌 Wiring
| LD19 Pin | RPi Pin (Physical) | Description |
| :--- | :--- | :--- |
| **VCC** | 5V (Pin 2/4) | Power Supply |
| **GND** | GND (Pin 6) | Ground |
| **TX** | GPIO 15 (Pin 10 - RXD) | Data Transmission (from LiDAR to Pi) |
| **PWM** | GPIO 18 (Pin 12) | Speed Control (Optional) |

*Note: Ensure UART is enabled on your Raspberry Pi and the console is disabled.*

## 🚀 Quick Start
```bash
ros2 launch xpi_realtime ld19.launch.py port:=/dev/ttyUSB0
# or without the lidar: ros2 launch xpi_realtime ld19.launch.py mock_hardware:=true
```

The node is C++ (package `xpi_realtime`). It checks every packet's CRC, takes each point's
angle from its packet (start/end angle), bins a revolution into a **fixed number of equal bins**
(SLAM Toolbox rejects scans whose size changes), marks bins without a return as `+inf`
(REP 117) and publishes counterclockwise angles (REP 103). Serial data is read by a blocking
thread, not polled by a 1 ms timer.

## 📡 Interface
### Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `~/scan` | `sensor_msgs/LaserScan` | Output | 360° laser scan data. |

### Parameters
*   `port` (string, default: `/dev/ttyUSB0`): Serial port path.
*   `baudrate` (int, default: `230400`).
*   `frame_id` (string, default: `lidar_link`): TF frame ID.
*   `num_bins` (int, default: `450`): Points per published scan (4500 points/s at 10 Hz).
*   `range_min` / `range_max` (m, default: `0.02` / `12.0`): Closer or farther returns become `+inf`.
*   `counterclockwise` (bool, default: `true`): ROS convention; `false` keeps the lidar's clockwise angles.
*   `angle_crop_min` / `angle_crop_max` (deg, default: `0` / `0`): Drop lidar angles in this range (e.g. a mast in view); off when max <= min.
*   `mock_hardware` (bool, default: `false`): Simulated 4 x 4 m room.

The PWM pin is not used: the LD19 regulates its own speed at 10 Hz when PWM is left unconnected.
