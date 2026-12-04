# DFRobot SEN0682 64 × 8 dToF Solid-State LiDAR (UART)

The **Gravity: 64×8 Matrix DTOF 3D Laser Ranging Sensor** measures 512 points at once — 64
across a **120°** horizontal field of view and 8 rows over **20°** vertically — from 0.1 to 5 m.
Direct time of flight makes it robust against sunlight and surface colour, and it has no moving
parts: a wide "3D bumper" for obstacle avoidance, a short-range 2D scan for navigation, or a
coarse depth image. Interface: UART at 921600 baud (Gravity 4-pin), or USB-C.

## 🧠 How it works
*   At start the node puts the sensor in single-frame mode with all 512 points
    (`AT+SPAD_FRAME_MODE=1`, `AT+SPAD_OUTPUT_LINE_DATA=0,32,63`) and, with `save_config`, stores
    that in the sensor.
*   Every frame is triggered (`AT+SPAD_TRIG_ONE_FRAME=1`); the sensor answers `OK` and 512 points of
    x, y, z in mm plus an intensity. Reading runs in a background thread.
*   Points are converted to the robot's convention (x forward, y left, z up, REP 103) with `axes`.
    Points with no return or outside `min_range`…`max_range` become NaN.

## 📦 Bill of Materials
*   Raspberry Pi (a Pi 3 or later for 921600 baud on the PL011 UART)
*   DFRobot SEN0682 with its Gravity PH2.0-4P cable (or a USB-C cable)

## 🔌 Wiring

| SEN0682 | Raspberry Pi |
|---------|--------------|
| 5V  | 5V (Pin 2) — **5 V only**, not 3.3 V |
| GND | GND (Pin 6) |
| TX  | GPIO 15 / RXD (Pin 10) |
| RX  | GPIO 14 / TXD (Pin 8) |

Enable the UART (`raspi-config` → Interface Options → Serial Port: login shell *no*, hardware
*yes*); on a Pi 3/4 also `dtoverlay=disable-bt` so `/dev/ttyAMA0` is the full PL011 UART that
manages 921600 baud. Over USB-C the port is `/dev/ttyACM0` or `/dev/ttyUSB0`.

## 🚀 Quick Start
```bash
ros2 launch xpi_sensors dtof64x8.launch.py serial_port:=/dev/ttyAMA0
ros2 topic echo /dtof64x8/nearest --field range
rviz2   # add PointCloud2 /dtof64x8/points and LaserScan /dtof64x8/scan, fixed frame dtof_link
```
Without the sensor: `mock_hardware:=true` (a wall at 2 m with a box at 0.8 m in front).

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `serial_port` | string | `/dev/ttyAMA0` | UART, or `/dev/ttyACM0` / `/dev/ttyUSB0` over USB. |
| `rate` | float | `10.0` | Frames per second (one frame is 4 KB, ~45 ms at 921600 baud), up to 20. |
| `axes` | string | `z,-x,-y` | ROS x, y, z from the sensor's x, y, z. The default assumes the sensor reports x right, y down, z forward (camera convention). If the cloud looks mirrored or upside down, flip a sign, e.g. `z,x,-y`. |
| `min_range`, `max_range` | float | `0.1`, `5.0` | m; points outside become NaN. |
| `scan_min_z`, `scan_max_z` | float | `-0.05`, `0.3` | m relative to the sensor: the height band that `~/scan` and `~/nearest` use. Keep the floor out, include anything the robot could hit. |
| `save_config` | bool | `true` | Store single-frame / all-points mode in the sensor at start (one flash write per start). |
| `frame_id` | string | `dtof_link` | |
| `mock_hardware` | bool | `false` | Simulated sensor, through the same protocol code. |

## 📊 Topics
*   `~/points` (`sensor_msgs/PointCloud2`): organized 64 × 8, fields x, y, z, intensity; NaN where
    there is no return.
*   `~/depth` (`sensor_msgs/Image`, `32FC1`, 64 × 8): forward distance in m per point.
*   `~/scan` (`sensor_msgs/LaserScan`): 64 beams over 120°, per beam the closest point within
    the height band; `+inf` where nothing was seen. Feeds `slam_toolbox`, Nav2 costmaps or the
    `nearest`-style obstacle logic of a 2D LiDAR.
*   `~/nearest` (`sensor_msgs/Range`): closest forward distance within the height band, `+inf`
    when nothing is in range (REP 117).

**Stop the robot near an obstacle** — `~/nearest` with the sensor alert parameters as a
[cmd_vel mux](../../../actuators/cmd_vel_mux/README.md) safety input:
```bash
ros2 run xpi_sensors dtof64x8_node --ros-args -r __node:=front \
    -p alert_source:=nearest -p alert_below:=0.35 -p alert_hysteresis:=0.1
ros2 run xpi_actuators cmd_vel_mux_node --ros-args -p safety_inputs:="['front:/front/alert:0.5']"
```

## ⚠️ Notes
*   The row order and axis directions come from DFRobot's library, which documents x, y, z in mm
    but not their directions; check once by holding a hand to one side and adjust `axes`.
*   Glass, mirrors and very dark matt surfaces return few points.
*   Untested on hardware so far.
