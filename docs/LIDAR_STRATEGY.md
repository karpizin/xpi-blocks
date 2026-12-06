# XPI-Blocks: LiDAR & Depth Sensing Strategy

This document outlines the approach for integrating light detection and ranging (LiDAR) sensors into the XPI-Blocks ecosystem.

## 📏 Classification of Sensors

### 1. 1D Rangefinders (Point Sensors)
Best for: Altitude hold, door detection, obstacle avoidance in a specific direction.
*   **Budget:** VL53L1X (ToF), HC-SR04 (Sonar).
*   **Outdoor/Long Range:** TFmini Plus, TF-Luna, Garmin Lidar-Lite.

### 2. 2D Scanning LiDARs (360° Mapping)
Best for: SLAM (Simultaneous Localization and Mapping), navigation, floor cleaning robots.
*   **Mechanical:** RPLIDAR A1/A2, LDROBOT LD19.
*   **Solid-State (MEMS/Flash):** CE30-A.

### 3. 3D Depth Cameras & LiDARs (Spatial Awareness)
Best for: Object recognition, complex obstacle avoidance, gesture control.
*   **Stereo Depth:** Luxonis OAK-D (recommended), Intel RealSense.
*   **3D LiDAR:** Livox Mid-360, HPS-3D160.
*   **Solid-state matrix dToF (supported):** DFRobot SEN0682, 64×8 points over 120°×20°, up to 5 m — a wide 3D bumper rather than a mapping LiDAR.

---

## 🛠 Integration Status

| Class | Supported | Planned |
| :--- | :--- | :--- |
| 1D | VL53L1X, TF-Luna / TFmini Plus / TF02-Pro / TF03, HC-SR04 / JSN-SR04T (C++) | Garmin LIDAR-Lite |
| Multizone / solid-state | VL53L5CX / VL53L8CX (8x8), DFRobot SEN0682 (64x8) | |
| 2D 360° | LDROBOT LD19 / LD06 (C++), SLAM with `slam_toolbox` | RPLIDAR A1/A2 through the vendor's ROS 2 driver with a ready launch file |
| 3D / depth | | Luxonis OAK-D (depth plus on-camera detection, a strong fit for the MCP agent), Livox Mid-360 |

Next: a depth camera (OAK-D), so the MCP agent gets "person at 2.5 m, 30° left" rather than
raw ranges.

---

## 🔌 Hardware Interface Standards
*   **UART:** Preferred for 1D rangefinders due to wiring simplicity.
*   **SPI/I2C:** Used for short-range ToF.
*   **USB 3.0 / Ethernet:** Mandatory for 3D/High-density data.
