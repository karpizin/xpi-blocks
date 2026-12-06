# UWB Beacons: Range-Only Navigation (SLAM)

This block implements **indoor positioning** using Ultra-Wideband (UWB) modules (**Qorvo/Decawave DWM1001**).
Unlike GPS, it provides centimeter-level accuracy by measuring the time-of-flight of radio pulses.

## 📡 The Concept: Autonomous Mapping
This block supports **Range-Only SLAM**:
1.  The robot starts with **zero knowledge** of beacon locations.
2.  As it moves, it records distances to discovered IDs.
3.  The system periodically optimizes the map, calculating both the **robot's path** and the **beacons' true coordinates**, even if initial estimates were wrong or missing.

## 📟 Hardware: Qorvo (Decawave) DWM1001

The ranging node talks to a **DWM1001** module running the factory **PANS** firmware
(DWM1001-DEV board, MDEK1001 kit, or a bare DWM1001C), through its UART TLV API.

*   **The robot carries one module configured as a *tag*** (Qorvo/Decawave DRTLS Android app,
    or `nmt` in the module's shell). Up to 4 **anchors** around the room, all in the same network.
*   For `beacon_slam` the anchors' positions do not need to be known. If you enter them in the
    DRTLS app, the tag's location engine also computes its position (published on `~/position`).
*   The node uses `dwm_loc_get` on the binary TLV API, the mode the UART starts in. If someone
    put it into shell mode (Enter twice in a terminal), the node sends `quit` to return.

### Wiring

| Connection | Raspberry Pi | `port` |
| :--- | :--- | :--- |
| **DWM1001-DEV via USB** (J-Link virtual COM) | any USB port | `/dev/ttyACM0` (default) |
| **DWM1001 UART** (module TX/RX, 3.3 V logic) | GPIO 15 (RXD) ← TX, GPIO 14 (TXD) → RX, GND | `/dev/serial0` (enable the UART, disable the serial console) |

115200 baud, 8N1.

## 🚀 Usage

### 1. Launch Ranging and SLAM
```bash
# simulated anchors (default): the robot drives a circle among 4 anchors
ros2 launch xpi_navigation beacon_slam.launch.py
# DWM1001 tag
ros2 launch xpi_navigation beacon_slam.launch.py mock_hardware:=false port:=/dev/ttyACM0
```

### 2. Monitor Map
```bash
ros2 topic echo /beacon_slam/beacon_map
```
*Output: List of Beacon IDs and their calculated [X, Y] coordinates.*

## 🧩 Topics Interface

### Publishers
*   `uwb_ranging_node` `~/raw_ranges` (`std_msgs/msg/String`) - JSON `{"anchor_id": distance_m}`,
    anchor IDs as the 4-digit hex UWB address (`"1A2B"`). Anchors below `min_quality` are left out.
*   `uwb_ranging_node` `~/anchors` (`std_msgs/msg/String`) - JSON list of all anchors the tag
    ranged with: `id`, `distance`, `quality` (0..100), `position` (`x`, `y`, `z` in m and `quality`,
    or `null` when the anchor has no configured position).
*   `uwb_ranging_node` `~/position` (`geometry_msgs/msg/PointStamped`) - the tag's position from its
    location engine; published only when it has one.
*   `beacon_slam_node` `~/beacon_map` (`std_msgs/msg/String`) - JSON of the beacon IDs and their
    estimated `[x, y]`.

### Subscribers
*   `beacon_slam_node` `~/raw_ranges` (remapped to `/uwb_ranging/raw_ranges` by the launch file)
    and `/odom`.

## ⚙️ Parameters (`uwb_ranging_node`)

*   `mock_hardware` (bool, default: `false`): Simulated anchors and a robot driving a circle among them
    (the launch file sets `true` by default).
*   `port` (string, default: `/dev/ttyACM0`): Serial port of the DWM1001.
*   `baud_rate` (int, default: `115200`): UART speed (PANS uses 115200).
*   `publish_rate` (float, default: `10.0`): `dwm_loc_get` polls per second. PANS updates the ranges at
    the tag's update rate (10 Hz at most), so polling faster repeats values.
*   `min_quality` (int, default: `0`): Leave out of `~/raw_ranges` the anchors whose distance quality is lower.
*   `frame_id` (string, default: `uwb`): Frame of `~/position` (the anchors' coordinate system).

If the port cannot be opened or the module does not answer, the node exits with an error
instead of publishing simulated ranges.
*   `odom_topic` (string, default: `/odom`): `beacon_slam_node`: odometry (`nav_msgs/Odometry`) that moves the robot between range measurements.
