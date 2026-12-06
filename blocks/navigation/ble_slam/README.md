# BLE SLAM & Localization

This block implements **Indoor Positioning** using Bluetooth Low Energy (BLE) beacons. It supports two modes of operation:

1.  **LOCALIZATION (Trilateration):** The robot knows the coordinates of the beacons (from a YAML map) and calculates its own position $(x, y)$.
2.  **MAPPING (range-only SLAM):** The robot does not know where the beacons are. It estimates them, and corrects its own odometry drift, from wheel odometry and RSSI ranges collected while it moves.

## 🧠 How it Works

### Localization (Trilateration)
The node receives distances to 3 or more known beacons. It solves a **Non-linear Least Squares** problem to find the point $(x, y)$ that minimizes the error between measured distances and calculated distances to the anchors.
*   **Math:** `minimize sum( || Robot - Beacon_i || - MeasuredDist_i )^2`
*   **Solver:** `scipy.optimize.least_squares`

### Mapping (sliding-window pose graph)
Each time ranges arrive (and the robot has moved at least `keyframe_distance` since the last
one) the node adds a **keyframe**: the robot position at that moment. The unknowns are the
positions of the last `window_size` keyframes and of the beacons; the constraints are
*   **odometry:** consecutive keyframes are as far apart as odometry says (uncertainty grows
    with the distance travelled: `odom_noise`);
*   **ranges:** each keyframe is at the measured distance from each beacon it heard
    (uncertainty `range_sigma + range_sigma_rel × distance`);
*   **priors:** the first keyframe is the origin of the `map` frame (= the odometry frame at
    start). Keyframes that leave the window leave their last estimate as a prior on the
    oldest kept keyframe and on the beacons they saw.

All of it is solved with `scipy.optimize.least_squares` (Huber loss against outlier ranges)
after every keyframe, in a few milliseconds for the default window.

*   **A beacon appears on the map** once it was heard from 4 keyframes that are not on one
    line (spread across the line at least `init_spread`). From a straight path a beacon could
    be on either side of it: **drive a curve or turn** while mapping.
*   Beacons listed in `beacons_file` (if any) are kept fixed: two or three surveyed beacons
    tie the map to your room coordinates.
*   Only the position is corrected; the heading comes from odometry (`~/pose` copies its
    orientation).
*   With `save_beacons_file` the estimated map is written on shutdown in the `beacons_file`
    format, ready for LOCALIZATION.

In simulation (4 beacons, 25 % RSSI range noise, 5 % odometry drift) the pose error after 24 m
of driving is about half of the raw odometry's (0.5 m vs 1.2 m), and beacons land within ~1 m.

## 📦 Setup

### 1. Place Beacons
Place at least 3 (ideally 4+) BLE beacons in your room. Ensure they are not in a straight line (collinear). Measure their coordinates relative to a corner (0,0).

### 2. Create Map File
Edit `xpi_navigation/config/known_beacons.yaml`:
```yaml
beacons:
  "AA:BB:CC:DD:EE:01": [0.0, 0.0, 1.5]
  "AA:BB:CC:DD:EE:02": [5.0, 0.0, 1.5]
  "AA:BB:CC:DD:EE:03": [2.5, 4.0, 1.5]
```

### 3. Install Dependencies
```bash
pip3 install scipy
```

## 🚀 Usage

**Start Localization:**
```bash
ros2 launch xpi_navigation ble_slam.launch.py mode:=LOCALIZATION beacons_file:=/path/to/your/map.yaml
```

**Map the beacons, then save them:**
```bash
ros2 launch xpi_navigation ble_slam.launch.py mode:=MAPPING beacons_file:='' \
  save_beacons_file:=$HOME/beacons.yaml odom_topic:=/odom
# drive around (curves, not only straight lines), then Ctrl+C
```

**Start Ranging Only (Debugging):**
```bash
ros2 run xpi_navigation ble_ranging_node
```

## 📡 Interface

### Subscribers
*   `/ble_ranging_node/raw_ranges` (`std_msgs/String`, parameter `ranges_topic`): JSON `{"beacon_id": distance_m}`.
*   Odometry (`nav_msgs/Odometry`) on the topic of the `odom_topic` parameter: required in MAPPING.

### Publishers
*   `~/pose` (`geometry_msgs/PoseWithCovarianceStamped`): robot position in the map frame, with
    its x/y covariance from the solver.
*   `~/mapped_beacons` (`std_msgs/String`, MAPPING): JSON `{"beacon_id": [x, y]}`, estimated and fixed beacons.

### Parameters
*   `mode` (string, default: `LOCALIZATION`): `LOCALIZATION` or `MAPPING`.
*   `beacons_file` (string, default: `''`): YAML map of known beacons. Required (3+ beacons) for LOCALIZATION; in MAPPING its beacons are kept fixed.
*   `ranges_topic` (string, default: `/ble_ranging_node/raw_ranges`): Range input.
*   `odom_topic` (string, default: `/odom`): Odometry input.
*   `map_frame` (string, default: `map`): Frame of `~/pose`.
*   `window_size` (int, default: `50`): Keyframes in the optimization window.
*   `keyframe_distance` (float, default: `0.1`): Metres to move before a new keyframe (ranges in between are added to the last one).
*   `odom_noise` (float, default: `0.05`): Odometry error per metre travelled (standard deviation, m/m).
*   `range_sigma` (float, default: `0.5`): Range error at zero distance (m).
*   `range_sigma_rel` (float, default: `0.3`): Range error growth with distance (fraction of the range).
*   `init_spread` (float, default: `0.3`): How far (m, standard deviation across the path) the keyframes that heard a new beacon must be from a straight line before it is added.
*   `save_beacons_file` (string, default: `''`): MAPPING: write the estimated map here on shutdown.
*   `scan_duration` (float, default: `1.0`): `ble_ranging_node`: seconds per BLE scan.
*   `measured_power` (int, default: `-59`): `ble_ranging_node`: RSSI (dBm) at 1 m, from the beacon or measured.
*   `environmental_factor` (float, default: `2.5`): `ble_ranging_node`: path-loss exponent N, 2.0 (open space) to 4.0 (walls, people).
*   `name_prefix` (string, default: `ROBOT_BEACON`): `ble_ranging_node`: only beacons whose name starts with this.

## ⚠️ Limitations
*   **Noise:** BLE signal (RSSI) fluctuates heavily. The position output will "jitter". Use a robot-side EKF (e.g., `robot_localization` package) to fuse this `~/pose` with Wheel Odometry for a smooth path.
*   **2D Only:** Solves for X and Y; the beacons' z in `beacons_file` is ignored.
*   **Approximate marginalization:** the priors left by keyframes leaving the window ignore correlations, so the reported beacon uncertainty is optimistic and early beacon estimates are hard to move later. A long first loop through the room gives a better map.
