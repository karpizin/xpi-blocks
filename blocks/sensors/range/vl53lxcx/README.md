# VL53L5CX / VL53L8CX Multizone ToF ("mini depth camera")

ST's multizone Time-of-Flight sensors measure distance in **8×8 (or 4×4) zones** over a
45°×45° field of view, up to 4 m. To a robot that is a tiny depth camera: enough to see
*where* an obstacle is (left, right, low, high), not just *that* there is one.

| | VL53L5CX | VL53L8CX |
| :--- | :--- | :--- |
| Zones | 4×4 or 8×8 | 4×4 or 8×8 |
| Field of view | 45°×45° (63° diagonal) | 45°×45° (65° diagonal) |
| Range | 2 cm – 4 m | 2 cm – 4 m (better in sunlight) |
| Rate | 8×8 up to 15 Hz, 4×4 up to 60 Hz | same |
| Interface | I2C (0x29) | I2C (0x29) or SPI (only I2C is supported here) |

Common boards: Pimoroni / SparkFun VL53L5CX breakouts, Pololu VL53L5CX/VL53L8CX carriers,
ST SATEL-VL53L5CX / SATEL-VL53L8CX, senseBox ToF.

## 🔌 Wiring (I2C)

| Sensor board | Raspberry Pi | Notes |
| :--- | :--- | :--- |
| VIN / 3V3 | 3.3 V (pin 1) | Check your board: some need 3.3 V only, some have a regulator. |
| GND | GND (pin 6) | |
| SDA | GPIO 2 (pin 3) | |
| SCL | GPIO 3 (pin 5) | |
| LPn | any GPIO (optional) | Lets the node reset the sensor at start (`lpn_pin`). Needed to give several sensors different addresses. |
| SPI_I2C_N (VL53L8CX) | GND | Selects I2C. On most breakouts it is already pulled down. |

### ⚠️ Speed up the I2C bus
At start-up the node uploads the sensor firmware (~86 KB) over I2C. At the Pi's default
100 kHz that takes about 8–10 s; at 1 MHz about 1 s. Both sensors support 1 MHz:

```
# /boot/firmware/config.txt
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=1000000
```
Use 400000 if other devices on the bus do not support Fast-mode Plus.

## 🚀 Usage
```bash
pip install circuitpython-vl53lxcx         # in the Docker image already
ros2 launch xpi_sensors vl53lxcx.launch.py
ros2 launch xpi_sensors vl53lxcx.launch.py resolution:=4 ranging_frequency:=30
ros2 launch xpi_sensors vl53lxcx.launch.py mock_hardware:=true   # simulated scene
```

The data is in the sensor frame (`frame_id`, default `tof_link`): **x forward, y left, z up**
(REP 103). Publish where the sensor sits on the robot, e.g. 10 cm ahead, 5 cm up:
```bash
ros2 run tf2_ros static_transform_publisher --x 0.10 --z 0.05 --frame-id base_link --child-frame-id tof_link
```
In RViz add a *PointCloud2* display on `/vl53lxcx/points` (8×8 points) or an *Image* display
on `/vl53lxcx/depth`.

## 📡 Interface

### Publishers
*   `~/points` (`sensor_msgs/PointCloud2`): organized cloud, `height` × `width` = rows × columns
    (image order: row 0 = top, column 0 = left, seen from the sensor). Fields `x`, `y`, `z`
    (m) and `intensity` (signal per SPAD, kcps). Zones without a valid target are NaN.
*   `~/depth` (`sensor_msgs/Image`, `32FC1`): perpendicular distance per zone in metres, same
    layout, NaN = no valid target.
*   `~/nearest` (`sensor_msgs/Range`): the closest valid zone (forward distance), `+inf` when
    nothing is in range (REP 117). Feed it to anything that takes a `Range`, e.g. a stop-distance
    check. `nearest_min_z` / `nearest_max_z` keep the floor out of it.

### Parameters
*   `mock_hardware` (bool, default: `false`): Simulated scene (a wall at 1.5 m, a box moving left and right at 0.6 m).
*   `model` (string, default: `auto`): `auto`, `VL53L5CX` or `VL53L8CX`. The chip ID is read either way; a named model must match it.
*   `i2c_bus` (int, default: `1`): I2C bus number.
*   `i2c_address` (int, default: `0x29`): I2C address (0x29 = 41).
*   `lpn_pin` (int, default: `-1`): BCM GPIO wired to LPn; the node resets the sensor through it. `-1` = not wired.
*   `resolution` (int, default: `8`): Zones per side: `4` or `8`.
*   `ranging_frequency` (int, default: `15`): Frames per second: 1–15 at 8×8, 1–60 at 4×4.
*   `target_order` (string, default: `closest`): With several targets in a zone, report the `closest` (obstacle avoidance) or the `strongest`.
*   `valid_status` (int[], default: `[5, 6, 9]`): Target status codes accepted as valid (ST: 5 = valid; 6, 9 = valid with lower confidence). Other zones are NaN.
*   `min_range` (float, default: `0.02`): Zones closer than this are NaN (m).
*   `max_range` (float, default: `4.0`): Zones farther than this are NaN (m).
*   `frame_id` (string, default: `tof_link`): Frame of all three topics.
*   `flip_horizontal` (bool, default: `false`): Mirror left/right (sensor mounted rotated).
*   `flip_vertical` (bool, default: `false`): Mirror top/bottom. Set both for a sensor mounted upside down.
*   `nearest_min_z` (float, default: `-10.0`): `~/nearest` ignores points lower than this (m, sensor frame).
*   `nearest_max_z` (float, default: `10.0`): `~/nearest` ignores points higher than this (m, sensor frame).

## 🧭 Orientation and geometry
*   **Zone order.** The receiver lens flips the image: zone 0 sees the top-right of the scene,
    the last zone the bottom-left (ST UM2884 / UM3109). The node mirrors the zones into image
    order, so the left of the depth image is the left of what the sensor sees.
    "Top" is the sensor's reference orientation from the datasheet. **Check it once:** hold
    your hand in front of the left half of the sensor and look at the depth image or at `y > 0`
    points. If it shows up on the right, set `flip_horizontal`; if top/bottom are swapped, set
    `flip_vertical`.
*   **Distance is perpendicular**, not along the zone's ray (the sensor converts it): a flat
    wall facing the sensor reads the same in every zone. A zone at distance *d* is the point
    `(d, d·tan(θy), d·tan(θz))`, θ = the zone centre's angle from the axis
    (±3.0°, ±8.8°, ±14.5°, ±19.9° at 8×8).
*   **Floor.** Mounted low and level, the bottom rows see the floor at an angle. With the
    sensor 6 cm above the floor, `nearest_min_z:=-0.04` keeps the floor out of `~/nearest`
    (the cloud still has it).

## ⚠️ Troubleshooting
*   **Start-up takes ~10 s:** the firmware upload at 100 kHz. Raise the I2C speed (above).
*   **`device not detected`:** check the address with `i2cdetect -y 1` (0x29). With LPn
    wired, the sensor answers only while LPn is high.
*   **Several sensors:** they all start at 0x29. Address changes are not supported by the
    node yet; use one I2C bus (or mux channel) per sensor (`i2c_bus`).
*   **Black zones (NaN) on glass, black or very shiny surfaces, or in sunlight:** expected;
    the VL53L8CX copes better with ambient light. Accepting status 12 (`valid_status`) gives
    more points but also edge artefacts.
*   **Driver:** [`circuitpython-vl53lxcx`](https://pypi.org/project/circuitpython-vl53lxcx/)
    (MIT, senseBox), which ships ST's firmware. Its version 0.0.5 cannot find the firmware
    file on regular Linux Python; the node works around it.
