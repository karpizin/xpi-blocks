# Wheel Odometry (Differential Drive)

Two wheel encoders → `nav_msgs/Odometry` on `/odom` and the TF `odom` → `base_link`, the input
SLAM and navigation expect ([BLE SLAM](../ble_slam/README.md), [UWB beacons](../uwb_beacons/README.md),
slam_toolbox). Two nodes, for where the counts come from:

*   **Encoders on the Pi's GPIO: `wheel_odometry_node`** (C++, `xpi_realtime`;
    `diff_drive_odometry.launch.py`). It reads both encoders from the kernel's edge events, so
    no edges are lost at motor speeds, and takes the wheel speeds from the edge timestamps: the
    twist is exact and steady, also when a wheel makes only a few counts per period.
*   **Counts on topics** (a microcontroller, [xpi_mcu](../../mcu/xpi_mcu/README.md)):
    `diff_drive_odometry_node` (Python, `xpi_navigation`) subscribes to two cumulative
    `std_msgs/Int32` counts. Its speed is counts per period, so it jitters when the count topics
    and its timer are not in step.

```
encoders (GPIO, 4 lines) ─► wheel_odometry_node ─► /odom + TF odom→base_link
/xpi_mcu/motor_a/ticks ┐
                       ├─► diff_drive_odometry_node ─► /odom + TF odom→base_link
/xpi_mcu/motor_b/ticks ┘
```

## 🚀 Usage
```bash
ros2 launch xpi_navigation diff_drive_odometry.launch.py \
    ticks_per_revolution:=1440 wheel_radius:=0.033 wheel_separation:=0.15
ros2 topic echo /odom
```
Calibrate on the floor: drive 1 m straight and correct `wheel_radius` by the ratio of real to
measured distance; spin 10 turns in place and correct `wheel_separation` the same way.

## ⚙️ Parameters
Both nodes:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `ticks_per_revolution` | float | `1440.0` | Counts per wheel turn: encoder CPR × 4 (X4) × gear ratio. |
| `wheel_radius` | float | `0.033` | m. |
| `wheel_separation` | float | `0.15` | m between the wheel centres (as `diff_drive_node`). |
| `invert_left` | bool | `false` | Encoder counts down when the wheel turns forward. |
| `invert_right` | bool | `false` | Same, right wheel. |
| `publish_rate` | float | `20.0` | Hz. |
| `odom_frame` | string | `odom` | `header.frame_id`. |
| `base_frame` | string | `base_link` | `child_frame_id`. |
| `publish_tf` | bool | `true` | Also broadcast the TF. |

`wheel_odometry_node` only:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `left_pin_a`, `left_pin_b` | int | `17`, `27` | GPIO (BCM) of the left encoder's A and B. |
| `right_pin_a`, `right_pin_b` | int | `22`, `23` | Same, right encoder. |
| `mode` | int | `4` | Counts per quadrature cycle: 1, 2 or 4 (`ticks_per_revolution` must match). |
| `pull_up` | bool | `true` | Internal pull-ups (open-collector encoders). |
| `rt_priority` | int | `50` | SCHED_FIFO priority of the edge thread, 0 = normal. |
| `gpio_chip` | string | `''` | gpiochip name or path; empty = the Raspberry Pi header chip. |
| `mock_hardware` | bool | `false` | Simulated wheels (`mock_edges_per_s`, default 400; the right one 10 % slower). |

`diff_drive_odometry_node` only:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `left_ticks_topic` | string | `/left_encoder/ticks` | Cumulative counts (`std_msgs/Int32`) of the left wheel. |
| `right_ticks_topic` | string | `/right_encoder/ticks` | Same for the right wheel. |

## 📊 Topics
*   `odom` (`nav_msgs/Odometry`): pose (x, y, yaw) and twist (forward speed, turn rate).
*   `wheel_odometry_node`: `~/left_ticks`, `~/right_ticks` (`std_msgs/Int32`): the counts, sign as configured.
*   `diff_drive_odometry_node`: subscribes `/left_encoder/ticks`, `/right_encoder/ticks`
    (`std_msgs/Int32`, wrap-around handled).

## ⚠️ Limits
`diff_drive_odometry_node` publishes nothing until both encoders have reported. Odometry from wheel counts does not see
slip: the error grows with distance and on every turn. Covariances are fixed rough values.
