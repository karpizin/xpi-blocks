# Wheel Odometry (Differential Drive)

`diff_drive_odometry_node` turns the counts of two wheel encoders into `nav_msgs/Odometry` on
`/odom` and the TF `odom` → `base_link`, the input SLAM and navigation expect
([BLE SLAM](../ble_slam/README.md), [UWB beacons](../uwb_beacons/README.md), slam_toolbox).

```
left encoder  ─ /left_encoder/ticks  ┐
                                     ├─► diff_drive_odometry_node ─► /odom + TF odom→base_link
right encoder ─ /right_encoder/ticks ┘
```

The counts come from [rotary_encoder_node](../../inputs/rotary_encoder/README.md) (C++,
`xpi_realtime`), so no edges are lost at motor speeds.

## 🚀 Usage
```bash
ros2 launch xpi_navigation diff_drive_odometry.launch.py \
    ticks_per_revolution:=1440 wheel_radius:=0.033 wheel_separation:=0.15
ros2 topic echo /odom
```
Calibrate on the floor: drive 1 m straight and correct `wheel_radius` by the ratio of real to
measured distance; spin 10 turns in place and correct `wheel_separation` the same way.

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `left_ticks_topic` | string | `/left_encoder/ticks` | Cumulative counts (`std_msgs/Int32`) of the left wheel. |
| `right_ticks_topic` | string | `/right_encoder/ticks` | Same for the right wheel. |
| `ticks_per_revolution` | float | `1440.0` | Counts per wheel turn: encoder CPR × 4 (X4) × gear ratio. |
| `wheel_radius` | float | `0.033` | m. |
| `wheel_separation` | float | `0.15` | m between the wheel centres (as `diff_drive_node`). |
| `invert_left` | bool | `false` | Encoder counts down when the wheel turns forward. |
| `invert_right` | bool | `false` | Same, right wheel. |
| `publish_rate` | float | `20.0` | Hz. |
| `odom_frame` | string | `odom` | `header.frame_id`. |
| `base_frame` | string | `base_link` | `child_frame_id`. |
| `publish_tf` | bool | `true` | Also broadcast the TF. |

## 📊 Topics
*   `odom` (`nav_msgs/Odometry`): pose (x, y, yaw) and twist (forward speed, turn rate).
*   Subscribes `/left_encoder/ticks`, `/right_encoder/ticks` (`std_msgs/Int32`, wrap-around handled).

## ⚠️ Limits
Nothing is published until both encoders have reported. Odometry from wheel counts does not see
slip: the error grows with distance and on every turn. Covariances are fixed rough values.
