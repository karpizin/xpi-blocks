# IMU: Gyro Bias and Built-in Orientation (MPU6050, MPU9250, BMI323)

These IMUs have no sensor fusion on the chip (unlike the BNO055). Their nodes now do two things
that used to need an extra package:

## 1. Gyro bias at start
A MEMS gyroscope reads a small rotation when it is still: its zero-rate offset, typically 1–3 °/s
and up to 20 °/s on an MPU6050. Integrated, 1 °/s is a full minute's worth of 60° heading drift.

For the first `gyro_calibration_time` seconds (2 s) after start the node averages the gyro and
subtracts that from then on. **Keep the robot still while it starts.** If it moves (the gyro
readings spread, the accelerometer is far from 1 g, or the mean is above 20 °/s, which no bias
is), the node logs a warning and starts the window again; until it succeeds the rates are
published uncorrected and the orientation as unknown.

To repeat it later (the bias changes with temperature), stop the robot and call:
```bash
ros2 service call /<node>/calibrate_gyro std_srvs/srv/Trigger
```

## 2. Orientation (Madgwick filter)
With `orientation: true` (default) the node runs Sebastian Madgwick's filter on the corrected
gyro and the accelerometer and fills the orientation of its `sensor_msgs/Imu`:

*   **Roll and pitch** are absolute (gravity), accurate to about a degree when not accelerating.
*   **Yaw** starts at 0 and drifts slowly without a magnetometer (the orientation covariance
    says so: 0.1 rad² for yaw). `use_magnetometer: true` (MPU9250, BMI323 + BMM350) makes yaw
    absolute — only worth it once the magnetometer is calibrated for the robot's own magnetic
    field.
*   `madgwick_beta` (0.1) trades smoothness for how fast gravity corrects the gyro: raise it if
    the angles lag, lower it if they shake on a vibrating robot.

| Node | Topic with orientation |
| :--- | :--- |
| `mpu6050_node` | `~/imu/data` (new; `~/imu/data_raw` stays without orientation) |
| `mpu9250_node` | `~/imu` |
| `bmi323_node` | `~/imu` |

You no longer need `imu_filter_madgwick`; set `orientation: false` if you prefer it (or
`robot_localization`'s own fusion): the Imu message then marks the orientation unknown.

## Magnetometer axes
On the MPU9250 the AK8963 magnetometer sits rotated: its x is the accelerometer's y and its z
points the other way. `mag_axes: 'y,x,-z'` (default) turns it into the IMU frame, and `~/mag` is
published in that frame. For a BMI323 + BMM350 board the default is `x,y,z`; check the board's
axis drawing.

## Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `calibrate_gyro` | bool | `true` | Measure the gyro bias at start. |
| `gyro_calibration_time` | float | `2.0` | s the robot must stay still. |
| `orientation` | bool | `true` | Madgwick orientation in the Imu message. |
| `madgwick_beta` | float | `0.1` | Filter gain. |
| `use_magnetometer` | bool | `false` | 9-axis fusion (MPU9250, BMI323 with a BMM350). |
| `mag_axes` | string | `y,x,-z` / `x,y,z` | Magnetometer axes in the IMU frame. |

Service: `~/calibrate_gyro` (`std_srvs/Trigger`).
