# BMI323 IMU + BMM350 Magnetometer

The **Bosch BMI323** is a current low-noise 6-axis IMU (accelerometer + gyroscope), the
successor of the BMI160/BMI270. The **BMM350** is Bosch's newest magnetometer (TMR technology,
lower noise than the BMM150). Boards that carry both: DFRobot Fermion **SEN0695** (9 DOF) and
**SEN0697** (10 DOF, plus a BMP581 barometer); single-chip breakouts work too.

`bmi323_node` drives both chips directly over I2C, with the BMM350's factory compensation
(offsets, sensitivity, temperature coefficients and cross-axis terms read from its OTP memory),
ported from Bosch's BMM350_SensorAPI.

## 🧠 What you get
*   `sensor_msgs/Imu` with acceleration (m/s²), angular velocity (rad/s, gyro bias measured at
    start removed) and an orientation from the built-in Madgwick filter — see
    [IMU fusion](../../../../docs/IMU_FUSION.md). Keep the sensor still for the first 2 s.
*   `sensor_msgs/MagneticField` in tesla, if a BMM350 answers, corrected by the robot's
    magnetometer calibration, and `~/heading`: compass degrees, tilt-compensated with the
    accelerometer.
*   The chip's output data rate is the smallest one at or above `publish_rate`.

## 📦 Bill of Materials
*   Raspberry Pi
*   DFRobot Fermion SEN0695 / SEN0697, or a BMI323 and/or BMM350 breakout

The **Gravity** versions (SEN0694, SEN0696) have their own microcontroller with an I2C/UART
protocol and are not covered by this node.

## 🔌 Wiring
| Board | Raspberry Pi |
|-------|--------------|
| 3V3 | 3.3V (Pin 1) |
| GND | GND (Pin 6) |
| SDA | GPIO 2 (Pin 3) |
| SCL | GPIO 3 (Pin 5) |

Addresses: BMI323 **0x68** or **0x69** (DFRobot default 0x69), BMM350 **0x14** or **0x15**. The
node finds them by itself (`i2c_address: -1`, `mag_address: -1`).

## 🚀 Usage
```bash
ros2 launch xpi_sensors bmi323.launch.py
ros2 topic echo /bmi323/imu
ros2 topic echo /bmi323/mag
```
Without the sensor: `mock_hardware:=true` (lying flat, slowly turning).

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number. |
| `i2c_address` | int | `-1` | BMI323; `-1` tries 0x68, then 0x69. |
| `magnetometer` | bool | `true` | Use a BMM350 if one answers (warning if none). |
| `mag_address` | int | `-1` | BMM350; `-1` tries 0x14, then 0x15. |
| `publish_rate` | float | `50.0` | Hz, Imu messages (the ODR follows: 25–6400 Hz). |
| `accel_range` | int | `8` | g: 2, 4, 8, 16. |
| `gyro_range` | int | `2000` | deg/s: 125, 250, 500, 1000, 2000. |
| `mag_rate` | float | `25.0` | Hz: 1.5625, 3.125, 6.25, 12.5, 25, 50, 100, 200, 400. |
| `mag_averaging` | int | `4` | 1, 2, 4, 8 samples (lowered automatically at 100 Hz and above). |
| `frame_id` | string | `imu_link` | Frame of all messages. |
| `mag_calibration_file` | string | `~/.config/xpi/bmm350_mag_calibration.json` | Saved magnetometer calibration; `''` = none. |
| `mag_calibration_time` | float | `30.0` | s of turning during `~/calibrate_mag`. |
| `declination_deg`, `heading_offset_deg` | float | `0.0` | Magnetic declination (east positive) and the board's mounting angle, added to `~/heading`. |
| `calibrate_gyro`, `gyro_calibration_time` | bool, float | `true`, `2.0` | Gyro bias at start. |
| `orientation`, `madgwick_beta` | bool, float | `true`, `0.1` | Built-in orientation filter. |
| `use_magnetometer`, `mag_axes` | bool, string | `false`, `x,y,z` | 9-axis fusion with the BMM350, its axes in the BMI323 frame. |
| `mock_hardware` | bool | `false` | Simulated readings. |

## 🛠 Services
*   `~/calibrate_gyro` (`std_srvs/Trigger`): measure the gyro bias again.
*   `~/calibrate_mag` (`std_srvs/Trigger`): magnetometer calibration (below).

## 📊 Topics
*   `~/imu` (`sensor_msgs/Imu`), with orientation.
*   `~/mag` (`sensor_msgs/MagneticField`, T) — only with a BMM350, calibrated.
*   `~/heading` (`std_msgs/Float32`) — degrees clockwise from north of the board's x axis,
    tilt-compensated; only with a BMM350.
*   `~/temperature` (`sensor_msgs/Temperature`): BMI323 die temperature, about once per second.

**Magnetometer calibration** (once, with the board on the robot): call `~/calibrate_mag`
(`std_srvs/Trigger`) and turn the robot through a full circle twice within 30 s; the hard-iron
offset and soft-iron scale are saved and loaded at every start. Details in the
[QMC5883L block](../../magnetometer_qmc5883l/README.md#-calibration-do-it-once-on-the-robot).
Do it before `use_magnetometer:=true`: the 9-axis fusion uses the calibrated field.

## ⚠️ Notes
*   The axes of the two chips are not necessarily aligned on every board: check with the board's
    drawing and rotate in the filter or URDF if needed.
*   The BMM350's factory compensation only covers the chip; the robot's own field (motors,
    batteries, steel) needs `~/calibrate_mag`.
*   Untested on hardware so far.
