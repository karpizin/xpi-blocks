# IMU: BNO055 Intelligent 9-DOF Orientation Sensor (I2C)

The BNO055 is a System in Package (SiP), integrating a triaxial 14-bit accelerometer, a triaxial 16-bit gyroscope with a range of ±2000 degrees per second, a triaxial geomagnetic sensor and a 32-bit ARM Cortex M0+ microcontroller running Bosch Sensortec sensor fusion software.

## 📌 Features
*   **Absolute Orientation:** Euler angles and Quaternions.
*   **Sensor Fusion:** All the math is done on-chip (no drift issues).
*   **Linear Acceleration:** Gravity is automatically filtered out.
*   **Interface:** I2C (Address 0x28 or 0x29).

## 🔌 Wiring Diagram

| BNO055 Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VIN | 3.3V (Pin 1) | Red | |
| GND | GND (Pin 9) | Black | |
| SCL | SCL (GPIO 3 / Pin 5) | Yellow | |
| SDA | SDA (GPIO 2 / Pin 3) | Blue | |

> **Note:** On Raspberry Pi, ensure the `i2c_arm_baudrate=100000` is set in `/boot/config.txt` for stable communication.

## 🚀 Quick Start

1.  **Enable I2C:** Use `raspi-config` to enable the I2C interface.
2.  **Install Dependencies:**
    ```bash
    pip install adafruit-circuitpython-bno055
    ```
3.  **Run the Node:**
    ```bash
    ros2 launch xpi_sensors bno055.launch.py
    ```
4.  **Monitor Orientation:**
    ```bash
    ros2 topic echo /bno055/imu
    ```

## 🧭 Calibration That Survives a Restart
The BNO055 calibrates itself while it is moved, but it forgets everything when the power goes off,
so every start means half a minute of turning the robot through figure-eights. The node keeps the
calibration profile in a file:

1.  **First time:** start the node and move the sensor until `~/status` reads
    `Sys:3 G:3 A:3 M:3` — leave it still for a few seconds (gyroscope), tilt it into several
    positions and hold each (accelerometer), wave it through a figure-eight (magnetometer).
2.  As soon as all four reach 3 the node **saves** the offsets and radii to `calibration_file`
    (`~/.config/xpi/bno055_calibration.json`), once per run. `~/save_calibration`
    (`std_srvs/Trigger`) saves on demand, e.g. after a better calibration later.
3.  **Every later start:** the profile is written back to the chip. The magnetometer status still
    starts at 0 and rises within a few seconds of small movements; no figure-eights needed.

```bash
ros2 service call /bno055/save_calibration std_srvs/srv/Trigger
```

Recalibrate (delete the file) after mounting the sensor somewhere else on the robot: the
magnetometer offsets include the robot's own magnetic field. In Docker, keep the file across
container re-creation with a volume:
`volumes: [xpi-config:/home/xpi/.config/xpi]`.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `calibration_file` | string | `~/.config/xpi/bno055_calibration.json` | Where the profile is kept; `''` = no file. |
| `save_calibration` | bool | `true` | Save automatically when fully calibrated. |
| `i2c_bus` | int | `1` | I2C bus number (`/dev/i2c-N`). |
| `publish_rate` | float | `20.0` | Messages per second (Hz). |
| `frame_id` | string | `bno055_link` | Frame of the messages. |
| `mock_hardware` | bool | `false` | Run on simulated data without the device. |

## 📊 Published Topics
*   `~/imu` ([sensor_msgs/Imu](http://docs.ros.org/en/api/sensor_msgs/html/msg/Imu.html)): fused orientation (quaternion), angular velocity (rad/s) and acceleration in m/s² **including gravity** (REP-145: about +9.8 on z when level). A value the fusion mode does not provide has covariance[0] = -1.
*   `~/euler` ([geometry_msgs/Vector3](http://docs.ros.org/en/api/geometry_msgs/html/msg/Vector3.html)): Roll, Pitch, Yaw in degrees.
*   `~/status` ([std_msgs/String](http://docs.ros.org/en/api/std_msgs/html/msg/String.html)): Calibration status.

## 🛠 Services
*   `~/save_calibration` (`std_srvs/Trigger`): save the current calibration profile.
