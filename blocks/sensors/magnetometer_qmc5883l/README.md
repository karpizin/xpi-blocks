# QMC5883L: 3-Axis Digital Compass

The **QMC5883L** is a 3-axis magnetometer: with a calibration for the robot it carries, it gives
the robot's heading relative to magnetic (or, with the declination, true) north.

> Many cheap "GY-271" boards sold as HMC5883L or QMC5883L now carry a QMC5883P (address 0x2C)
> with different registers. Check with `i2cdetect -y 1`: this node is for 0x0D.

## ⚡ Wiring (I2C)

| QMC5883L Pin | Raspberry Pi Pin | Description |
| :--- | :--- | :--- |
| **VCC** | 3.3V | Power. |
| **GND** | GND | Ground. |
| **SDA** | GPIO 2 (Pin 3) | I2C Data. |
| **SCL** | GPIO 3 (Pin 5) | I2C Clock. |

Mount it level, as far from motors, batteries and steel as the robot allows (a mast helps), with
its x arrow pointing forward.

## 🚀 Usage

```bash
ros2 launch xpi_sensors magnetometer.launch.py declination_deg:=7.5
ros2 topic echo /magnetometer/heading
```
*Output: degrees clockwise from north (0 = north, 90 = east) of the sensor's x axis.*
Without the sensor: `mock_hardware:=true` (a robot turning in a field with a hard-iron offset).

## 🧭 Calibration (do it once, on the robot)
Steel, motors, batteries and wires add their own field: without calibration the heading can be
off by tens of degrees and jumps unevenly while turning.

1.  Mount the sensor where it will stay, start the robot as it drives (motors powered).
2.  Start the calibration and **turn the robot through a full circle, twice, slowly**, within
    `mag_calibration_time` (30 s):
    ```bash
    ros2 service call /magnetometer/calibrate_mag std_srvs/srv/Trigger
    ```
3.  The node fits the hard-iron offset and the soft-iron scale per axis, logs them, uses them at
    once and saves them to `calibration_file`; every later start loads them.

A robot that only turns on the floor cannot calibrate the vertical axis: it stays uncorrected,
which is fine for a level heading. Tilt it through all directions as well if it can be (a drone,
a hand-held device). Recalibrate after moving the sensor or adding steel or motors nearby.

**Declination:** the angle between magnetic and true north where you are (e.g. from the NOAA
calculator), east positive. With it, `~/heading` is relative to true north.

## ⚙️ ROS2 Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number. |
| `i2c_address` | int | `0x0D` | |
| `polling_rate` | float | `10.0` | Hz. |
| `declination_deg` | float | `0.0` | Magnetic declination, degrees, east positive. |
| `heading_offset_deg` | float | `0.0` | Added to the heading: the sensor's x axis is not the robot's forward. |
| `frame_id` | string | `mag_link` | |
| `calibration_file` | string | `~/.config/xpi/qmc5883l_mag_calibration.json` | Where the calibration is kept; `''` = no file. |
| `mag_calibration_time` | float | `30.0` | s of turning during a calibration. |
| `mock_hardware` | bool | `false` | Simulated sensor. |

## 🧩 Topics Interface

### Publishers
*   `~/magnetic_field` (`sensor_msgs/msg/MagneticField`) - calibrated field in Tesla.
*   `~/heading` (`std_msgs/msg/Float32`) - heading in degrees (0-360), clockwise from north.

### Services
*   `~/calibrate_mag` (`std_srvs/srv/Trigger`) - start a calibration (turn the robot around).
