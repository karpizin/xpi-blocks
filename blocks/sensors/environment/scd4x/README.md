# Environment: SCD40 / SCD41 CO2 Sensor (I2C)

The SCD4x series from Sensirion are high-quality, true CO2 sensors based on the photoacoustic sensing principle. They provide accurate measurement of CO2 concentration, temperature, and humidity.

## 📌 Features
*   **True CO2 Sensing:** NDIR-equivalent accuracy in a tiny form factor.
*   **Range:** 400 – 2000 ppm (SCD40) / 400 – 5000 ppm (SCD41).
*   **Output:** CO2 (ppm), Temperature (°C), and Relative Humidity (%).
*   **Interface:** I2C (Address 0x62).
*   **Modes:** periodic (every 5 s, ~15 mA), low power (every 30 s, ~3 mA), single shot (SCD41 only, idle in between).
*   **Calibration:** automatic self-calibration on/off, forced recalibration to a known CO2 level.
*   **Compensation:** altitude, or live ambient pressure from a barometer topic.

## 🔌 Wiring Diagram

| SCD4x Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VCC | 3.3V or 5V | Red | 2.4V - 5.5V supported |
| GND | GND | Black | |
| SCL | SCL (GPIO 3) | Yellow | |
| SDA | SDA (GPIO 2) | Blue | |

## 🚀 Quick Start

1.  **Enable I2C:** Use `raspi-config` to enable the I2C interface.
2.  **Run the Node:**
    ```bash
    ros2 launch xpi_sensors scd4x.launch.py
    ```
3.  **Monitor Data:**
    ```bash
    ros2 topic echo /scd4x/co2
    ros2 topic echo /scd4x/temperature
    ```

## 📊 Topics
*   `~/co2` ([std_msgs/Int32](http://docs.ros.org/en/api/std_msgs/html/msg/Int32.html)): CO2 concentration in ppm.
*   `~/temperature` ([sensor_msgs/Temperature](http://docs.ros.org/en/api/sensor_msgs/html/msg/Temperature.html)): Ambient temperature.
*   `~/humidity` ([sensor_msgs/RelativeHumidity](http://docs.ros.org/en/api/sensor_msgs/html/msg/RelativeHumidity.html)): Relative humidity (0.0 to 1.0).
*   `~/calibrate` (subscribed, std_msgs/Int32): forced recalibration to this many ppm (400..2000).

A new sample is published only when the sensor has one (the node asks `get_data_ready_status`),
so `publish_rate` above the mode's rate just polls more often.

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus. |
| `i2c_address` | int | `0x62` | Fixed on the SCD4x. |
| `measurement_mode` | string | `periodic` | `periodic` (5 s), `low_power` (30 s) or `single_shot` (SCD41 only). |
| `publish_rate` | float | `0.2` | Hz. In `single_shot` the measurement rate, at most 0.2. |
| `automatic_self_calibration` | bool | `true` | ASC: assumes the sensor sees fresh air (~420 ppm) at least once a week. Turn it off in rooms that never get aired, or in greenhouses. |
| `altitude` | float | `0.0` | Metres above sea level (0..3000), for pressure compensation. |
| `ambient_pressure` | float | `0.0` | Pa, set once at start; overrides `altitude`. |
| `pressure_topic` | string | `''` | `sensor_msgs/FluidPressure` (e.g. `/bme280/pressure`) for live compensation. |
| `frame_id` | string | `scd4x_link` | |
| `mock_hardware` | bool | `false` | Simulated sensor. |

## 🎯 Forced recalibration

Put the sensor where you know the CO2 level — outdoors, about 420 ppm — let it measure for at
least 3 minutes in that mode, then:

```bash
ros2 topic pub --once /scd4x/calibrate std_msgs/msg/Int32 "{data: 420}"
```

The node stops the measurement, sends the target, logs the correction and resumes. The sensor
refuses (logged as an error) if it has not measured long enough.

## 🔋 Low power

`measurement_mode:=low_power` takes a sample every 30 s at about a fifth of the current; the
diagnostics then expect data every 90 s instead of calling the node stale. `single_shot` on an
SCD41 at `publish_rate:=0.0167` (once a minute) uses even less.
