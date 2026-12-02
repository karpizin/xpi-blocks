# MLX90640 Thermal Camera (32 × 24, I2C)

The **Melexis MLX90640** is a 32 × 24 pixel thermopile array: a cheap thermal camera that sees
people, pets, warm motors and hot spots from −40 to 300 °C. Two versions: **BAA** (110° × 75°
field of view) and **BAB** (55° × 35°, sharper at a distance). Boards: Adafruit 4407 / 4469,
Pimoroni, Waveshare, SparkFun, generic GY-MCU90640 (the I2C version).

For a finer image (80 × 62, up to 25 fps) see the [MI48 camera](../thermal_mi48/README.md).
Both nodes publish the same topics, so anything built on one works with the other.

## 🧠 How it works
*   The chip measures in two interleaved halves (a chessboard pattern, "subpages"); a full frame
    is two subpages. `refresh_rate` is the subpage rate.
*   Each pixel needs Melexis' compensation with calibration data read from the chip's EEPROM at
    start. The maths comes from `adafruit-circuitpython-mlx90640` and runs in pure Python: about
    **1–2 complete frames per second** on a Pi 4 or 5, whatever `refresh_rate` says. It runs in a
    background thread, so the node stays responsive.
*   Emissivity is applied per frame (the library alone fixes it at 0.95).

## 📦 Bill of Materials
*   Raspberry Pi
*   MLX90640 breakout (3.3 V; most boards have a regulator and accept 5 V)

## 🔌 Wiring

| MLX90640 board | Raspberry Pi |
|----------------|--------------|
| VIN | 3.3 V (Pin 1) |
| GND | GND (Pin 6) |
| SDA | GPIO 2 (Pin 3) |
| SCL | GPIO 3 (Pin 5) |

**Raise the I2C clock.** At the default 100 kHz one frame takes longer than the chip needs and
reads fail. The MLX90640 supports 1 MHz; in `/boot/firmware/config.txt`:
```ini
dtparam=i2c_arm=on,i2c_arm_baudrate=1000000
```
(400000 if other devices on the bus cannot do 1 MHz). Reboot afterwards.

## 🚀 Quick Start
```bash
ros2 launch xpi_sensors thermal_mlx90640.launch.py
ros2 run rqt_image_view rqt_image_view /thermal_mlx90640/image   # 32FC1: pick a colour map
```
Without the camera: `mock_hardware:=true` (a warm blob drifting through a 21 °C room).

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus. |
| `i2c_address` | int | `0x33` | |
| `refresh_rate` | float | `4.0` | Subpage rate in Hz: 0.5, 1, 2, 4, 8, 16, 32, 64. Lower = less noise; above 4 the Python maths cannot keep up anyway. |
| `emissivity` | float | `0.95` | Of the surfaces you look at: skin 0.98, painted or matt surfaces 0.9–0.95, bare metal much lower (reads too cold). |
| `flip_horizontal` | bool | `false` | Mirror the image. |
| `flip_vertical` | bool | `false` | Sensor mounted upside down. |
| `frame_id` | string | `thermal_camera_link` | |
| `mock_hardware` | bool | `false` | Simulated camera. |

## 📊 Topics
*   `~/image` (`sensor_msgs/Image`, `32FC1`, 32 × 24): temperature in °C per pixel, row 0 at the top.
*   `~/max_temperature`, `~/min_temperature` (`sensor_msgs/Temperature`): hottest and coldest pixel.
*   `~/hotspot` (`geometry_msgs/PointStamped`): column (x), row (y) and temperature (z) of the hottest pixel.

A heat alarm needs no code — the sensor alert parameters (docs/SENSOR_DIAGNOSTICS.md):
`-p alert_source:=max_temperature -p alert_above:=60.0 -p alert_hysteresis:=5.0`.

## ⚠️ Notes
*   After power-up the readings settle over a few minutes.
*   Glass and most plastics block long-wave infrared: no window in front of the sensor.
*   Untested on hardware so far.
