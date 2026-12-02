# Waveshare 80×62 Thermal Camera (MI48)

A long-wave infrared camera with **80 × 62 pixels**, much finer than the 32 × 24 of an
[MLX90640](../thermal_mlx90640/README.md).
It combines microbolometer and thermopile pixels, needs no shutter (no clicking, no image freeze)
and measures −20 to 400 °C at up to 25 frames per second. Inside: Meridian Innovation's MI48
image processor and a SenXor array.

Supported: **Thermal Camera HAT** and **Thermal-90 Camera HAT** (45° / 90° field of view), and
the **Thermal-44 / Thermal-90 Camera Module** (same signals on a 10-pin connector).
The USB versions use a different protocol and are not covered.

## 🧠 How it works
*   I2C (address 0x40) configures the camera; SPI carries the frames (5040 16-bit words: a header
    and 4960 pixels in 0.1 K).
*   DATA_READY (GPIO 24 on the HAT) goes high when a frame is buffered; the node polls it and
    reads the frame. Each frame's CRC is checked; broken frames are dropped.
*   Emissivity, a temperature offset and the chip's temporal and median filters are set at start.

## 📦 Bill of Materials
*   Raspberry Pi
*   Waveshare Thermal Camera HAT / Thermal-90 Camera HAT, or a Thermal-44/90 Camera Module

## 🔌 Wiring
The HAT plugs onto the 40-pin header. For the module:

| Camera | Raspberry Pi |
|--------|--------------|
| 5V / GND | 5V / GND |
| SDA / SCL | GPIO 2 / GPIO 3 |
| MOSI / MISO / CLK | GPIO 10 / GPIO 9 / GPIO 11 |
| SS | GPIO 7 (CE1) |
| nRESET | GPIO 23 |
| D_READY | GPIO 24 |

Enable I2C and SPI (`raspi-config` → Interface Options). On a **Raspberry Pi 5**, Waveshare
uses `dtoverlay=spi0-0cs` (no hardware chip select): then start with `cs_gpio:=7` and the node
drives SS itself.

## 🚀 Usage
```bash
ros2 launch xpi_sensors thermal_mi48.launch.py
ros2 run rqt_image_view rqt_image_view /thermal_mi48/image
ros2 topic echo /thermal_mi48/hotspot
```
Without the camera: `mock_hardware:=true` (a warm blob moving across a 22 °C room).

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus. |
| `i2c_address` | int | `0x40` | `0x41` with the ADDR resistor moved. |
| `spi_bus` / `spi_device` | int | `0` / `1` | `/dev/spidev0.1` (CE1 = GPIO 7). |
| `spi_speed_hz` | int | `15000000` | SPI clock. |
| `cs_gpio` | int | `-1` | ≥ 0: drive chip select as a GPIO (Pi 5 with `spi0-0cs`). |
| `data_ready_gpio` | int | `24` | `-1`: poll the camera's STATUS register over I2C instead. |
| `reset_gpio` | int | `23` | Reset the camera at start; `-1` to skip. |
| `fps` | float | `12.5` | Frames per second, up to 25. |
| `emissivity` | float | `0.95` | Of the measured surface (skin about 0.98, bare metal much lower). |
| `offset` | float | `0.0` | K added to every pixel, −6.4 … +6.35. |
| `temporal_filter` | bool | `false` | Chip's temporal noise filter (smoother, slower). |
| `median_filter` | bool | `false` | Chip's 3×3 median filter. |
| `check_crc` | bool | `true` | Drop frames whose CRC does not match. |
| `frame_id` | string | `thermal_camera_link` | |
| `mock_hardware` | bool | `false` | Simulated frames. |

## 📊 Topics
*   `~/image` (`sensor_msgs/Image`, `32FC1`): 80 × 62 temperatures in °C, row by row.
*   `~/max_temperature`, `~/min_temperature` (`sensor_msgs/Temperature`): hottest / coldest pixel.
*   `~/hotspot` (`geometry_msgs/PointStamped`): x = column, y = row of the hottest pixel,
    z = its temperature in °C. Good enough to turn a robot towards a person or a heat source.

## ⚠️ Notes
*   Accuracy is about ±2 °C (10–70 °C ambient): fine for finding people, animals and overheating
    parts, not for medical measurements.
*   The MI48 datasheet does not say in which byte order the CRC covers the pixels; the node accepts
    either. If every frame is dropped on your camera, set `check_crc:=false` and report it.
*   Untested on hardware so far.
