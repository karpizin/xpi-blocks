# LTR-390 UV and Ambient Light Sensor

The **LTR-390UV-01** (Lite-On) measures **UV-A** (280–430 nm, peak 315 nm) as a **UV index** and
visible light in **lux**, with up to 20-bit resolution. Unlike the [VEML6070](../uv_veml6070/README.md),
which only gives a UV risk level, it reports a calibrated UV index.

`ltr390_node` talks to the chip register by register (no extra library).

## 🧠 How the reading is made
The chip measures **either** UV **or** visible light at a time. With `mode: both` the node
alternates: every timer tick it publishes the finished measurement and starts the other one, so
each quantity updates at `publish_rate / 2`.

*   lux = 0.6 × counts / (gain × integration factor) × window factor (datasheet)
*   UV index = counts / (2300 × gain/18 × 2^bits / 2^20) × window factor (2300 counts per UVI at
    gain ×18 and 20 bit)

Higher `resolution` means more bits and a longer conversion (13 bit: 12.5 ms … 20 bit: 400 ms);
the publish period must be longer than one conversion.

## 📦 Bill of Materials
*   Raspberry Pi
*   LTR-390 module (Adafruit 4831, Waveshare UV sensor, or generic)

## 🔌 Wiring
| LTR-390 Pin | Raspberry Pi | Note |
|-------------|--------------|------|
| VIN | 3.3V (Pin 1) | Most boards also accept 5V. |
| GND | GND (Pin 6) | |
| SDA | GPIO 2 (Pin 3) | |
| SCL | GPIO 3 (Pin 5) | |
| INT | — | Not used. |

The I2C address is fixed at **0x53**; the node checks the part ID (0xB) at start.

## 🚀 Usage
```bash
ros2 launch xpi_sensors ltr390.launch.py
ros2 topic echo /ltr390/uv_index
ros2 topic echo /ltr390/illuminance
```
Without the sensor: `mock_hardware:=true` (daylight through a window, UV index around 3).

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number. |
| `publish_rate` | float | `4.0` | Hz. With `mode: both` each quantity at half. |
| `mode` | string | `both` | `both`, `uv` or `light`. |
| `gain` | int | `3` | 1, 3, 6, 9 or 18. Outdoors in sun use 1 or 3; ×18 for weak UV. |
| `resolution` | int | `18` | Bits: 13, 16, 17, 18, 19, 20 (18 bit = 100 ms per conversion). |
| `window_factor` | float | `1.0` | Compensation for a cover window: 1 / its transmission (e.g. `1.2` for 83 %). |
| `frame_id` | string | `ltr390_link` | Frame of the Illuminance messages. |
| `mock_hardware` | bool | `false` | Simulated readings. |

## 📊 Topics
*   `~/uv_index` (`std_msgs/Float32`): UV index (0 = none, 3 = moderate, 6 = high, 8+ = very high).
*   `~/uvs_raw` (`std_msgs/Int32`): UV counts of the last reading.
*   `~/illuminance` (`sensor_msgs/Illuminance`): visible light in lux.

## ⚠️ Notes
*   Ordinary glass blocks most UV: measure outdoors or behind UV-transparent material (quartz,
    some acrylics) and set `window_factor`.
*   At gain ×18 and 20 bit the UV channel saturates in direct sun (20-bit counts at 1 048 575);
    lower the gain outdoors.
