# VEML7700 High Accuracy Ambient Light Sensor

The **VEML7700** (Vishay) is a 16-bit ambient light sensor whose spectral response follows the
human eye, so it reads lux without an infrared correction. With the gain and integration time
switched automatically it covers about **0.004 lux to 120 000 lux** (moonlight to direct sun).

`veml7700_node` talks to the chip register by register (no extra library) and publishes lux.

## 🧠 How the reading is made
*   Counts × resolution = lux. The resolution is 0.0042 lux/count at gain ×2 and 800 ms
    integration, and scales with 1/gain and 1/time: the same light gives fewer counts at a low gain
    or a short integration.
*   **Auto range** (default): when the counts leave 100…10 000 the node moves one step along a
    ladder from (gain ×⅛, 25 ms) to (×2, 800 ms), drops that reading while the sensor settles and
    uses the next one. Integration times longer than the publish period are left out.
*   Above about 1000 lux the response is not linear; the node applies the correction polynomial
    from Vishay's application note.

## 📦 Bill of Materials
*   Raspberry Pi
*   VEML7700 module (Adafruit 4162, or a generic board with a 3.3 V regulator)

## 🔌 Wiring
| VEML7700 Pin | Raspberry Pi | Note |
|--------------|--------------|------|
| VIN | 3.3V (Pin 1) | Most boards also accept 5V. |
| GND | GND (Pin 6) | |
| SDA | GPIO 2 (Pin 3) | |
| SCL | GPIO 3 (Pin 5) | |

The I2C address is fixed at **0x10**: one sensor per bus (use an I2C multiplexer for more).
Check with `i2cdetect -y 1`.

## 🚀 Usage
```bash
ros2 launch xpi_sensors veml7700.launch.py
ros2 topic echo /veml7700/illuminance
```
Without the sensor: `ros2 launch xpi_sensors veml7700.launch.py mock_hardware:=true`
(a slowly drifting room light level).

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number. |
| `publish_rate` | float | `1.0` | Hz. Also limits the longest integration time auto range uses. |
| `auto_range` | bool | `true` | Follow the light level with gain and integration time. |
| `gain` | float | `0.25` | Fixed gain without auto range: `0.125`, `0.25`, `1`, `2`. |
| `integration_time_ms` | int | `100` | Fixed integration time without auto range: 25, 50, 100, 200, 400, 800 (not longer than the publish period). |
| `frame_id` | string | `veml7700_link` | Frame of the Illuminance messages. |
| `mock_hardware` | bool | `false` | Simulated readings. |

## 📊 Topics
*   `~/illuminance` (`sensor_msgs/Illuminance`): ambient light in lux.
*   `~/white` (`sensor_msgs/Illuminance`): the white channel (wide spectrum, scaled like lux; not
    photopic, useful to tell sunlight from LED light by the ratio).
*   `~/als_raw` (`std_msgs/Int32`): ALS counts of the last reading.

## ⚠️ Notes
*   A reading after a range change is skipped, so the first value can take two periods.
*   Behind a cover window the reading drops by the window's transmission; scale it downstream.
