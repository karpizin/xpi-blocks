# STCC4 CO2 Sensor

The **Sensirion STCC4** is a CO2 sensor only 4 × 3 × 1.2 mm in size. It measures the thermal
conductivity of the air, not infrared absorption like the [SCD40/41](../scd4x/README.md): it is
much smaller, cheaper and lower-power, and a bit less accurate (±(100 ppm + 10 %) at
400–5000 ppm). Breakout boards: Adafruit STCC4 + SHT41, SparkFun SEN-31536 (STCC4 + SHT40),
DFRobot Gravity SEN0678.

`stcc4_node` talks to the chip directly over I2C (no extra library).

## 🧠 How it works
*   In continuous mode the sensor takes **one sample per second**; the node reads the latest one.
*   CO2 depends on air temperature, humidity and pressure. Boards with an **SHT4x wired to the
    STCC4's own controller bus** let the STCC4 read it and compensate by itself, and the node
    publishes that SHT4x's temperature and humidity.
*   On a bare STCC4, give it ambient values: `temperature_topic` + `humidity_topic` (both needed),
    otherwise it assumes 25 °C / 50 %RH.
*   Pressure: `ambient_pressure` (Pa, sent once) or `pressure_topic` (e.g. `/bme280/pressure`).
    At altitude this matters: 1000 m is about 90 000 Pa.

## 📦 Bill of Materials
*   Raspberry Pi
*   STCC4 breakout (preferably one with an SHT4x next to it)

## 🔌 Wiring
| STCC4 board | Raspberry Pi | Note |
|-------------|--------------|------|
| VIN / 3V3 | 3.3V (Pin 1) | 2.7–5.5 V. |
| GND | GND (Pin 6) | |
| SDA | GPIO 2 (Pin 3) | |
| SCL | GPIO 3 (Pin 5) | |
| ADDR | — | Low: **0x64** (default), high: 0x65. |

## 🚀 Usage
```bash
ros2 launch xpi_sensors stcc4.launch.py
ros2 topic echo /stcc4/co2
```
Without the sensor: `mock_hardware:=true` (an occupied room, 500–1100 ppm).

Forced recalibration (the sensor sits for at least 3 minutes in air of known CO2, e.g. outdoors
at about 420 ppm):
```bash
ros2 topic pub --once /stcc4/calibrate std_msgs/msg/Int32 "{data: 420}"
```

To show the value through the [MCP server](../../../llm/mcp_server/README.md), start it with
`co2_topic:=/stcc4/co2`.

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number. |
| `i2c_address` | int | `0x64` | `0x65` with ADDR high. |
| `publish_rate` | float | `1.0` | Hz, at most 1 (the sensor's sampling rate). |
| `ambient_pressure` | float | `101300.0` | Pa, sent at start. |
| `pressure_topic` | string | `''` | `sensor_msgs/FluidPressure` for live pressure compensation. |
| `temperature_topic` | string | `''` | `sensor_msgs/Temperature` (bare STCC4 only). |
| `humidity_topic` | string | `''` | `sensor_msgs/RelativeHumidity`, 0..1 (bare STCC4 only). |
| `frame_id` | string | `stcc4_link` | Frame of Temperature / RelativeHumidity. |
| `mock_hardware` | bool | `false` | Simulated readings. |

## 📊 Topics
*   `~/co2` (`std_msgs/Int32`): CO2 in ppm.
*   `~/temperature` (`sensor_msgs/Temperature`), `~/humidity` (`sensor_msgs/RelativeHumidity`, 0..1).
*   `~/calibrate` (subscribed, `std_msgs/Int32`): forced recalibration to this ppm (400–5000);
    measurement pauses for about 2.5 s.

## ⚠️ Notes
*   After more than 3 hours without measuring, Sensirion recommends a 22 s "conditioning" run;
    the first minutes after power-up can read high.
*   The built-in automatic self-calibration assumes the sensor sees fresh air (about 420 ppm)
    regularly; in a room that is never aired use forced recalibration instead.
