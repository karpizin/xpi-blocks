# BMV080 Particulate Matter Sensor (DFRobot Gravity)

The **Bosch BMV080** is the smallest particulate matter sensor on the market (4.4 × 3 × 3 mm):
a laser measures PM1, PM2.5 and PM10 directly in open air, with **no fan and no air duct**, so it
is silent and needs no maintenance. Compare the [PMS5003](../../pms5003/README.md), which pulls
air through a fan.

## ⚠️ Which board
Bosch supports the BMV080 only through a **closed, pre-compiled SDK**; the chip has no public
register map. This block therefore supports the **DFRobot Gravity BMV080 module (SEN0662)**: an
ESP32 on that board runs Bosch's SDK and exposes the results as simple registers over I2C or UART.

Bare BMV080 breakouts (SparkFun, DFRobot Fermion **SEN0663**) are **not** supported:
they need the Bosch SDK on the host.

## 📦 Bill of Materials
*   Raspberry Pi
*   DFRobot Gravity BMV080 PM2.5 sensor, SKU **SEN0662**

## 🔌 Wiring
**I2C** (DIP switch on the module set to I2C; address 0x57 with A0 = A1 = 1):

| Module | Raspberry Pi |
|--------|--------------|
| VCC | 3.3V or 5V |
| GND | GND |
| SDA | GPIO 2 (Pin 3) |
| SCL | GPIO 3 (Pin 5) |

**UART** (DIP switch set to UART; Modbus RTU, 9600 8N1, slave 0x57): module TX → GPIO 15 (RXD),
module RX → GPIO 14 (TXD), `interface:=uart serial_port:=/dev/ttyAMA0`.

Keep the sensor's optical window uncovered and facing open air; anything within a few centimetres
in front of it is reported as an obstruction.

## 🚀 Usage
```bash
ros2 launch xpi_sensors bmv080.launch.py
ros2 topic echo /bmv080/pm2_5
```
Without the sensor: `mock_hardware:=true`.

## ⚙️ Parameters
| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `interface` | string | `i2c` | `i2c` or `uart`. |
| `i2c_bus` | int | `1` | I2C bus number. |
| `i2c_address` | int | `0x57` | Set by the module's A0/A1 switches (both on: 0x57). |
| `serial_port` | string | `/dev/ttyAMA0` | UART only. |
| `baudrate` | int | `9600` | UART only. |
| `modbus_address` | int | `0x57` | UART only. |
| `mode` | string | `continuous` | `continuous` or `duty_cycle` (measures every `duty_period` s, saves power). |
| `algorithm` | string | `balanced` | `fast`, `balanced` or `high_precision` (Bosch's trade-off of response time vs. noise). |
| `integration_time` | float | `10.0` | s, averaging window of one result. |
| `duty_period` | int | `30` | s, duty_cycle mode; at least `integration_time` + 2. |
| `obstruction_detection` | bool | `true` | Report a blocked optical path. |
| `vibration_filtering` | bool | `true` | Suppress readings disturbed by vibration (robots, fans). |
| `publish_rate` | float | `1.0` | Hz, how often the node polls; each sample is published once. |
| `mock_hardware` | bool | `false` | Simulated readings. |

## 📊 Topics
*   `~/pm1_0`, `~/pm2_5`, `~/pm10` (`std_msgs/Float32`): mass concentration, µg/m³.
    Not published while the sensor is obstructed or reports an invalid value.
*   `~/obstructed` (`std_msgs/Bool`): the optical path is blocked.
*   `~/out_of_range` (`std_msgs/Bool`): the value is outside the reliable range.

## ⚠️ Notes
*   The driver follows DFRobot's register map version 4 (`DFRobot_BMV080_Gravity`, MIT); with a
    different firmware version the node starts with a warning.
*   Untested on hardware so far.
