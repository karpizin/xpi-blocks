# HDC1080 Temperature & Humidity Sensor

The HDC1080 is a digital humidity sensor with integrated temperature sensor from Texas Instruments. It provides high measurement accuracy at very low power.

## 🔌 Wiring
| HDC1080 Pin | RPi Pin (Physical) | Description |
| :--- | :--- | :--- |
| **VCC** | 3.3V (Pin 1) | Power Supply (2.7V - 5.5V) |
| **GND** | GND (Pin 9) | Ground |
| **SDA** | I2C SDA (Pin 3) | I2C Data |
| **SCL** | I2C SCL (Pin 5) | I2C Clock |

**Default I2C Address:** `0x40`

## 🚀 Quick Start
```bash
ros2 run xpi_sensors hdc1080_node --ros-args -p i2c_address:=0x40
```

## 📡 Interface
### Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `~/temperature` | `sensor_msgs/Temperature` | Output | Temperature in Celsius. |
| `~/humidity` | `sensor_msgs/RelativeHumidity` | Output | Relative Humidity in %. |

### Parameters
*   `i2c_bus` (int, default: `1`): I2C bus number.
*   `i2c_address` (int, default: `0x40`): Device address.
*   `update_rate` (float, default: `1.0`): Polling frequency in Hz.
*   `frame_id` (string, default: `hdc1080_link`): Frame of both messages.
*   `mock_hardware` (bool, default: `false`): Simulated readings without the chip.

At start the node checks the chip's IDs (manufacturer 0x5449, device 0x1050): another chip at
0x40 (HTU21D, INA219, PCA9685) or none stops the node with an error instead of publishing.
Each reading triggers one conversion (temperature, then humidity, 14 bits) and reads the result
without writing the register pointer again: a pointer write would restart the conversion.
