# KY-013: NTC Thermistor Temperature Sensor

The **KY-013** is a simple analog temperature sensor module containing an NTC thermistor and a 10k resistor in a voltage divider configuration.

## ⚡ Wiring (via ADS1115)

| KY-013 Pin | Connection | Description |
| :--- | :--- | :--- |
| **S (Signal)** | ADS1115 **A0** | Analog Output. |
| **Middle** | 3.3V / 5V | VCC (Reference Voltage). |
| **- (Minus)** | GND | Ground. |

> **Note:** Pinout varies by manufacturer. Check if "S" connects to the thermistor or the resistor. The `analog_sensor_interpreter` assumes a standard divider.

## 🚀 Usage

The ADS1115 node reads the voltage, the generic `analog_sensor_interpreter_node` turns it into a
temperature (Beta equation of the NTC).

```bash
# 1. The ADC (publishes /ads1115_adc/voltage_ch0 ... ch3)
ros2 launch xpi_sensors ads1115.launch.py

# 2. The thermistor on channel 0
export XPI_SENSOR_CONFIGS='[{"channel": 0, "type": "thermistor", "R_ref": 10000, "B_const": 3950, "V_supply": 3.3}]'
ros2 launch xpi_sensors analog_sensor_interpreter.launch.py
```

*   `R_ref`: the fixed resistor of the divider and the NTC's resistance at `T_nominal`
    (298.15 K = 25 °C, the default); `B_const`: the NTC's B value (3950 on the KY-013);
    `V_supply`: the divider's supply.
*   The formula assumes the NTC between the supply and the ADC input and the fixed resistor
    from the input to ground (R_NTC = R_ref × (V_supply / V − 1)). If the reading falls when you
    warm the sensor, the divider is the other way round: swap the module's VCC and GND.

### Verify Data
```bash
ros2 topic echo /analog_sensor_interpreter/temperature_ch0
```
*Output: `sensor_msgs/Temperature` (Celsius).*

## 🧩 Underlying Driver
This block uses `xpi_sensors/analog_sensor_interpreter_node`.
