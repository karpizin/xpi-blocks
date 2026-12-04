# MAX471: Voltage and Current Sensor

The **MAX471** module can measure both current (up to 3A) and voltage (up to 25V).
It is an analog sensor requiring an ADC (like ADS1115).

**Characteristics:**
*   **Current Output (AT):** 1V per Ampere (1V/A).
*   **Voltage Output (VT):** 1V per 5V Input (Ratio 1:5).

## ⚡ Wiring (via ADS1115)

| MAX471 Pin | Connection | Description |
| :--- | :--- | :--- |
| **RS+ / RS-** | Load Loop | Connect in series with load. |
| **GND** | GND | Common Ground. |
| **AT (Current)** | ADS1115 **A0** | Analog Current Output. |
| **VT (Voltage)** | ADS1115 **A1** | Analog Voltage Output. |

## 🚀 Usage

The module has no driver of its own: the ADS1115 node reads the voltages and the generic
`analog_sensor_interpreter_node` turns them into amperes and volts.

```bash
# 1. The ADC (publishes /ads1115_adc/voltage_ch0 ... ch3)
ros2 launch xpi_sensors ads1115.launch.py

# 2. The interpretation, channel by channel (JSON through the environment)
export XPI_SENSOR_CONFIGS='[
  {"channel": 0, "type": "max471", "sensitivity_mv_per_a": 1000, "offset_voltage": 0.0},
  {"channel": 1, "type": "voltage_divider", "ratio": 5.0}
]'
ros2 launch xpi_sensors analog_sensor_interpreter.launch.py
```

*   `max471`: current = (voltage − `offset_voltage`) / `sensitivity_mv_per_a`; the MAX471 module
    gives 1 V per A from 0 V.
*   `voltage_divider`: voltage × `ratio`; the module divides by 5 (25 V → 5 V).

### Verify Data
```bash
ros2 topic echo /analog_sensor_interpreter/current_ch0          # A (std_msgs/Float32)
ros2 topic echo /analog_sensor_interpreter/voltage_divider_ch1  # V (std_msgs/Float32)
```
Without hardware: `ros2 launch xpi_sensors ads1115.launch.py mock_hardware:=true`.

## 🧩 Underlying Driver
This block uses:
*   `xpi_sensors/ads1115_node` (Hardware Driver)
*   `xpi_sensors/analog_sensor_interpreter_node` (Logic)
