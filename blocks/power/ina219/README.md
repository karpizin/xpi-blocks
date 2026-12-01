# INA219: High Side DC Current and Voltage Sensor

The **INA219** is an I2C zerø-drift, bidirectional current/power monitor. It can measure:
1.  **Bus Voltage:** Voltage of your battery/supply (up to 26V).
2.  **Shunt Voltage:** Voltage drop across the shunt resistor.
3.  **Current:** Amps flowing through the load.
4.  **Power:** Power consumption in mW.

**Robotics Use Case:**
*   Monitor battery level (V).
*   Detect stalled motors (High Current).
*   Calculate total energy consumption.

## ⚡ Wiring (I2C)

| INA219 Pin | Raspberry Pi Pin | Description          |
| :---       | :---             | :---                 |
| **VCC**    | 3.3V (Pin 1)     | Power (3.3V)         |
| **GND**    | GND (Pin 6)      | Ground               |
| **SDA**    | GPIO 2 (Pin 3)   | I2C Data             |
| **SCL**    | GPIO 3 (Pin 5)   | I2C Clock            |
| **Vin+**   | Battery (+)      | Input voltage        |
| **Vin-**   | Load (+)         | To Motor/Robot       |

## 📦 Bill of Materials
*   1x INA219 Module (Usually has a 0.1 Ohm shunt)
*   4x Jumper Wires

## 🚀 Usage

### 1. Launch the Node
```bash
ros2 launch xpi_sensors ina219.launch.py
```

For a 3S 2200 mAh LiPo:
```bash
ros2 launch xpi_sensors ina219.launch.py chemistry:=lipo cell_count:=3 capacity_ah:=2.2
```

### 2. Verify Data
```bash
ros2 topic echo /ina219/battery_state
ros2 topic echo /ina219/energy
```

## ⚙️ ROS2 Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number. |
| `i2c_address` | int | `0x40` | Default address (0x40 - 0x4F configurable). |
| `polling_rate` | float | `10.0` | Hz. |
| `shunt_ohms` | float | `0.1` | Value of shunt resistor (default modules use 0.1). |
| `max_amps` | float | `3.2` | Largest expected current. With `shunt_ohms` it sets the PGA range and the calibration register; `max_amps × shunt_ohms` must be ≤ 320 mV (e.g. 0.01 Ω for up to 32 A). |
| `chemistry` | string | `lipo` | `lipo` (also Li-ion), `lifepo4`, `nimh`, `lead_acid`: picks the voltage → charge table. |
| `cell_count` | int | `0` | Cells in series. 0 = guessed from the voltage at start; set it, since a nearly empty 4S reads like a full 3S. |
| `capacity_ah` | float | `0.0` | Battery capacity. Set it for coulomb counting; 0 = state of charge from the voltage only. |
| `initial_soc` | float | `-1.0` | State of charge at start, 0..1. -1 = estimate from the voltage (correct only if the battery is resting). |
| `invert_current` | bool | `false` | The shunt is wired the other way round (charging reads as discharging). |
| `frame_id` | string | `ina219_link` | |
| `location` | string | `main_battery` | `BatteryState.location`. |
| `mock_hardware` | bool | `false` | Simulated 3S pack discharging at about 1.5 A. |

## 🧩 Topics and services

### Publishers
*   `~/battery_state` (`sensor_msgs/msg/BatteryState`)
    *   `voltage` (V), `current` (A, negative = discharging), `power_supply_status` (charging / discharging / not charging / full).
    *   `percentage`: state of charge 0..1 (see below).
    *   `charge`, `capacity`, `design_capacity`: Ah; NaN when `capacity_ah` is not set.
    *   `cell_voltage`: one NaN per cell (the INA219 sees only the pack).
*   `~/power` (`std_msgs/Float32`): W.
*   `~/energy` (`std_msgs/Float64`): Wh drawn from the battery since start (charging subtracts).
*   `~/consumed_charge` (`std_msgs/Float64`): Ah drawn since start.

### Services
*   `~/reset_energy` (`std_srvs/Trigger`): zero `~/energy` and `~/consumed_charge`.
*   `~/set_full` (`std_srvs/Trigger`): state of charge to 100 % (after a charge off the robot).

## 🔋 State of charge

*   **With `capacity_ah`:** coulomb counting — the current is integrated over time, starting from
    `initial_soc` or the resting voltage. When a charger finishes (voltage at the full level,
    current tapered below C/20) it resets to 100 %. Accurate to a few per cent per cycle; the
    error grows over many cycles without a full charge, so `~/set_full` helps.
*   **Without:** read from the voltage via a per-chemistry table, smoothed. Under load the voltage
    sags, so it reads low while the motors run, and LiFePO4 is nearly flat from 20 to 90 %.

A low-battery warning needs no code: the alert parameters of every sensor node
(docs/SENSOR_DIAGNOSTICS.md) work here, for example
`-p alert_source:=battery_state.percentage -p alert_below:=0.2 -p alert_hysteresis:=0.05`.
