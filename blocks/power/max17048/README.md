# MAX17048: LiPo Battery Fuel Gauge

The **MAX17048** is a compact, low-power I2C fuel gauge for single-cell Li-ion/LiPo batteries. It provides much more accurate data than simple voltage monitoring.

**Key Features:**
*   **VCELL:** Battery voltage measurement.
*   **SOC (State of Charge):** Accurate percentage (0-100%).
*   **CRATE:** charge / discharge rate in %/h, from which the node estimates the time left.
*   **Alert:** the chip itself watches for a low state of charge (and optionally low or high
    voltage) and latches an alert, also while the Pi is busy.

## ⚡ Wiring (I2C)

| MAX17048 Pin | Raspberry Pi Pin | Description |
| :--- | :--- | :--- |
| **VCC** | 3.3V (Pin 1) | Power. |
| **GND** | GND (Pin 6) | Ground. |
| **SDA** | GPIO 2 (Pin 3) | I2C Data. |
| **SCL** | GPIO 3 (Pin 5) | I2C Clock. |

## 📦 Bill of Materials
*   1x MAX17048 Module (Adafruit or generic).
*   1x Single Cell LiPo Battery.

## 🚀 Usage

### 1. Launch the Node
```bash
ros2 launch xpi_sensors max17048.launch.py
```

### 2. Verify Data
```bash
ros2 topic echo /max17048/battery_state
ros2 topic echo /max17048/time_to_empty
```

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | |
| `i2c_address` | int | `0x36` | Fixed on the chip. |
| `polling_rate` | float | `1.0` | Hz. |
| `low_soc_alert` | int | `10` | %, 1..32: the chip's state-of-charge alert threshold. |
| `voltage_alert_min` | float | `0.0` | V; the chip also alerts below this (0 = off), e.g. 3.4. |
| `voltage_alert_max` | float | `5.1` | V; alert above this (5.1 = off). |
| `rate_smoothing` | float | `0.2` | Weight of a new charge-rate sample (0..1); lower = calmer time estimates. |
| `frame_id` | string | `battery_link` | |
| `location` | string | `main_battery` | `BatteryState.location`. |
| `mock_hardware` | bool | `false` | Simulated cell discharging at 12 %/h from 60 %. |

## 🧩 Topics Interface

### Publishers
*   `~/battery_state` (`sensor_msgs/msg/BatteryState`)
    *   `voltage`, `cell_voltage`: cell voltage (V).
    *   `percentage`: state of charge (0.0 to 1.0).
    *   `power_supply_status`: charging / discharging / not charging / full, from the charge rate.
    *   `current`, `charge`, `capacity`: NaN — the MAX17048 has no current sense resistor.
*   `~/charge_rate` (`std_msgs/Float32`): %/h, positive while charging (smoothed).
*   `~/time_to_empty` (`std_msgs/Float32`): seconds until empty at the current rate; NaN unless discharging.
*   `~/time_to_full` (`std_msgs/Float32`): seconds until full; NaN unless charging.
*   `~/low_battery` (`std_msgs/Bool`, latched, on change): the chip's alert — state of charge
    below `low_soc_alert` or voltage below `voltage_alert_min`. It clears once the cell is charged
    2 % above the threshold.

The estimates follow the *current* rate: under a changing load they move, and right after start
the chip needs a few minutes before CRATE is meaningful.

A shutdown on low battery, for example, is a subscriber to `~/low_battery`; to stop the robot,
use it as a [cmd_vel mux](../../actuators/cmd_vel_mux/README.md) safety input:
`-p safety_inputs:="['battery:/max17048/low_battery:5.0']"`.

The ALRT pin of the chip follows the same alert (active low) if you want to wake the Pi with it.
