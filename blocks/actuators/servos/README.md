# PCA9685 PWM / Servo Driver

This block controls the PCA9685 16-channel 12-bit PWM driver. It is commonly used to control multiple servos or LEDs.

## 📦 Bill of Materials
*   Raspberry Pi
*   PCA9685 Module (I2C)
*   Servos (SG90, MG996R, etc.)
*   **External Power Supply** (5V/6V) for servos. **Do not power servos from the Pi!**

## 🔌 Wiring

| PCA9685 | Raspberry Pi | Note |
|Data | GPIO 2 (SDA) | Pin 3 |
| Clock | GPIO 3 (SCL) | Pin 5 |
| VCC | 3.3V (Pin 1) | Logic Power |
| GND | GND (Pin 6) | Common Ground |
| **V+ (Terminal)** | **External PSU +** | Power for Motors |
| **GND (Terminal)**| **External PSU -** | Power for Motors |

## 🚀 Quick Start
1. Enable I2C on Raspberry Pi (`sudo raspi-config` -> Interface Options -> I2C).
2. Install `i2c-tools` and check address:
   ```bash
   sudo apt install i2c-tools
   i2cdetect -y 1
   # You should see 40 (default) and 70 (All Call)
   ```
3. Run the node:
   ```bash
   ros2 launch xpi_actuators pca9685.launch.py
   ```

## 🕹️ Use Cases

### 1. Standard Servos (Default)
Most servos operate at **50Hz**. 
*   **Neutral (0°):** 0.075 duty cycle (1.5ms pulse).
*   **Min (-90°):** 0.050 duty cycle (1.0ms pulse).
*   **Max (+90°):** 0.100 duty cycle (2.0ms pulse).

### 2. ESC & Brushless Motors (Drone/Rover)
The PCA9685 can control Electronic Speed Controllers (ESCs) for BLDC motors.
*   **Frequency:** Set to 50Hz (standard) or up to 400Hz (high-speed ESCs).
*   **Arming Sequence:** Most ESCs require a "safety start" (sending 0% throttle for 2 seconds).
*   **Throttle Range:** 
    *   0% Throttle: 0.05 duty cycle.
    *   100% Throttle: 0.10 duty cycle.
*   **Always set `cmd_timeout` for an ESC channel.** Without it a channel keeps its last value
    when the commands stop (a crashed controller, a lost link), and the motor keeps running.
    With `cmd_timeout:=0.5 watched_channels:="[1]"` channel 1 goes off (no pulses: the ESC
    stops) after 0.5 s without a command; `failsafe_value:=0.075` sends neutral instead
    (bidirectional car ESCs). The sender must then repeat the command, e.g. at 10 Hz.

### 3. LED Port Expander (Dimming)
Use the PCA9685 to control the brightness of up to 16 LEDs.
*   **Frequency:** High frequency (e.g., 200Hz - 1000Hz) is recommended to avoid flickering.
*   **Resolution:** 12-bit (4096 steps) allows for very smooth fading.
*   **Duty Cycle:** 0.0 (Off) to 1.0 (Full Brightness).

## ⚙️ Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `i2c_bus` | int | `1` | I2C bus number (`/dev/i2c-N`). |
| `i2c_address` | int | `0x40` | Address of the PCA9685 (`0x40`-`0x7F`). |
| `frequency` | float | `50.0` | PWM frequency (Hz): 50 for servos and ESCs, higher for LEDs. |
| `hold_on_deactivate` | bool | `false` | Keep the pulses when the node is deactivated (servos hold their position); a watched channel still goes to its failsafe. |
| `mock_hardware` | bool | `false` | Run on simulated data without the device. |

## 📡 Interface
### Subscribers
*   `~/cmd` (`std_msgs/Float32MultiArray`):
    *   Send array of floats [0.0 ... 1.0] representing duty cycle.
    *   Index 0 = Channel 0, Index 15 = Channel 15.
    *   **Only the channels you send change.** A shorter array leaves the higher channels as
        they are, and `NaN` (`.nan` in YAML) leaves that channel as it is. `0.0` switches a
        channel off, so `[0, 0, 0.5]` also turns off channels 0 and 1.
    *   **Servo Control:** Standard servos expect 50Hz.
        *   0.05 (5%) ≈ 1ms pulse (-90°)
        *   0.075 (7.5%) ≈ 1.5ms pulse (0°)
        *   0.10 (10%) ≈ 2ms pulse (+90°)
        *   *Note:* These values vary by servo model!

### Command watchdog
*   `cmd_timeout` (float, default `0.0` = off): seconds without a command after which a channel
    goes to `failsafe_value`. Off by default because a servo is often set once and left there.
*   `watched_channels` (int list, default `[-1]` = every channel): the channels it applies to.
*   `failsafe_value` (float, default NaN = channel off): the duty on timeout.
*   It also applies on `deactivate`: with `hold_on_deactivate:=true` the servos hold, the watched
    channels still stop.

### Lifecycle
A lifecycle node: `configure` sets the frequency with **every channel off** (the chip keeps its
last pulses after the node exits, so a restart used to resume them), `deactivate` turns every
channel off (servos go limp, an ESC on a channel loses its signal) unless
`hold_on_deactivate:=true` keeps the pulses for an arm under load; `cleanup` and shutdown turn
them off in any case. A missing board now stops the node at start. `autostart` (default `true`).
Details: [Actuator Lifecycle](../../../docs/ACTUATOR_LIFECYCLE.md).

## ✅ Verification

### Move Servo (Channel 0) to center:
```bash
ros2 topic pub --once /pwm_driver/cmd std_msgs/msg/Float32MultiArray "{data: [0.075]}"
```

### Arm ESC (Channel 1):
```bash
ros2 launch xpi_actuators pca9685.launch.py cmd_timeout:=0.5 watched_channels:="[1]"
# Send 0% throttle on channel 1 at 10 Hz, channel 0 unchanged (stop sending: the ESC stops)
ros2 topic pub -r 10 /pwm_driver/cmd std_msgs/msg/Float32MultiArray "{data: [.nan, 0.05]}"
```

### Set LED (Channel 15) to 50% brightness:
```bash
ros2 topic pub --once /pwm_driver/cmd std_msgs/msg/Float32MultiArray "{data: [.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,.nan,0.5]}"
```
