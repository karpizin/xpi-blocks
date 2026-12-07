# Direct GPIO Servo

This block allows you to control a single servo motor directly from a Raspberry Pi GPIO pin, without needing an external driver board (like PCA9685).

It uses software PWM (gpiozero `Servo` on lgpio, `direct_servo_node`), which is perfect for non-critical applications like moving a camera mount, a latch, or a flag.

## 📦 Bill of Materials
*   Raspberry Pi
*   Servo Motor (SG90, MG996R, etc.)
*   Jumper Wires

## 🔌 Wiring
Connect the Servo directly to the Pi headers:

*   **VCC (Red)** <-> **5V** (Pin 2 or 4) *Note: Ensure your servo can handle 5V and doesn't draw too much current for the Pi's rail.*
*   **GND (Brown/Black)** <-> **GND** (Pin 6, 9, 14, etc.)
*   **Signal (Orange/Yellow)** <-> **Any GPIO Pin** (e.g., GPIO 18)

*Warning: For large servos (like MG996R) or under heavy load, POWER THE SERVO EXTERNALLY. The Pi's 5V rail has limited current.*

## 🚀 Quick Start
1.  **Build the workspace** (not needed in the Docker image):
    ```bash
    colcon build --packages-select xpi_actuators
    source install/setup.bash
    ```
2.  **Launch the driver:**
    ```bash
    ros2 launch xpi_actuators direct_servo.launch.py pin:=18
    ```

3.  **Move the servo:**
    ```bash
    # Center
    ros2 topic pub --once /direct_servo/cmd std_msgs/msg/Float32 "data: 0.0"
    
    # Max Left/CCW
    ros2 topic pub --once /direct_servo/cmd std_msgs/msg/Float32 "data: -1.0"
    
    # Max Right/CW
    ros2 topic pub --once /direct_servo/cmd std_msgs/msg/Float32 "data: 1.0"
    ```

## 📡 Interface
### Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `~/cmd` | `std_msgs/Float32` | Input | Target position. Range: `[-1.0, 1.0]` (clamped); `NaN` stops the pulses (servo limp). |

### Parameters
*   `pin` (int, default: `18`): GPIO pin connected to signal.
*   `min_pulse` (float, default: `0.001`): Min pulse width (1ms).
*   `max_pulse` (float, default: `0.002`): Max pulse width (2ms).
*   `initial_value` (float, default: `0.0`): Startup position.
*   `mock_hardware` (bool, default: `false`): simulated GPIO.
*   `cmd_timeout` (float, default: `0.0` = off): seconds without a command before the servo goes
    to `failsafe_value`. Set it when the pin drives an ESC or a continuous-rotation servo.
*   `failsafe_value` (float, default: `NaN`): position on timeout; `NaN` releases the servo (no
    pulses: most ESCs stop). For an ESC that needs a neutral pulse, e.g. `0.0`.

### Command watchdog
```bash
ros2 launch xpi_actuators direct_servo.launch.py pin:=18 cmd_timeout:=0.5 failsafe_value:=0.0
```
The watchdog starts with the first command and does nothing while the servo already is at the
failsafe state. On `deactivate` a watched servo goes to the failsafe state even with
`hold_on_deactivate:=true`.

### Lifecycle
A lifecycle node: `configure` claims the pin without pulses (the servo does not jump),
`activate` moves it to `initial_value`, `deactivate` releases it (limp) unless
`hold_on_deactivate:=true`. `autostart` (default `true`). Details: [Actuator Lifecycle](../../../../docs/ACTUATOR_LIFECYCLE.md).

## ⚠️ Troubleshooting
*   **Jitter:** The servo twitches or shakes.
    *   *Cause:* Software PWM on Linux is not real-time. System load affects timing.
    *   *Fix:* switch to the [PCA9685 Hardware Driver](../README.md), which makes the pulses in hardware.
