# WS2812B (NeoPixel) Driver with Effects Library

This node controls addressable RGB LED strips (WS2812B, SK6812, etc.) and includes a built-in library of **123 lighting effects** (Blink, Rainbow, Scanner, Fire, Matrix, 2D matrix effects, audio-reactive, etc.).

## 📦 Bill of Materials
*   Raspberry Pi
*   WS2812B LED Strip (NeoPixel) or Ring/Matrix.
*   **External 5V Power Supply** (Recommended for >8 LEDs).
*   Level Shifter (3.3V to 5V) or Diode trick (Optional but recommended).

## 🔌 Wiring
**GPIO 18 (PWM0)** is the standard pin for `rpi_ws281x`.

*   **VCC (5V)** <-> **External 5V+**
*   **GND** <-> **External GND** AND **Pi GND** (Common Ground is critical!)
*   **DIN (Data)** <-> **Pi GPIO 18** (Pin 12)

*Warning: Do not power long strips directly from the Pi's 5V pin. Each LED can draw 60mA. 30 LEDs = 1.8A!*

## 🚀 Quick Start
1.  **Install dependencies:**
    The `rpi_ws281x` library requires root privileges to access PWM.
    ```bash
    pip3 install rpi_ws281x
    ```
    *Note: The ROS2 node needs to run as root or with specific capabilities to access `/dev/mem`.*

2.  **Launch the driver:**
    ```bash
    # Must use sudo for hardware PWM access on RPi
    sudo -E env PATH=$PATH ros2 launch xpi_actuators ws2812_driver.launch.py led_count:=30
    ```
    *(The `-E env PATH=$PATH` trick helps preserve the ROS2 environment variables when using sudo)*

3.  **Test Effects:**
    ```bash
    # Turn on Red Solid
    ros2 topic pub --once /ws2812_strip_driver/set_color std_msgs/msg/ColorRGBA "{r: 1.0, g: 0.0, b: 0.0, a: 1.0}"
    
    # Start Rainbow Cycle
    ros2 topic pub --once /ws2812_strip_driver/set_effect std_msgs/msg/String "data: 'rainbow_cycle'"
    
    # Larson Scanner (Cylon)
    ros2 topic pub --once /ws2812_strip_driver/set_effect std_msgs/msg/String "data: 'larson_scanner'"
    ```

## 📡 Interface
### Topics
| Topic | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `~/set_effect` | `std_msgs/String` | Input | Set effect name (e.g., `blink`, `fire`, `rainbow_cycle`). An unknown name is refused with a warning; the current effect keeps running. |
| `~/available_effects` | `std_msgs/String` (latched) | Output | JSON list of every effect name. |
| `~/set_speed` | `std_msgs/Float32` | Input | Speed multiplier: `1.0` = normal, `2.0` twice as fast, `0` frozen, negative = backwards. Limited to ±100; NaN / inf is ignored (logged). Independent of `update_rate`. |
| `~/set_brightness` | `std_msgs/Float32` | Input | Perceived brightness 0..1, ramped over `transition_time`. |
| `~/set_level` | `std_msgs/Float32` | Input | 0..1 for `battery_charge`. |
| `~/set_color` | `std_msgs/ColorRGBA` | Input | Set base color for effects (Solid, Breathe, Wipe); r, g, b 0..1, clamped. A NaN / inf channel ignores the message (logged). |

### Parameters
*   `led_count` (int, default: `30`): Number of LEDs.
*   `led_pin` (int, default: `18`): GPIO pin.
*   `led_brightness` (int, default: `255`): Global brightness (0-255).
*   `initial_effect` (string, default: `solid`): Startup effect.
*   `update_rate` (float, default: `30.0`): Refresh rate in Hz (smoothness; the pace follows the clock).
*   `brightness` (float, default: `1.0`), `gamma` (float, default: `2.2`, `1.0` = off),
    `transition_time` (float, default: `0.3` s): output stage, see [LED strips](../README.md).
*   `beat_topic` (string, default: `/audio/beat`): Beat input for the music effects (`beat_detector_node`); `''` = none.

Both launch files (`ws2812.launch.py`, `ws2812_driver.launch.py`) name the node `ws2812_strip_driver`.

## 🎨 Effects
The driver has **123 effects** (`xpi_actuators.lib.led_effects`); the exact list is on the latched
topic `~/available_effects`. What each one does, what speed and colour mean for it, and the ideas not
built yet: **[Effects Catalog](EFFECTS_CATALOG.md)**.

| Group | Effects | Needs |
| :--- | :--- | :--- |
| Basic | `solid`, `blink`, `breathe`, `strobe`, `fade_in`, `flash`, … (9) | — |
| Rainbows | `rainbow_cycle`, `static_rainbow`, `glitter_rainbow`, … (9) | — |
| Chases & scanners | `color_wipe`, `larson_scanner`, `comet`, `pac_man`, `juggle`, … (16) | — |
| Sparkles & weather | `sparkle`, `twinkle`, `meteor_rain`, `snowfall`, `confetti`, … (11) | — |
| Fire & fluids | `fire`, `fire_2012`, `fire_blue`, `lava`, `water`, `plasma`, … (9) | flame shape: `fire_cooling`, `fire_sparking` |
| Meditative | `starry_night`, `aurora_borealis`, `calm_ocean`, `zen_pulse`, … (11) | — |
| Palettes | `cyberpunk`, `christmas`, `candy_cane`, `sunset`, … (8) | — |
| Utility & indication | `battery_charge`, `traffic_light`, `police`, `sos`, `status_pulse`, … (12) | `battery_charge`: `~/set_level` |
| Special | `matrix`, `dna`, `radar`, `morse_code`, `heartbeat`, `tv_static`, `off` (7) | — |
| Rhythmic (BPM) | `beat_pulse`, `bass_kick`, `disco_strobe`, `bpm_snake`, … (20) | 120 BPM × speed |
| Reactive (audio) | `reactive_flash`, `reactive_burst`, `reactive_vu`, … (5) | beats on `/audio/beat` |
| Matrix (2D) | `fire_2d`, `plasma_2d`, `rain_2d`, `text_scroll`, `equalizer`, `clock` (6) | `matrix_width` / `matrix_height`; `text_scroll`: `~/set_text`; `equalizer`: `/audio/spectrum` |

Speed is a multiplier of the effect's own clock (`1.0` normal, `0` frozen, negative backwards), so
the pace does not change with `update_rate`. Switching effects cross-fades over `transition_time`.

## ⚠️ Troubleshooting
*   **"Can't open /dev/mem":** You are not running as root. Use `sudo`.
*   **Colors are wrong (Green is Red):** the chip's channel order differs: set `color_order` (e.g. `RGB`, `GRB`, `BRG`) and the right `strip_type` (see [LED strips](../README.md)).
*   **Flickering:** Level shifter is needed, or the first LED is too far from the Pi (data signal degradation).
