# Addressable LED Strip and Matrix Driver (WS2812, SK6812 RGBW, APA102, SK9822)

This block provides a ROS2 driver for addressable LED strips, with the [effect library](ws2812_effects/README.md):

| `strip_type` | Chips | Wires | Library | Default `color_order` |
| :--- | :--- | :--- | :--- | :--- |
| `ws2812` (default) | WS2812/WS2812B (NeoPixel), WS2811, SK6812 RGB | data | `rpi_ws281x` | `GRB` |
| `sk6812_rgbw` | SK6812 RGBW (an extra white LED per pixel) | data | `rpi_ws281x` | `GRB` (+W) |
| `apa102` | APA102 / APA102C (DotStar), HD107S | data + clock (SPI) | `spidev` | `BGR` |
| `sk9822` | SK9822 (APA102 clone) | data + clock (SPI) | `spidev` | `BGR` |
| `ws2812_spi` | WS2812/WS2812B, WS2811, SK6812 RGB | data on SPI MOSI | `spidev` | `GRB` |
| `sk6812_rgbw_spi` | SK6812 RGBW | data on SPI MOSI | `spidev` | `GRB` (+W) |

*   **Color order:** strips are sold with the channels in different orders. If red shows as green,
    set `color_order` (e.g. `RGB`, `GRB`, `BGR`, `BRG`, `RBG`, `GBR`).
*   **RGBW:** effects produce RGB; with `white_mode: extract` the grey part of each color goes to
    the white LED (pure white uses only the white LED: brighter and less current), with `off` the
    white LED stays dark.
*   **APA102 / SK9822** need no precise timing (they have a clock line), so they run on any Pi,
    the Pi 5 included, without root: only the `spi` group. They also have a 5-bit global
    brightness: `led_brightness` sets it, which keeps the full 8-bit color resolution when dim.
    The frame works for both chips (the SK9822 needs an extra zero "reset" frame to show the data;
    the APA102 ignores it).
*   **WS2812 / SK6812 over SPI** (`ws2812_spi`, `sk6812_rgbw_spi`): the SPI controller makes the
    bit timing (each data bit is sent as three SPI bits at 2.4 MHz). This is the way to drive these
    strips on a **Raspberry Pi 5**, where `rpi_ws281x` does not work, and it needs no root on any
    Pi: only access to `/dev/spidev0.0`. See [WS2812 over SPI](#ws2812--sk6812-over-spi).

## 💡 Current Limit
A white WS2812B draws about 60 mA (20 mA per color), so 256 LEDs at full white want 15 A.
`max_current_ma` dims every frame whose estimated current is above the limit, evenly, so colors
keep their hue:

```bash
ros2 launch xpi_actuators ws2812.launch.py led_count:=256 max_current_ma:=3000
```

The estimate is `sum of all color values / 255 × led_current_ma × led_brightness / 255 +
led_idle_current_ma × LEDs`, published about once per second on `~/current_ma`. Set the limit a
bit below what the power supply (and the wiring) can deliver. The defaults (20 mA per channel,
1 mA per dark LED) fit the WS2812B; measure your strip at full white and adjust `led_current_ma`
if it differs. For RGBW strips the estimate is on the safe side.

## 🟦 Matrix Mode
LED matrices (8×8, 16×16, 8×32 panels) are strips folded into rows. Set the size, and the node
handles the folding:

```bash
ros2 launch xpi_actuators ws2812.launch.py strip_type:=ws2812_spi \
    matrix_width:=16 matrix_height:=16 max_current_ma:=3000
```

*   `led_count` follows from the size.
*   `matrix_start`: the corner where the data enters (`top_left`, `top_right`, `bottom_left`,
    `bottom_right`); `matrix_serpentine` (default `true`): every second row runs back, as on most
    panels; `matrix_vertical`: the strip runs in columns. If the picture comes out mirrored or
    scrambled, change these.
*   Effects run in reading order (left to right, top to bottom), not along the snake.
*   **Matrix effects** draw in x / y: `fire_2d`, `plasma_2d`, `rain_2d` (digital rain),
    `text_scroll`, `equalizer`, `clock` ([catalog](ws2812_effects/EFFECTS_CATALOG.md#-group-14-matrix-2d)).
    ```bash
    ros2 topic pub --once /ws2812_strip_driver/set_text std_msgs/msg/String "{data: 'Hello'}"
    ros2 topic pub --once /ws2812_strip_driver/set_effect std_msgs/msg/String "{data: text_scroll}"
    ```
    `text_scroll` uses a 5x7 font (Latin, Cyrillic, digits, punctuation); `equalizer` reads
    `/audio/spectrum` from the [beat detector](../../sensors/audio/beat_detector/README.md).
*   **Images:** a `sensor_msgs/Image` on `~/set_frame` (`rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`,
    any size: each LED gets the average of its block) replaces the effect. Without a new frame for
    `frame_timeout` seconds (default 2, `0` = keep the last frame) the effect comes back.
*   **Robot face:** `frame_topic:=/robot_face/eyes_image` shows the
    [robot face](../../hci/robot_face/README.md) in color on the matrix.

## ⚠️ Important Considerations ⚠️
*   **Real-time Requirements:** `rpi_ws281x` library requires precise timing provided by the Raspberry Pi's PWM or PCM peripheral. It often needs to be run with root privileges or specific user permissions.
*   **GPIO Conflicts:** The library uses specific GPIO pins for PWM/PCM. Ensure no other HATs or processes are using these pins.
*   **Power Supply:** WS2812 LEDs can draw a significant amount of current.
    *   **NEVER** power a large strip directly from the Raspberry Pi's 5V pin.
    *   Use a separate, appropriately sized 5V power supply.
    *   Ensure common ground between the Pi and the LED power supply.
*   **Logic Level Shifting:** While many WS2812 strips work with 3.3V data from the Pi, some may require a 5V logic level shifter for reliable operation, especially over longer distances.

## 📦 Bill of Materials
*   Raspberry Pi
*   WS2812B/NeoPixel LED Strip
*   Separate 5V Power Supply (for LEDs)
*   Jumper Wires
*   **Optional:** 300-500 Ohm Resistor (between Pi GPIO and LED data-in, for protection)
*   **Optional:** 1000µF Capacitor (across LED power supply, for stability)
*   **Optional:** Logic Level Shifter (e.g., 74AHCT125 or 74HCT245)

## 🔌 Wiring
**APA102 / SK9822** (SPI, enable it with `raspi-config` → Interface Options → SPI):

| Strip pin | Raspberry Pi | Note |
|---|---|---|
| VCC (5V) | **Separate 5V PSU +** | |
| GND | PSU − and Pi GND | Common ground |
| DI / SDI (data) | GPIO 10 (MOSI, pin 19) | Through a 5 V level shifter (74AHCT125) for reliable long runs |
| CI / CKI (clock) | GPIO 11 (SCLK, pin 23) | Same level shifter |

```bash
ros2 launch xpi_actuators ws2812.launch.py strip_type:=apa102 led_count:=60
```
In Docker add `/dev/spidev0.0` to `devices:`.

### WS2812 / SK6812 over SPI
Enable SPI (`raspi-config` → Interface Options → SPI) and connect the strip's DIN to **GPIO 10
(MOSI, pin 19)**, through a 5 V level shifter (74AHCT125) for reliable operation.

*   A frame has to leave in one SPI transfer (9 bytes per RGB LED, 12 per RGBW LED). The default
    spidev buffer of 4096 bytes is enough for **445 RGB / 333 RGBW LEDs**; for more, add for example
    `spidev.bufsiz=32768` to `/boot/firmware/cmdline.txt` and reboot (the node tells you the size).
*   **Pi 3 / Pi 4:** the SPI clock follows the core clock, which changes with CPU load. Fix it in
    `/boot/firmware/config.txt`: `core_freq=250` (Pi 3) or `core_freq=500` and
    `core_freq_min=500` (Pi 4). The Pi 5 needs nothing.
*   If the strip flickers or shows wrong colors, try `spi_speed_hz:=3000000` (shorter pulses, for
    WS2812B-V5 and SK6812) or `2000000`.
*   In Docker add `/dev/spidev0.0` to `devices:`.

```bash
ros2 launch xpi_actuators ws2812.launch.py strip_type:=ws2812_spi led_count:=60
```

### WS2812 / SK6812 with rpi_ws281x
Connect the data input of your strip to a suitable GPIO pin on the Raspberry Pi (not on a Pi 5).

| WS2812 Strip Pin | Raspberry Pi GPIO (BCM) | Note                                      |
|------------------|-------------------------|-------------------------------------------|
| VCC (5V)         | **Separate 5V PSU +**   | **DO NOT power from Pi's 5V for large strips!** |
| GND              | **Separate 5V PSU - & RPi GND** | **Common ground is essential!** |
| DIN (Data In)    | GPIO 18 (PWM0)          | Best choice. Configurable via `led_pin`.  |
|                  | (e.g. GPIO 10 - PCM)    | Alternative, configurable via `led_pin`.  |

## 🚀 Quick Start
1.  **Install `rpi_ws281x`:**
    ```bash
    pip install rpi_ws281x adafruit-circuitpython-neopixel # neopixel is an easier wrapper, rpi_ws281x is the core
    ```
2.  **Enable GPIO Access / Permissions:**
    *   The `rpi_ws281x` library typically requires root privileges to access the DMA controller for precise timing.
    *   You might need to run the ROS2 node with `sudo` or configure `udev` rules.
    *   **Recommendation:** For development, `sudo ros2 launch ...` might work. For deployment, consider `systemd` services or `udev` rules.
3.  **Launch the WS2812 driver:**
    ```bash
    ros2 launch xpi_actuators ws2812.launch.py led_count:=30 led_pin:=18
    ```
4.  **No strip yet?** Try every effect in the browser:
    `ros2 launch xpi_actuators led_simulator.launch.py` ([LED simulator](led_web_preview/README.md)).

## 📡 Interface
### Subscribers
*   `~/set_color` (`std_msgs/ColorRGBA`): base color of the current effect (`r, g, b` 0.0 to 1.0;
    `a` is ignored). With the default effect `solid` the whole strip takes that color.
*   `~/set_effect` (`std_msgs/String`): animation by name (`solid`, `blink`, `rainbow_cycle`,
    `fire`, `meteor_rain`, ...; the full list is in [WS2812 effects](ws2812_effects/README.md),
    and on the latched topic `~/available_effects`). An unknown name is refused with a warning.
*   `~/set_speed` (`std_msgs/Float32`): speed multiplier: `1.0` = the normal pace of the effect,
    `2.0` twice as fast, `0` frozen, negative = backwards. The pace follows the clock, not the
    frame rate: changing `update_rate` makes the animation smoother, not faster.
*   `~/set_brightness` (`std_msgs/Float32`): perceived brightness 0..1, ramped over `transition_time`.
*   `~/set_level` (`std_msgs/Float32`): 0..1 for the level effects (`battery_charge`).
*   `/audio/beat` (`std_msgs/Float32`, parameter `beat_topic`): beat intensity for the music-reactive effects.
*   `~/set_frame` (`sensor_msgs/Image`, parameter `frame_topic`, matrix mode only): image to show.
*   `~/set_text` (`std_msgs/String`): text of `text_scroll` (at most 500 characters).
*   `/audio/spectrum` (`std_msgs/Float32MultiArray`, parameter `spectrum_topic`): bands 0..1 for
    `equalizer`; older than 1 s counts as silence.

### Publishers
*   `~/available_effects` (`std_msgs/String`, latched): JSON list of the effect names.
*   `~/current_ma` (`std_msgs/Float32`): estimated supply current, about once per second.
*   `~/layout` (`std_msgs/String`, latched): JSON `{count, strip_type, rgbw, matrix, update_rate}`,
    `matrix` = `{width, height, start, serpentine, vertical}` or `null`.
*   `~/state` (`std_msgs/String`, latched, on every change): JSON `{effect, speed, color, brightness,
    level, text}`.
*   `~/pixels` (`std_msgs/UInt8MultiArray`, parameter `preview_topic`): what the LEDs show, `r, g, b`
    bytes per LED in strip order (after brightness, gamma and the current limit), at `preview_rate`
    and only while someone subscribes. Used by the [LED simulator](led_web_preview/README.md).

Single pixels are not addressable over ROS: the node renders effects, or images on a matrix.

### Parameters
*   `strip_type` (string, default: `ws2812`): `ws2812`, `sk6812_rgbw`, `ws2812_spi`, `sk6812_rgbw_spi`, `apa102` or `sk9822` (table above).
*   `color_order` (string, default: `''`): Channel order of the chip; `''` = the usual one for the type.
*   `white_mode` (string, default: `extract`): RGBW only: `extract` or `off`.
*   `spi_bus` (int, default: `0`), `spi_device` (int, default: `0`): SPI types: `/dev/spidev<bus>.<device>`.
*   `spi_speed_hz` (int, default: `0`): SPI clock; `0` = 4 MHz for APA102/SK9822 (lower it to
    1–2 MHz for long strips or wires), 2.4 MHz for WS2812/SK6812 over SPI.
*   `max_current_ma` (float, default: `0`): supply current limit; `0` = none.
*   `led_current_ma` (float, default: `20.0`), `led_idle_current_ma` (float, default: `1.0`): the
    current model (one color channel at full value, one dark LED).
*   `matrix_width`, `matrix_height` (int, default: `0`): matrix size; `0` = a plain strip.
*   `matrix_start` (string, default: `top_left`), `matrix_serpentine` (bool, default: `true`),
    `matrix_vertical` (bool, default: `false`): how the strip is folded.
*   `frame_topic` (string, default: `~/set_frame`), `frame_timeout` (float, default: `2.0`): image input of a matrix.
*   `text` (string, default: `''`): start text of `text_scroll`.
*   `preview_topic` (string, default: `~/pixels`), `preview_rate` (float, default: `15.0`): frames
    for the LED simulator; `''` = off.
*   `spectrum_topic` (string, default: `/audio/spectrum`): spectrum for `equalizer`; `''` = none.
*   `led_count` (int, default: `30`): Number of LEDs in your strip.
*   `led_pin` (int, default: `18`): BCM GPIO pin. Recommended: `18` (PWM0) or `10` (PCM).
*   `led_freq_hz` (int, default: `800000`): Signal frequency (800kHz is standard).
*   `led_dma` (int, default: `10`): DMA channel.
*   `led_brightness` (int, default: `255`): Global brightness (0-255).
*   `led_invert` (bool, default: `false`): Invert signal.
*   `led_channel` (int, default: `0`): PWM channel (0 or 1).
*   `mock_hardware` (bool, default: `false`): Run in mock mode.
*   `update_rate` (float, default: `30.0`): frames per second sent to the strip (smoothness, not pace).
*   `brightness` (float, default: `1.0`): perceived brightness 0..1 at start (applied before gamma,
    so `0.5` looks half as bright); `led_brightness` stays the hardware maximum.
*   `gamma` (float, default: `2.2`): gamma correction of the output, so fades and dim colours look
    even (LEDs are linear, eyes are not). `1.0` = off, the look before this option existed.
*   `fire_cooling` (int, default: `55`), `fire_sparking` (int, default: `120`): 0..255, the
    flames of `fire_2012` (higher cooling = shorter flames, higher sparking = livelier); can be
    changed while it runs: `ros2 param set /ws2812_strip_driver fire_cooling 80`.
*   `transition_time` (float, default: `0.3`): seconds of cross-fade when the effect changes, and of
    the brightness ramp; `0` = switch at once.
*   `initial_effect` (string, default: `solid`), `initial_speed` (float, default: `1.0`),
    `initial_color` (int list, default: `[0, 0, 0]`, 0-255): state at start.

## ✅ Verification
1.  Launch the driver with your WS2812 strip connected and powered.
2.  Send commands:
    *   Set the whole strip to blue:
        ```bash
        ros2 topic pub --once /ws2812_strip_driver/set_color std_msgs/msg/ColorRGBA "{r: 0.0, g: 0.0, b: 1.0, a: 0.0}"
        ```
    *   Start an animation:
        ```bash
        ros2 topic pub --once /ws2812_strip_driver/set_effect std_msgs/msg/String "{data: rainbow_cycle}"
        ```
    You should see the LEDs change color.

## ⚠️ Troubleshooting
*   **LEDs not lighting up / erratic behavior?**
    *   **POWER!** Ensure the LEDs have their own robust 5V power supply and a common ground with the Pi.
    *   **Permissions:** Try running the launch command with `sudo`. If it works with `sudo`, it's a permissions issue.
    *   **Wiring:** Double-check data pin (DIN) connection to the correct GPIO.
    *   **Resistor/Level Shifter:** Try adding the optional resistor or a 5V logic level shifter.
    *   **DMA conflict:** If other hardware is using DMA, try a different `led_dma` channel or `led_pin`.
*   **"rpi_ws281x is not installed"**: Ensure `pip install rpi_ws281x` was successful.
*   **The node stops at startup with `ws2811_init failed ...`**: `rpi_ws281x` could not initialize
    the strip, for example `Hardware revision is not supported` (not a Raspberry Pi, or a board the
    library does not support) or no access to `/dev/mem` (permissions). The node exits with that error
    instead of running without LEDs; use `mock_hardware:=true` to run without a strip.

---

# LED Bar Graph Display

This block provides a ROS2 driver for controlling an LED Bar Graph using multiple GPIO pins. It allows you to set the number of LEDs lit or control individual LEDs.

## 📦 Bill of Materials
*   Raspberry Pi
*   LED Bar Graph module OR multiple individual LEDs with current-limiting resistors (e.g., 220-330 Ohm for 3.3V).
*   Jumper Wires

## 🔌 Wiring
Connect each LED segment (or individual LED) to a dedicated GPIO pin. Remember to include current-limiting resistors for individual LEDs.

| LED Bar Pin | Raspberry Pi GPIO (BCM) | Note                                      |
|-------------|-------------------------|-------------------------------------------|
| LED 1       | GPIO 2                  | Configurable via `pins` parameter.        |
| LED 2       | GPIO 3                  | ...                                       |
| ...         | ...                     | ...                                       |
| Common GND  | GND                     | Common Ground                             |
| VCC         | 3.3V                    | For active-high LEDs (optional, depends on LED bar module) |

## 🚀 Quick Start
1.  **Ensure GPIO access:** Your user needs to be in the `gpio` group.
2.  **Launch the LED bar driver:**
    ```bash
    # Example: Control an 8-LED bar graph connected to GPIOs 2,3,4,17,27,22,10,9
    ros2 launch xpi_actuators led_bar.launch.py pins:="[2, 3, 4, 17, 27, 22, 10, 9]"
    ```
    *Note: The `pins` argument must be passed as a JSON-formatted string representing a list.*

## 📡 Interface
### Subscribers
*   `~/set_count` (`std_msgs/UInt8`): Set the number of LEDs to light up (0 to `len(pins)`).
    *   Example: `/led_bar_display/set_count`
*   `~/set_individual` (`std_msgs/Int8MultiArray`): Set the state of individual LEDs (0 for OFF, 1 for ON). The array length must match the `pins` count.
    *   Example: `/led_bar_display/set_individual`

### Parameters
*   `pins` (list of int, default: `[2, 3, 4, 17, 27, 22, 10, 9]`): A list of BCM GPIO pin numbers connected to the LEDs.
*   `invert_logic` (bool, default: `false`): Set to `true` if LEDs are active low (e.g., connected to GND via a transistor).
*   `initial_value` (int, default: `0`): Number of LEDs to light up initially.
*   `mock_hardware` (bool, default: `false`): Run in mock mode without real GPIO.

## ✅ Verification
1.  Launch the driver with your LED bar graph connected.
2.  Send commands to control the LEDs:
    *   Light up 3 LEDs:
        ```bash
        ros2 topic pub --once /led_bar_display/set_count std_msgs/msg/UInt8 "{data: 3}"
        ```
    *   Set specific LEDs (e.g., first and third ON, rest OFF for an 8-LED bar):
        ```bash
        ros2 topic pub --once /led_bar_display/set_individual std_msgs/msg/Int8MultiArray "{data: [1, 0, 1, 0, 0, 0, 0, 0]}"
        ```
3.  Observe the LED bar graph changing its state.

## ⚠️ Troubleshooting
*   **LEDs not lighting up / erratic behavior?**
    *   Double-check wiring, especially GND and VCC.
    *   Ensure current-limiting resistors are used for individual LEDs.
    *   Verify GPIO pin numbers.
    *   Check for permissions errors (`sudo usermod -a -G gpio $USER`).
    *   Try setting `invert_logic:=true` if your LEDs behave unexpectedly (e.g., always on, or off when they should be on).