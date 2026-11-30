# MAX7219 LED Matrix 8x8 Display Driver

This block provides a ROS2 driver for controlling MAX7219-based 8x8 LED matrix displays. These displays can be cascaded to create larger display surfaces. The driver uses the `luma.led_matrix` library.

## ⚠️ Important Considerations ⚠️
*   **SPI Interface:** The MAX7219 communicates via SPI. You must enable SPI on your Raspberry Pi.
*   **Wiring:** Careful wiring is needed for cascaded displays.
*   **Power Supply:** Each 8x8 matrix can draw significant current, especially when all LEDs are on. Ensure your power supply (usually 5V) is adequate.

## 📦 Bill of Materials
*   Raspberry Pi
*   MAX7219-based 8x8 LED Matrix module(s)
*   Jumper Wires

## 🔌 Wiring
Connect the MAX7219 module(s) to the SPI pins on the Raspberry Pi. For cascaded displays, chain them together (DOUT of one to DIN of next).

| MAX7219 Pin | Raspberry Pi | Note                                      |
|-------------|--------------|-------------------------------------------|
| VCC         | 5V           | Power for the module                      |
| GND         | GND          | Common Ground                             |
| DIN         | GPIO 10 (MOSI) | Data Input (SPI MOSI)                     |
| CS          | GPIO 8 (CE0) | Chip Select (SPI CE0, configurable)       |
| CLK         | GPIO 11 (SCLK) | Clock (SPI SCLK)                          |

**Important SPI Configuration on Raspberry Pi:**
You must enable the SPI interface on your Raspberry Pi.

1.  **Enable SPI:**
    ```bash
    sudo raspi-config
    # Interface Options -> P4 SPI -> Yes
    ```
2.  **Verify:** After reboot, check for SPI devices: `ls /dev/spi*`

## 🚀 Quick Start
1.  **Install `luma.led_matrix` and `spidev`:**
    ```bash
    pip install luma.led_matrix spidev
    ```
2.  **Enable SPI** as described above.
3.  **Launch the LED matrix driver:**
    ```bash
    # Example: Single 8x8 matrix on SPI port 0, device 0
    ros2 launch xpi_actuators led_matrix.launch.py cascaded_devices:=1 gpio_port:=0 gpio_device:=0

    # Example: Two cascaded 8x8 matrices on SPI port 0, device 0
    ros2 launch xpi_actuators led_matrix.launch.py cascaded_devices:=2 gpio_port:=0 gpio_device:=0
    ```

## 📡 Interface
### Subscribers
*   `~/display_text` (`std_msgs/String`): Displays the text in an 8-pixel font (CP437, proportional). Text that fits is shown still; longer text scrolls right to left in a loop at `scroll_speed`, until the next text or bitmap.
*   `~/display_bitmap` (`std_msgs/Int8MultiArray`): Displays a custom bitmap.
    *   The `data` field should be a flat list of `0`s (off) and `1`s (on); a bitmap stops a scrolling text.
    *   The length of the array must match `device.width * device.height` (e.g., 64 for a single 8x8 matrix, 128 for two cascaded 8x8).
    *   Pixels are ordered row by row, then column by column.

### Parameters
*   `cascaded_devices` (int, default: `1`): Number of MAX7219 modules chained together.
*   `gpio_port` (int, default: `0`): SPI port number (usually `0` for CE0, `1` for CE1).
*   `gpio_device` (int, default: `0`): SPI device number (chip select).
*   `block_orientation` (int, default: `0`): Orientation of each individual 8x8 block (0, 90, -90, or 180 degrees).
*   `rotate` (int, default: `0`): Rotation of the entire cascaded display (0=0, 1=90, 2=180, 3=270).
*   `brightness` (int, default: `50`): Brightness of the display (0 to 255).
*   `scroll_speed` (float, default: `20.0`): Scrolling speed of long text, in pixels per second.
*   `mock_hardware` (bool, default: `false`): Run in mock mode.

## ✅ Verification
1.  Launch the driver with your LED matrix connected and SPI enabled.
2.  Send commands:
    *   Display text "HI":
        ```bash
        ros2 topic pub --once /led_matrix_display/display_text std_msgs/msg/String "{data: 'HI'}"
        ```
    *   Display a simple pattern (e.g., a cross on a single 8x8 matrix):
        ```bash
        # This bitmap represents a cross pattern
        ros2 topic pub --once /led_matrix_display/display_bitmap std_msgs/msg/Int8MultiArray "{data: [0,0,0,1,1,0,0,0, 0,0,0,1,1,0,0,0, 0,0,0,1,1,0,0,0, 1,1,1,1,1,1,1,1, 1,1,1,1,1,1,1,1, 0,0,0,1,1,0,0,0, 0,0,0,1,1,0,0,0, 0,0,0,1,1,0,0,0]}"
        ```
3.  Observe the LED matrix displaying the text or pattern.

## ⚠️ Troubleshooting
*   **Display not working / garbage on screen?**
    *   **Wiring:** Double-check SPI connections (DIN, CS, CLK, VCC, GND).
    *   **SPI enabled:** Verify SPI is enabled in `raspi-config`.
    *   **Permissions:** `luma.led_matrix` uses `/dev/spidev0.x`, ensure user has access (usually in `spi` group, `sudo usermod -a -G spi $USER`).
    *   **`cascaded_devices`:** Ensure this parameter matches the physical number of chained matrices.
    *   **`luma.led_matrix` not found**: `pip install luma.led_matrix spidev` was successful.

---

# TM1637 7-Segment Display Driver

This block provides a ROS2 driver for controlling a TM1637-based 4-digit or 6-digit 7-segment display module. It allows displaying numbers and text, as well as adjusting brightness.

## 📦 Bill of Materials
*   Raspberry Pi
*   TM1637 4-digit or 6-digit 7-segment display module
*   Jumper Wires

## 🔌 Wiring
Connect the TM1637 module to any two available GPIO pins on the Raspberry Pi.

| TM1637 Pin | Raspberry Pi GPIO (BCM) | Note                                      |
|------------|-------------------------|-------------------------------------------|
| VCC        | 3.3V/5V                 | Power for the module (check module spec)  |
| GND        | GND                     | Common Ground                             |
| CLK        | GPIO 23                 | Configurable via `clk_pin` parameter      |
| DIO        | GPIO 24                 | Configurable via `dio_pin` parameter      |

## 🚀 Quick Start
1.  **Install `tm1637` library:**
    ```bash
    pip install raspberrypi-tm1637 rpi-lgpio   # in the Docker image already
    ```
2.  **Ensure GPIO access:** Your user needs to be in the `gpio` group.
3.  **Launch the TM1637 driver:**
    ```bash
    # Example: 4-digit display on CLK=GPIO23, DIO=GPIO24
    ros2 launch xpi_actuators tm1637.launch.py clk_pin:=23 dio_pin:=24 display_digits:=4 default_text:="1234"
    ```

## 📡 Interface
### Subscribers
*   `~/display_text` (`std_msgs/String`): Text, left-aligned. A `.` or `,` lights the decimal
    point of the digit before it (`98.7` takes 3 digits), a `:` the colon (`12:34`). Text longer than
    the display scrolls in a loop (`scroll_speed`). Characters a 7-segment digit cannot show are
    blank (with a warning); letters are approximations (`M`, `W`, `X`, `K` look odd).
*   `~/display_number` (`std_msgs/Float64`): A number, right-aligned, with as many decimals as fit
    (`3.142`, `-12.5`, `9999`); `----` when it does not fit. A `clock` display has no decimal points,
    so numbers are rounded to integers there.
*   `~/show_clock` (`std_msgs/Bool`): `true` shows the local time (HH:MM, HH.MM.SS on 6 digits) with
    a blinking separator, until the next text or number; `false` clears it. The container's time
    zone applies (`TZ` environment variable).
*   `~/display_raw` (`std_msgs/UInt8MultiArray`): Segment bytes as the module takes them
    (a=0x01 ... g=0x40, 0x80 = point or colon).
*   `~/set_brightness` (`std_msgs/UInt8`): Sets the display brightness (0-7, 7 being brightest).

### Two kinds of modules (`display_type`)
| `display_type` | Module | Bit 0x80 |
| :--- | :--- | :--- |
| `clock` (default) | "clock" display with a colon in the middle | colon (2nd digit only); no decimal points |
| `decimal` | display with a point after each digit | decimal point of each digit; no colon |

Six-digit modules often wire their digits out of order (shown as `321654`): set `digit_map` to the
module's digit index for each position from the left, commonly `[2, 1, 0, 5, 4, 3]`.

### Parameters
*   `clk_pin` (int, default: `23`): BCM GPIO pin for CLK.
*   `dio_pin` (int, default: `24`): BCM GPIO pin for DIO.
*   `brightness` (int, default: `7`): Initial brightness (0-7).
*   `mock_hardware` (bool, default: `false`): Run in mock mode.
*   `display_digits` (int, default: `4`): Number of digits on your display (4 or 6).
*   `display_type` (string, default: `clock`): `clock` or `decimal` (table above).
*   `digit_map` (int[], default: `[-1]`): Digit order of 6-digit modules; `[-1]` = as wired.
*   `scroll_speed` (float, default: `3.0`): Digits per second for text longer than the display.
*   `clock_24h` (bool, default: `true`): 24-hour clock; `false` = 12-hour.
*   `clock_at_start` (bool, default: `false`): Show the clock at start instead of `default_text`.
*   `default_text` (string, default: `----`): Text to show on startup.

## ✅ Verification
1.  Launch the driver with your TM1637 display connected.
2.  Send commands:
    *   Display a number:
        ```bash
        ros2 topic pub --once /tm1637_display/display_number std_msgs/msg/Float64 "{data: 98.7}"
        ```
    *   Show the clock / a scrolling text:
        ```bash
        ros2 topic pub --once /tm1637_display/show_clock std_msgs/msg/Bool "{data: true}"
        ros2 topic pub --once /tm1637_display/display_text std_msgs/msg/String "{data: 'HELLO 2026'}"
        ```
    *   Change brightness:
        ```bash
        ros2 topic pub --once /tm1637_display/set_brightness std_msgs/msg/UInt8 "{data: 2}"
        ```
3.  Observe the 7-segment display.

## ⚠️ Troubleshooting
*   **Display not working / blank?**
    *   Double-check wiring (CLK, DIO, VCC, GND).
    *   Verify GPIO access.
    *   Ensure the library is installed (`pip install raspberrypi-tm1637`; on the Pi 5 it needs
        `rpi-lgpio`, which provides `RPi.GPIO` on top of lgpio).
*   **Garbage on display?**
    *   Check `display_digits` parameter matches your physical display.
    *   Digits in the wrong order on a 6-digit module: set `digit_map`.
    *   Points where a colon should be (or no points at all): set `display_type`.



---

# HT16K33 LED Backpacks (7/14-segment, matrices, bargraph)

Driver for the HT16K33 LED controller on I2C, as on Adafruit's "LED backpacks" and many clones:
one I2C bus for several displays, no GPIO pins, brightness in 16 steps and hardware blinking.
It uses the `adafruit-circuitpython-ht16k33` library through Blinka.

| `device` | Display | Inputs |
| :--- | :--- | :--- |
| `seg7x4` | 0.56" 4-digit 7-segment with colon | text, number, clock |
| `bigseg7x4` | 1.2" 4-digit 7-segment | text, number, clock |
| `seg14x4` | 0.54" 4-character 14-segment alphanumeric | text (letters look right), number, clock |
| `matrix8x8` | 8x8 matrix | bitmap, image |
| `matrix16x8` | 16x8 matrix | bitmap, image |
| `matrix8x8x2` | 8x8 bicolor matrix | bitmap (0 off, 1 red, 2 green, 3 yellow), image |
| `bargraph24` | 24-bar bicolor bargraph | bitmap (24 values, 0-3), level |

## 🔌 Wiring
| Backpack | Raspberry Pi |
| :--- | :--- |
| VCC / + | 5V (3.3V boards: 3V3) |
| GND / - | GND |
| SDA / D | GPIO 2 (SDA, pin 3) |
| SCL / C | GPIO 3 (SCL, pin 5) |

The address is 0x70 by default; the A0-A2 solder jumpers give 0x71-0x77 (check with `i2cdetect -y 1`).
**Chaining:** segment displays with different addresses form one longer display, left to right
in the order of `addresses` (e.g. two `seg14x4` = 8 characters).

## 🚀 Usage
```bash
ros2 launch xpi_actuators ht16k33.launch.py device:=seg7x4 clock_at_start:=true
ros2 launch xpi_actuators ht16k33.launch.py device:=seg14x4 addresses:="[112, 113]" default_text:="HELLO"
ros2 topic pub --once /ht16k33_display/display_number std_msgs/msg/Float64 "{data: 21.5}"
ros2 topic pub --once /ht16k33_display/display_text std_msgs/msg/String "{data: 'Battery low'}"
ros2 launch xpi_actuators ht16k33.launch.py device:=bargraph24
ros2 topic pub --once /ht16k33_display/set_level std_msgs/msg/Float32 "{data: 0.7}"
```

## 📡 Interface
### Subscribers
*   `~/display_text` (`std_msgs/String`, segment displays): as on the TM1637 (`.` and `:` attach to
    the digit before them; long text scrolls). 14-segment displays have no colon.
*   `~/display_number` (`std_msgs/Float64`, segment displays): right-aligned, as many decimals as fit.
*   `~/show_clock` (`std_msgs/Bool`, segment displays): local time HH:MM with a blinking colon
    (a blinking point on 14-segment displays).
*   `~/display_bitmap` (`std_msgs/Int8MultiArray`, matrices and bargraph): width x height values
    row by row (bargraph: 24).
*   `~/display_image` (`sensor_msgs/Image`, matrices): a `mono8`/`rgb8`/`bgr8` image scaled to the
    matrix; pixels brighter than half are lit (`on_color` on a bicolor matrix).
*   `~/set_level` (`std_msgs/Float32`, bargraph): 0.0-1.0, green, then yellow and red near the top.
*   `~/set_brightness` (`std_msgs/UInt8`): 0-15.
*   `~/set_blink` (`std_msgs/UInt8`): 0 = steady, 1 = 2 Hz, 2 = 1 Hz, 3 = 0.5 Hz.

### Parameters
*   `device` (string, default: `seg7x4`): Display type (table above).
*   `i2c_bus` (int, default: `1`): I2C bus.
*   `addresses` (int[], default: `[0x70]`): I2C addresses; several = chained segment displays.
*   `brightness` (int, default: `15`): 0-15.
*   `scroll_speed` (float, default: `3.0`): Characters per second for long text.
*   `clock_24h` (bool, default: `true`): 24-hour clock.
*   `clock_at_start` (bool, default: `false`): Show the clock at start.
*   `default_text` (string, default: `''`): Text at start (segment displays).
*   `on_color` (int, default: `2`): Bicolor matrix: color of lit image pixels (1 red, 2 green, 3 yellow).
*   `mock_hardware` (bool, default: `false`): Run without the display.
