# XPI Tools: CLI Utilities

Command-line tools for setting up, monitoring and debugging an XPI robot.

## 🩺 xpi_doctor (hardware check)

**xpi_doctor** checks the computer, finds what is wired to it and tells you which block to start.
It does not need ROS running and works over SSH.

```bash
ros2 run xpi_tools xpi_doctor              # system checks, then the scan
ros2 run xpi_tools xpi_doctor check        # only the checks
ros2 run xpi_tools xpi_doctor scan --ai ollama
```

Example (abridged):
```
System
  OK   I2C: /dev/i2c-1
  WARN UART: the Linux console uses serial0
         -> Serial devices on the GPIO UART will get console text: turn the serial console off ...
I2C bus 1: 0x40, 0x76
  0x40  one of: HDC1080, HTU21D / SHT21 / Si7021, MI48 (thermal), INA219, INA226, PCA9685
        AI: INA226 (confidence 0.9)
            read_i2c(0x40, reg 0xff, 2 bytes) -> 22 60
            next: no block yet; the ina219 block reads wrong values from it
  0x76  BME280  (chip ID = 0x60)
        start: ros2 launch xpi_sensors bme280.launch.py
Serial
  /dev/ttyUSB0  [10c4:ea60 Silicon Labs CP210x USB-serial bridge]
        TFmini / TFmini-S / TFmini Plus / TF-Luna LiDAR: Benewake TF at 115200 baud, 34 good frames
        start: ros2 launch xpi_sensors tf_lidar.launch.py port:=/dev/ttyUSB0
```

### What it checks
*   **System:** the board, I2C / SPI / GPIO / UART device nodes (with the `config.txt` line or the
    Docker `--device` that is missing), a serial console on the GPIO UART, permissions (with the
    group to join), the ROS 2 environment and the Python modules. The exit code is 1 when a check
    fails.
*   **I2C:** every bus is scanned as `i2cdetect` does, then each address is identified by its ID
    registers (WHO_AM_I, chip ID, manufacturer / device ID, Sensirion commands with their CRC) from
    a knowledge base of about 60 chips: the blocks of this repository and the usual look-alikes
    (BMP280 sold as BME280, MPU-6500 on "MPU-9250" boards, VL53L0X, INA226, HMC5883L ...).
*   **Serial ports:** the USB adapter or board behind each port (CP210x, CH340, FTDI, u-blox,
    Pico, ESP32 ...) and what the device sends, at the usual baud rates. Frames are recognised only
    with a correct checksum: NMEA, u-blox UBX, RTCM 3, LD19/LD06, Benewake TF, Plantower, HLK
    LD2450 / LD6004, CRSF, SBUS, Meshtastic, micro-ROS (xpi_mcu firmware), AT modems and HC-12.
*   **1-Wire:** DS18B20 and friends in `/sys/bus/w1/devices`.

### The AI step
With `--ai <client>` an LLM looks at whatever the rules could not decide: an address several chips
share, a chip that is not in the knowledge base, bytes in an unknown format. It gets the address,
what the probes read, the candidates, the USB IDs, a summary of the bytes (text or binary, repeating
frame starts and their period) and the list of blocks, and it can ask for more register reads to
tell candidates apart (at most `--ai-reads`, 4 by default). It answers with the device, the block
(only one of this repository's), its confidence, the evidence and a next step; the rule-based
result stays next to it.

Any client of `xpi_llm` works: `ollama` or `llamacpp` keep everything on the robot; `openrouter`,
`gemini`, `qwen` and `openai` take their API keys from the usual environment variables.
`--model` and `--host` choose the model and the server; `XPI_DOCTOR_AI=ollama` makes it the default.

### Identify without the hardware
From values you read elsewhere (`i2cget`, a logic analyser, a forum post) or bytes a device sent:
```bash
xpi_doctor identify --address 0x76 --read 0xD0=0x58              # -> BMP280, not a BME280
xpi_doctor identify --address 0x40 --read 0xFE=54:49 --read 0xFF=22:60
xpi_doctor identify --bytes "59 59 2c 01 10 02 00 09 fa ..." --port /dev/ttyUSB0
xpi_doctor identify --bytes @capture.bin --baud 115200 --note "blue board, 6 pins" --ai openrouter
xpi_doctor identify --address 0x29 --live --ai ollama            # probe it on bus 1 now
```
`--read REG=BYTES` takes `0xD0=0x60`, `0xFE=54:49`, `0x010F=ea cc`, or `none=ff` for a plain read.
`--json` gives machine-readable output for every command.

### Safety
Nothing writes data to a device, but reading a register means writing its pointer, and a few
chips act on any write: a **PCF8574** drives its pins with the byte (LCD backlight, relay boards),
an **MCP4725** changes its output voltage, a **TCA9548A** switches its channels, an **HT16K33** takes
it as a command. At the addresses where they are usual (0x20-0x27, 0x3F, 0x60-0x67, 0x70-0x75)
xpi_doctor only does plain reads, and probes fully only when those rule the chip out (an MCP4725
always answers a plain read, an SCD4x does not); `--deep` probes them anyway. The AI's reads follow
the same rules. A multiplexer strapped to 0x76/0x77 is not protected (those are the BME280 addresses).

Serial ports are only listened to: nothing is sent, and DTR/RTS stay low so ESP32 and Arduino
boards are not reset. A port that a running node has open is skipped (`--force` reads it anyway,
taking bytes from that node). Stop the robot's nodes for the most complete scan; a node that is
running keeps working, but a probe may reset an HTU21D (its soft reset command is 0xFE).

In Docker, pass the devices to the container (`--device /dev/i2c-1 --device /dev/ttyUSB0 ...`) or
run xpi_doctor on the host with `python3 -m xpi_tools.doctor` from `src/xpi_tools`.

## 🖥️ xpi-top (Sensor Monitor)

**xpi-top** is a TUI (Text User Interface) application similar to `htop`, but for ROS2 sensors.
It automatically scans for active topics and displays their values in a real-time table.

### Features
*   **Auto-Discovery:** Finds topics publishing `sensor_msgs` or `std_msgs`.
*   **Real-time:** Updates at 2Hz.
*   **SSH Friendly:** Works in any terminal via SSH.

### Usage
```bash
ros2 run xpi_tools xpi-top
```

### Supported Types
*   `sensor_msgs/Temperature`
*   `sensor_msgs/Illuminance`
*   `sensor_msgs/BatteryState`
*   `sensor_msgs/Range`
*   `sensor_msgs/FluidPressure`
*   `sensor_msgs/RelativeHumidity`
*   `std_msgs/Float32` / `Int32` / `String`

### Controls
*   `q`: Quit
