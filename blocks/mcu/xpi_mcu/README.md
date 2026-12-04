# ESP32 / Raspberry Pi Pico as a smart block (micro-ROS)

A cheap microcontroller next to the Pi takes over the jobs that need hard timing and must keep
working when the Pi is busy or crashes: PWM for two DC motors, quadrature encoders on
interrupts, the wheel speed loop, the motor watchdog and the emergency-stop button. It runs
[micro-ROS](https://micro.ros.org), so its topics are ordinary ROS 2 topics on the Pi: the
existing blocks (`diff_drive_node`, `diff_drive_odometry_node`, `cmd_vel_mux_node`) drive it
without any bridge code.

```
 Pi (xpi-blocks)                                                 ESP32 / Pico (firmware/xpi_mcu)
 cmd_vel mux ─► diff_drive ─/xpi_mcu/motor_a/cmd, motor_b/cmd─►   PID per wheel ─► motor driver
                                                                   ▲
 odometry ◄── /xpi_mcu/motor_a/ticks, motor_b/ticks ─────────────  encoders (interrupts)
 mux e-stop ◄── /xpi_mcu/estop ──────────────────────────────────  stop button
 /diagnostics ◄──────────────────────────────────────────────────  uptime, battery, reconnects
           micro-ROS agent (Docker) ◄── USB serial or Wi-Fi (UDP) ──►
```

## 📦 Bill of Materials
* **Board**, one of:

  | Board | Build (`pio run -e ...`) | Link | Notes |
  |---|---|---|---|
  | ESP32 DevKit (ESP32-WROOM-32 / WROVER, NodeMCU-32S) | `esp32_serial`, `esp32_wifi` | USB serial `/dev/ttyUSB0` or Wi-Fi | Dual core, the most pins. |
  | ESP32-S3 DevKitC-1 and similar | `esp32s3_serial` ("UART" port, `/dev/ttyUSB0`), `esp32s3_usb` ("USB" port or boards with only native USB, `/dev/ttyACM0`), `esp32s3_wifi` | USB serial or Wi-Fi | Dual core. |
  | ESP32-C3 DevKitM-1, C3 SuperMini | `esp32c3_serial` (DevKitM-1, `/dev/ttyUSB0`), `esp32c3_usb` (SuperMini and other native-USB boards, `/dev/ttyACM0`), `esp32c3_wifi` | USB serial or Wi-Fi | Single core, few pins: two-PWM motor driver by default, no free ADC for the battery. |
  | Raspberry Pi Pico (RP2040), Pico 2 (RP2350) | `pico_serial`, `pico2_serial` | USB serial `/dev/ttyACM0` | The Pico W's Wi-Fi is not supported by the micro-ROS library yet. |

  Not supported: ESP32-C6, -H2, -P4 (they need the Arduino core 3.x, whose platform the micro-ROS
  build script does not run on) and the ESP32-S2 (builds, but no wiring or build is maintained here).
* **Motor driver** for two DC motors: TB6612FNG (default wiring), L298N, DRV8833, L9110S, BTS7960.
* Optional: two motors with quadrature encoders (closed-loop speed), a stop button (normally closed),
  a 100 kΩ / 22 kΩ divider for the battery voltage (up to 18 V).

## 🔌 Wiring
Defaults (change them in [`include/config.h`](../../../firmware/xpi_mcu/include/config.h) or with
`-D` flags in `platformio.ini`; `-1` disables a pin):

| Signal | ESP32 DevKit | Pico (GP) | TB6612FNG |
|---|---|---|---|
| Motor A PWM / IN1 / IN2 | 25 / 26 / 27 | 2 / 3 / 4 | PWMA / AIN1 / AIN2 |
| Motor B PWM / IN1 / IN2 | 33 / 32 / 13 | 6 / 7 / 8 | PWMB / BIN1 / BIN2 |
| Encoder A: A / B | 18 / 19 | 10 / 11 | |
| Encoder B: A / B | 16 / 17 | 12 / 13 | |
| Stop button (to GND), off by default | 23 | 15 | |
| I2C SDA / SCL (IMU, VL53L0X, PCA9685) | 21 / 22 | 20 / 21 | |
| Battery divider, off by default | 34 (ADC1) | 26 (ADC0) | |
| Status LED | 2 | on-board | |

ESP32-S3 and ESP32-C3:

| Signal | ESP32-S3 DevKitC-1 | ESP32-C3 (DevKitM-1, SuperMini) | DRV8833 (C3 default) |
|---|---|---|---|
| Motor A PWM / IN1 / IN2 | 4 / 5 / 6 | – / 5 / 6 | – / AIN1 / AIN2 |
| Motor B PWM / IN1 / IN2 | 7 / 15 / 16 | – / 7 / 10 | – / BIN1 / BIN2 |
| Encoder A: A / B | 17 / 18 | 0 / 1 | |
| Encoder B: A / B | 8 / 9 | 3 / 4 | |
| Stop button (to GND), off by default | 21 | 20 (`esp32c3_usb` / `_wifi` only: in `esp32c3_serial` 20 / 21 are the serial link) | |
| I2C SDA / SCL (IMU, VL53L0X, PCA9685) | 11 / 12 | 8 / 9 | |
| Battery divider, off by default | 1 (ADC1) | none free: give up an encoder pin (`-DXPI_PIN_ENC_B2=-1 -DXPI_PIN_BATTERY=4`) | |
| Status LED | none (the on-board LED is RGB) | none | |

* S3 pins left out on purpose: strapping 0, 3, 45, 46; USB 19 / 20; UART 43 / 44; 26–37 (flash and
  the octal PSRAM of N8R8 / N16R8 modules). C3: strapping 2, 8, 9; USB 18 / 19.
* TB6612 on a C3: `-DXPI_MOTOR_DRIVER=XPI_DRIVER_DIR_PWM` and two more pins (PWMA / PWMB) taken from
  the encoders.
* TB6612: **STBY to 3.3 V** (or set `XPI_PIN_MOTOR_ENABLE`), VM to the motor battery, VCC to 3.3 V,
  common GND with the board.
* DRV8833 / L9110S / BTS7960 (two PWM inputs per motor): build with
  `-DXPI_MOTOR_DRIVER=XPI_DRIVER_PWM_PWM`; IN1 / IN2 above are then the two PWM inputs.
* L298N: works with the default mode (ENA = PWM); it is happier at `-DXPI_PWM_FREQ_HZ=2000`.
* Stop button: enable it with `-DXPI_PIN_ESTOP=23` (pin from the tables). Normally closed to GND, so a broken
  wire also stops the motors, as with `estop_gpio` of the mux; a normally-open button:
  `-DXPI_ESTOP_NORMALLY_CLOSED=0`.
* Battery: `-DXPI_PIN_BATTERY=34` (pin from the tables) with the divider from the battery to GND, its middle
  to the pin; another divider: `-DXPI_BATTERY_DIVIDER=...` (V battery / V pin).
* Encoders with 5 V outputs need a level shifter or a divider: all these boards are 3.3 V only.
* The board is powered from the Pi's USB port (which is also the serial link) or from a 5 V
  regulator for the Wi-Fi version; never from the motor battery directly.

## 🚀 Quick start
1. **Flash** (on a PC, or on the Pi; needs [PlatformIO](https://platformio.org/install/cli)):
   ```bash
   cd firmware/xpi_mcu
   pio run -e esp32_serial -t upload      # build for your board: see the table above
   ```
   The first build compiles the micro-ROS library and takes a few minutes. For the Wi-Fi version
   the credentials come from the shell, never from a file in the repository:
   ```bash
   XPI_WIFI_SSID=robotnet XPI_WIFI_PASS=... XPI_AGENT_IP=192.168.1.10 pio run -e esp32_wifi -t upload
   ```
2. **Start the agent** on the Pi (it turns the USB link into ROS 2 topics):
   ```bash
   docker compose --profile mcu up -d      # serial on /dev/ttyUSB0; /dev/ttyACM0 (Pico, native USB): edit docker-compose.yml
   ```
   The board's LED blinks slowly while it waits for the agent and is steady once connected.
3. **Start the rover**:
   ```bash
   ros2 launch xpi_projects rover_mcu.launch.py wheel_separation:=0.16 max_wheel_speed:=0.5 web:=true
   ros2 topic echo /xpi_mcu/motor_a/ticks
   ```

## 📡 ROS graph of the board
Names start with `XPI_NODE_NAME` (`xpi_mcu`); give a second board another name.

| Name | Type | Direction | Meaning |
|---|---|---|---|
| `/xpi_mcu/motor_a/cmd`, `motor_b/cmd` | `std_msgs/Float32` | to the board | -1..1; what `diff_drive_node` publishes. Older than 0.5 s → motor stops. |
| `/xpi_mcu/motor_a/ticks`, `motor_b/ticks` | `std_msgs/Int32` | from the board | Cumulative X4 encoder counts, 50 Hz; what `diff_drive_odometry_node` reads. |
| `/xpi_mcu/estop` | `std_msgs/Bool` | from the board | Stop button pressed or not yet re-armed; at once on change and every second. |
| `/xpi_mcu/battery_voltage` | `std_msgs/Float32` | from the board | V at the battery, 2 Hz (with `XPI_PIN_BATTERY` set). |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | from the board | 1 Hz: uptime, agent reconnects, battery, e-stop, longest gap between control steps, encoder errors, one key per module. |

The [peripheral modules](#-peripheral-modules) add `imu`, `range`, `servos`, `leds`, `gpio_out`, `gpio_in` and `adc`.

## 🛡️ Safety on the board
Everything here runs on the microcontroller, so it holds when the Pi, the agent, the Docker
container or the USB cable fails. The control loop (PWM, speed loop, watchdog, stop button) runs
at 100 Hz on its own core (Pico: second core; ESP32: a task on core 0), apart from the micro-ROS
traffic, so a slow link never delays a stop:
* **Command watchdog:** a motor whose last command is older than `XPI_CMD_TIMEOUT_MS` (500 ms)
  stops. `diff_drive_node` streams its commands, so this only happens when something upstream died.
* **Lost agent:** three missed pings (one per second) → both motors stop; the board then waits
  for the agent and reconnects by itself (`reconnects` in `/diagnostics`).
* **Stop button:** both motors stop within one control step (10 ms), without the Pi. After the
  button is released the board stays stopped until both commands have been zero, so it does not
  jump off with a held joystick. `rover_mcu.launch.py` also wires `/xpi_mcu/estop` into the
  `cmd_vel_mux_node` latch: release it there with
  `ros2 service call /cmd_vel_mux_node/release_estop std_srvs/srv/Trigger`.
* Zero command = motor off at once; the speed loop never has to "brake" to zero.

## 🎛️ Speed loop
Without encoders (or with `XPI_MAX_TICKS_PER_S` = 0) the command is the PWM duty: open loop, like
the motor drivers on the Pi. With encoders:

1. Put the robot on a stand, build with the defaults, drive one wheel at full command and read
   its rate: `ros2 topic echo /xpi_mcu/motor_a/ticks` over a few seconds → ticks per second.
2. Set a bit less than the slower wheel as `-DXPI_MAX_TICKS_PER_S=...`: command 1.0 then means
   this speed for both wheels, whatever the battery voltage and the load.
3. Set the launch argument to the same speed in m/s:
   `max_wheel_speed = XPI_MAX_TICKS_PER_S / ticks_per_revolution × 2π × wheel_radius`.

The loop is feed-forward (`XPI_FEEDFORWARD`, duty at full command) plus PI (`XPI_KP`, `XPI_KI`),
100 Hz, with anti-windup. A wheel that counts backwards while driving forward:
`-DXPI_INVERT_ENC_A=1`; a motor that turns the wrong way: `-DXPI_INVERT_A=1`.

## 🧩 Peripheral modules
Optional parts of the same firmware, each switched on with build flags (in `platformio.ini`
`build_flags`, or `PLATFORMIO_BUILD_FLAGS` in the shell). A module that is off is not compiled.
All of them run on the micro-ROS side of the board, never in the control loop, so none of them
can delay a motor stop. Pins are not set by default: pick free ones from the tables above. Lists
of pins go in braces: `-DXPI_SERVO_PINS="{12,14}"`.

A module's state is one key in `/diagnostics` (`imu: ok, 0 read errors`, `range: ok, 0.42 m`...).

### IMU: `<node>/imu` (`sensor_msgs/Imu`)
| Flag | Chip | Orientation |
|---|---|---|
| `-DXPI_IMU=XPI_IMU_MPU6050` | MPU6050, MPU6500, MPU9250 (as 6-axis), clones | **Madgwick filter on the board** (gyro + accelerometer, 100 Hz): roll and pitch held by gravity, yaw from the gyro only, so it drifts (its covariance says so). The gyro bias is measured during the first ~2 s: keep the robot still after power-on; if it moves, the measurement starts again. |
| `-DXPI_IMU=XPI_IMU_BNO055 -DXPI_I2C_HZ=100000` | BNO055 | The chip's own 9-axis fusion, absolute yaw from its magnetometer. It stretches the I2C clock: 100 kHz. |

Sampled at 100 Hz, published at `XPI_IMU_HZ` (20), best effort, frame `XPI_IMU_FRAME` (`imu_link`).
A missing chip is retried every 2 s. Over USB serial at 115200 baud about 20 Imu messages per
second fit next to the motor topics; for more, raise `XPI_SERIAL_BAUD` (and `-b` of the agent) to
460800 or 921600, or use native USB / Wi-Fi. Tune the filter with `-DXPI_MADGWICK_BETA=0.05`
(smoother, slower to follow gravity) ... `0.3`.

### Range sensor and obstacle gate: `<node>/range` (`sensor_msgs/Range`)
| Flag | Sensor | Notes |
|---|---|---|
| `-DXPI_RANGE=XPI_RANGE_HCSR04 -DXPI_PIN_TRIG=.. -DXPI_PIN_ECHO=..` | HC-SR04 (ultrasound, 2 cm - 4 m) | Echo timed with interrupts (no busy waiting), a ping every 60 ms. **ECHO is 5 V**: a divider (1k / 2k), or the 3.3 V HC-SR04P / RCWL-1601. `XPI_AIR_TEMP_C` corrects the speed of sound. |
| `-DXPI_RANGE=XPI_RANGE_VL53L0X` | VL53L0X (laser, 3 cm - 2 m) | On the I2C bus (0x29), ~30 readings/s. |

Median of the last 5 readings (drops single bad echoes). No echo / nothing seen = `+inf`, closer
than the sensor can measure = `-inf`, as `sensor_msgs/Range` defines them.

**Obstacle gate** (`-DXPI_OBSTACLE_STOP_MM=250 -DXPI_OBSTACLE_SLOW_MM=600`), for a sensor looking
forward: in the control loop, closer than STOP removes the forward part of the wheel commands,
so the robot can still turn on the spot and reverse away; between STOP and SLOW the forward speed
is scaled down. A reading older than 300 ms (sensor dead or unplugged) counts as an obstacle.
The status LED turns orange and `/diagnostics` says `blocking` while it limits the motion. Like
the other limits on the board, it holds without the Pi.

### Servos: `<node>/servos` (`std_msgs/Float32MultiArray`, degrees)
| Flag | Where |
|---|---|
| `-DXPI_SERVO=XPI_SERVO_DIRECT -DXPI_SERVO_PINS="{12,14}"` | On the board's pins: up to 4 (ESP32-C3: 2). ESP32: LEDC channels 4-7 at 50 Hz; Pico: PIO. |
| `-DXPI_SERVO=XPI_SERVO_PCA9685 -DXPI_SERVO_COUNT=6` | Up to 16 on a PCA9685 board (I2C, `XPI_PCA9685_ADDR` 0x40), e.g. a hexapod leg set. |

```bash
ros2 topic pub --once /xpi_mcu/servos std_msgs/msg/Float32MultiArray "{data: [90.0, 45.0]}"
ros2 topic pub --once /xpi_mcu/servos std_msgs/msg/Float32MultiArray "{data: [.nan, 120.0]}"   # move only the second
```
* No pulse until a servo's first command, so nothing jumps at power-on; a shorter array or NaN
  leaves the other servos where they are. Servos hold their position when the agent is lost.
* `XPI_SERVO_MIN_US` / `XPI_SERVO_MAX_US` (500 / 2500 us = 0 / 180 deg; many servos want 1000 /
  2000), `XPI_SERVO_SPEED_DPS` limits the speed (deg/s) so a new angle is approached smoothly.
* Power the servos from their own 5-6 V supply, never from the board; common GND.

### LED strip with effects on the board: `<node>/leds`, `<node>/leds_effect`
`-DXPI_PIN_LEDS=15 -DXPI_LED_COUNT=8`: WS2812 / SK6812. The board animates the strip itself
(`lib/xpi_core/xpi_led_fx.h`); the Pi only sends commands, and the animation keeps running when
the Pi, the agent or the cable is gone.

| Topic | Type | |
|---|---|---|
| `<node>/leds` | `std_msgs/ColorRGBA` | Colour of the effect (r, g, b 0..1), `a` = brightness 0..1. |
| `<node>/leds_effect` | `std_msgs/String` | `"comet"` or `"comet 2.5"`: effect name, optional speed multiplier. |

Effects, with the names and the clock of the Pi's [WS2812 driver](../../actuators/leds/README.md)
(speed 1.0 = the same pace, 0 = frozen, negative = backwards; independent of the frame rate):
`solid`, `off`, `blink`, `breathe`, `static_rainbow`, `rainbow_cycle`, `comet`,
`larson_scanner`, `theater_chase`, `color_wipe`, `sparkle`, `fire_2012`. An unknown name keeps
the current effect and shows `unknown effect '...'` in `/diagnostics` (`leds` key, otherwise
the effect, speed and number of commands).

```bash
ros2 topic pub --once /xpi_mcu/leds std_msgs/msg/ColorRGBA "{r: 1.0, g: 0.4, b: 0.0, a: 1.0}"
ros2 topic pub --once /xpi_mcu/leds_effect std_msgs/msg/String "{data: 'comet 1.5'}"
ros2 topic pub --once /xpi_mcu/leds_effect std_msgs/msg/String "{data: fire_2012}"
```

* **At power-on**, before (or without) the Pi: `-DXPI_LED_EFFECT=\"rainbow_cycle\"`,
  `-DXPI_LED_RGB=0xFF6000`, `-DXPI_LED_SPEED=1.0` (default: `solid`, black = off).
* With `XPI_LED_STATUS` (on) the first LED shows the board (blue blinking = waiting for the
  agent, green = connected, red blinking = e-stop, orange = obstacle gate) and the effect runs on
  the others.
* Output: 50 frames/s (a still picture is not resent), gamma 2.2 after the brightness (0.5 looks
  half as bright), then `XPI_LED_MAX_BRIGHTNESS` (0.3) as a current cap.
* Data in through a 3.3 -> 5 V level shifter (or the first LED at ~4.5 V) on long strips.

### GPIO and ADC
| Flags | Topic | |
|---|---|---|
| `-DXPI_GPIO_OUT_PINS="{25,26}"` | `<node>/gpio_out` (`std_msgs/UInt32`, to the board) | Bit i drives pin i. **All outputs go low when the agent is lost** (relays, pumps); `-DXPI_GPIO_OUT_HOLD=1` keeps them. |
| `-DXPI_GPIO_IN_PINS="{4,5}"` | `<node>/gpio_in` (`std_msgs/UInt32`) | Pull-up inputs, debounced (20 ms), bit i = pin i; on every change and once a second. |
| `-DXPI_ADC_PINS="{35,36}"` | `<node>/adc` (`std_msgs/Float32MultiArray`) | Volts at the pin, smoothed, `XPI_ADC_HZ` (10). ESP32: ADC1 pins only with Wi-Fi. |

```bash
ros2 topic pub --once /xpi_mcu/gpio_out std_msgs/msg/UInt32 "{data: 1}"    # first output high
```

### Examples (built by CI)
Two environments in `platformio.ini` show the modules together; copy one and change the pins:

* **`example_esp32_rover`** (ESP32 DevKit, USB serial at 921600): stop button, MPU6050 + Madgwick,
  HC-SR04 with the obstacle gate (stop at 25 cm, slow from 60 cm), two pan / tilt servos, an
  8-LED strip (status LED + a red `larson_scanner` from power-on), one relay output, one bumper
  input, one analog channel. Agent: `-b 921600`.
* **`example_pico_arm`** (Pico, USB): 6 servos on a PCA9685 with a 90 deg/s rate limit, BNO055,
  VL53L0X, a 12-LED strip and two limit-switch inputs; open-loop motors.

```bash
pio run -e example_esp32_rover -t upload
```

### micro-ROS limits
The firmware is built for up to 10 publishers and 6 subscriptions (`xpi.meta`), enough for every
module at once. The micro-ROS library is compiled once per build environment: after changing a
`.meta` file run `pio run -e <env> -t clean_libmicroros`. The build stops with a clear message if
the library was built with smaller limits than the modules need.

## 📶 USB serial or Wi-Fi
* **USB serial** (default): simplest and the most robust; the agent runs with
  `serial --dev /dev/ttyUSB0 -b 115200` (boards with a USB-serial chip: ESP32 DevKit, S3 "UART"
  port, C3 DevKitM-1) or `/dev/ttyACM0` (Pico, `esp32s3_usb`, `esp32c3_usb`).
  `/dev/serial/by-id/...` keeps its name when other USB-serial devices are plugged in.
* **Wi-Fi (ESP32):** the agent listens on UDP 8888 (`command: udp4 --port 8888` in
  `docker-compose.yml`). The micro-ROS agent has no authentication: anything on the network can
  publish through it, motor commands included. Use it on a trusted network, or limit UDP 8888 in
  the Pi's firewall to the board's address. Expect occasional lost packets; the watchdog stops
  the motors if commands stop arriving.

## 🧪 Tests
The board-independent logic is in `firmware/xpi_mcu/lib/xpi_core` and tested on the PC with
`pio test -e native`: quadrature decoding, speed estimate, PID, watchdog, reconnection and battery
(`xpi_core.h`); Madgwick filter, gyro bias, MPU6050 / BNO055 conversions, median, EMA, debounce,
HC-SR04 timing, obstacle gate, servo pulse and rate limit, PCA9685 and LED colour maths
(`xpi_filters.h`); the LED effects, their clock and the output table (`xpi_led_fx.h`).
CI runs these tests and builds every board.

## ✅ Verification
1. `docker logs xpi-micro-ros-agent` shows `session established` and the publishers being created.
2. `ros2 topic list | grep xpi_mcu` lists the topics above.
3. `ros2 topic pub -r 10 /xpi_mcu/motor_a/cmd std_msgs/msg/Float32 "{data: 0.3}"` turns motor A;
   stop the command and the motor stops within half a second.
4. Press the stop button while it runs: the motor stops at once, `/xpi_mcu/estop` says `true`.
