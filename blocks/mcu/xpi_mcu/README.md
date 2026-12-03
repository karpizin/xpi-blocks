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
| Stop button (to GND), off by default | 21 | 15 | |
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
* Stop button: enable it with `-DXPI_PIN_ESTOP=21` (pin from the tables). Normally closed to GND, so a broken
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
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | from the board | 1 Hz: uptime, agent reconnects, battery, e-stop, longest gap between control steps, encoder errors. |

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
The board-independent logic (quadrature decoding, speed estimate, PID, watchdog, reconnection,
battery) is in `firmware/xpi_mcu/lib/xpi_core` and tested on the PC: `pio test -e native`.
CI runs these tests and builds every board.

## ✅ Verification
1. `docker logs xpi-micro-ros-agent` shows `session established` and the publishers being created.
2. `ros2 topic list | grep xpi_mcu` lists the topics above.
3. `ros2 topic pub -r 10 /xpi_mcu/motor_a/cmd std_msgs/msg/Float32 "{data: 0.3}"` turns motor A;
   stop the command and the motor stops within half a second.
4. Press the stop button while it runs: the motor stops at once, `/xpi_mcu/estop` says `true`.
