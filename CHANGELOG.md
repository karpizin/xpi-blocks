# Changelog

## 0.6.0 — 2026-12-06

Docker image: `ghcr.io/karpizin/xpi-blocks:0.6.0`. Safer actuators and nodes that recover:
motor, ESC and servo drivers are lifecycle nodes with a guaranteed stop, the emergency stop
deactivates them even when the mux has died, ESCs on a PCA9685 or a GPIO pin get a command
watchdog, launch files restart nodes that exit and serial devices come back after a USB
replug. New `xpi_doctor` finds what is wired to the Pi and names the block for it. Sensor fixes
found by datasheet and coverage tests (LM75A below 0 C, HDC1080, BH1750, IP5306), one LLM / VLM
request at a time, `pip-audit` in CI, and docs reviewed against the code (4355 Python tests).

### ⚠️ Upgrading from 0.5
- **Launch files restart nodes** (`respawn`, default `true`): a node that exits starts again
  after 3 s, and a node whose hardware is missing logs its error every 3 s instead of once.
  `respawn:=false` gives the 0.5 behaviour.
- **Actuators are lifecycle nodes** (`tb6612_driver_node`, `l298_driver_node`, `vnh2sp30_node`,
  `pca9685_motor_node`, `esc_driver`, `pca9685_node`, `direct_servo_node`). With the default
  `autostart:=true` they start as before, but: TB6612 STBY and VNH2SP30 EN go high only when
  active; `pca9685_node` turns every channel off when configured, deactivated or stopped
  (servos go limp; `hold_on_deactivate:=true` keeps them); `direct_servo_node` moves to
  `initial_value` on activate; commands while inactive are dropped.
- **`rover_tb6612.launch.py` starts `estop_lifecycle_manager`**: the motor driver is inactive
  until the mux runs and reports a released e-stop, while the e-stop holds and when the mux is
  silent for 1 s. A rover started without the mux no longer drives; `estop_manager:=false` for
  the old behaviour. New ROS dependency of `xpi_actuators`: `lifecycle_msgs` (`rosdep install`).
- **Missing hardware stops more nodes** (exit code 1, one error): BH1750, MAX44009, SW6106,
  OPT3001, TCS34725, TSL2561, HDC1080, IP5306, PCA9685 (servo, motor), ESC, the LTE modem, RTK
  GPS, mouse, Modbus RTU (also an invalid `register_map`) and `serial_bridge` with an unknown
  `mode`. Use `mock_hardware:=true` to run without the device.
- **BNO055, MPU9250, MCP23017, PMW3901**: `mock_hardware` defaults to `false`; without the driver
  library the node stops and names the package to install (it published simulated data before).
- **Values that change**: BH1750 High Resolution Mode 2 reads half of what 0.5 published (0.5
  was twice the real light); LM75A in 0.125 C steps and correct below 0 C; IP5306 level in the
  chip's LED steps (1.0 / 0.75 / 0.5 / 0.25 / 0.0) and voltage NaN instead of a fixed 3.7 V.
- **W25Qxx** refuses a write that crosses a 256-byte page (it overwrote the start of the page).
- **Sonar analyzers, `vlm_observer`**: an interval or trigger is skipped while the previous LLM /
  VLM request is still running.

### Added
- **`estop_lifecycle_manager_node`: the e-stop deactivates the drivers.** The mux stopped only
  its own output, so a mux that died with the stop pressed (or a driver fed from another topic)
  left the motors to their command timeouts. The new node, next to the mux, deactivates the
  listed lifecycle drivers (`managed_nodes`) through `change_state` while the e-stop holds,
  while the mux output (`cmd_vel_safe`) is silent for `heartbeat_timeout` s, and before the mux
  has reported its state; it activates them again on release (`reactivate_on_release`). It
  checks their state every `check_period` s, so a respawned driver that came back active is
  deactivated again. `~/drivers_active` reports the result. `rover_tb6612.launch.py` starts it
  for the motor driver (`estop_manager:=false` to leave it out); its own launch file is
  `estop_lifecycle_manager.launch.py`.
- **`pca9685_node`: command watchdog.** An ESC on a PCA9685 channel (as the servo block's README
  suggests) kept its last throttle when the commands stopped, so a crashed controller or a lost
  link left the motor running. `cmd_timeout` (s, default 0 = off: a servo is often set once),
  `watched_channels` (default all) and `failsafe_value` (duty, default NaN = channel off): a
  watched channel without a command for `cmd_timeout` goes to the failsafe value, also on
  `deactivate` when `hold_on_deactivate` keeps the servos. Launch arguments of the same names;
  the README's ESC example now sets them.
- **Lifecycle actuators** ([guide](docs/ACTUATOR_LIFECYCLE.md)): `tb6612_driver_node`,
  `l298_driver_node`, `vnh2sp30_node`, `pca9685_motor_node`, `esc_driver`, `pca9685_node` and
  `direct_servo_node` are ROS 2 managed nodes on a shared base, `xpi_commons.actuator.ActuatorNode`.
  `configure` opens the hardware with every output stopped and disabled, `activate` enables it
  and accepts commands, `deactivate` stops and disables before anything else (a failing stop is
  an error, and the error handling stops, disables and closes again), `cleanup` / `shutdown`
  close it. Commands while not active are dropped with one warning. `autostart` (default true)
  configures and activates at start, so launch files and `ros2 run` work as before;
  `autostart:=false` waits for `ros2 lifecycle set` or a lifecycle manager. Launch files take
  `autostart`.
  - Changes you may notice: TB6612 STBY and VNH2SP30 EN go high on activate (were high from the
    start); `pca9685_node` turns every channel off when configured and when deactivated or
    stopped (servos go limp; `hold_on_deactivate:=true` keeps them in place when deactivated;
    the chip used to keep its pulses after the node exited); `direct_servo_node` moves to
    `initial_value` on activate; `pca9685_node`, `pca9685_motor_node` and `esc_driver` stop at
    start when their hardware is missing (they used to log an error and run without it).
- **Direct GPIO servo command watchdog**: `cmd_timeout` (default 0 = off) and `failsafe_value`
  (default NaN = release, no pulses): an ESC on a GPIO pin stops when its commands stop; also on
  deactivate with `hold_on_deactivate`. Launch arguments.
- **xpi_doctor** (`ros2 run xpi_tools xpi_doctor`): checks the computer (I2C / SPI / GPIO / UART
  device nodes, `config.txt`, the serial console, permissions, ROS 2, Python modules), scans I2C
  buses, serial ports and 1-Wire, and names the block to start for each device. I2C chips are told
  apart by their ID registers from a knowledge base of about 60 chips (blocks and the usual
  look-alikes); serial devices by their frames with a correct checksum (NMEA, UBX, RTCM 3, LD19,
  Benewake, Plantower, HLK radars, CRSF, SBUS, Meshtastic, micro-ROS, AT modems) and the USB
  adapter. `--ai <client>` adds an LLM step for what the rules cannot decide: it reasons over the
  evidence, may ask for more register reads and answers with a device, a block of this repository
  and its confidence. `identify` works without the hardware, from register values or bytes.
  Nothing writes data to a device; addresses where a chip acts on any write (PCF8574, MCP4725,
  TCA9548A, HT16K33) get plain reads only unless `--deep`; serial ports are only listened to.

### Changed
- **Launch files restart nodes that exit**: every node in the 120 launch files is started again
  3 s after it exits (a crash, a lost device), so the robot does not lose the function until
  someone restarts it. `respawn:=false` turns it off (the old behaviour). A node whose hardware
  is missing is retried every 3 s and logs its error each time; rviz2 is not restarted.

### Fixed
- A node whose hardware error was not logged (`get_smbus` raises without logging) no longer exits
  with code 1 in silence: `run_node` logs it.
- Tests: `rclpy.lifecycle` in the rclpy stub (Humble's state machine: an exception in a
  transition is ERROR and runs `on_error`, an impossible transition raises).
- **LM75A: temperatures below 0 C were published as +100 to +128 C** (the sign of the 9-bit value
  was removed with 256 instead of 512: -10 C came out as +118 C). The register is now decoded as
  the datasheet's 11-bit two's complement value, 0.125 C steps on the LM75A (0.5 C before; the
  older 9-bit LM75 reads the same as before). Tested against the datasheet's example codes.
- **HDC1080 rewritten after the datasheet.** Each reading wrote the register pointer again
  (`read_i2c_block_data`), which restarts the conversion, and the chip does not acknowledge reads
  while converting: the node most likely never read a value. It now triggers once and reads the
  4 bytes with a plain I2C read. The configuration register is written as 16 bits, the chip IDs
  are checked at start (another chip at 0x40 is refused). Without its bus it published 22.5 C and
  45 % as if measured; now it stops with an error, like every node (`mock_hardware:=true` for
  simulated data). New parameters `mock_hardware`, `frame_id`.
- **IP5306 made data up:** without its chip it published 0 % (an empty battery), with it the raw
  register (`0xC0` became 192 %), and always a fixed 3.7 V. The level is now the chip's four LED
  steps (1.0 / 0.75 / 0.5 / 0.25 / 0.0), the voltage NaN (not reported), a missing chip stops the
  node, a read error publishes nothing. New parameter `mock_hardware`.
- `test_no_silent_mock` covered only nodes with a `mock_hardware` parameter, which is how HDC1080
  and IP5306 got past it. It now covers every node that opens an I2C bus, a serial port, SPI or
  GPIO itself (88 nodes instead of 74), blocks `smbus2.SMBus` as well as the shared helper, and does not count
  `/diagnostics` (the report of the missing device) as data.

- **Found by new tests** (coverage of 11 weakly tested nodes from 58 % to 97 %):
  - `mouse_node` crashed on its first message: the wheel axis was an int in `Joy.axes` (rclpy
    accepts only floats). A missing mouse now stops the node instead of leaving it idle; `mode`,
    `poll_rate` and `decay` are checked.
  - `telegram_bot`: the photo button failed in real ROS (the image is an `array.array`, which has no
    `.copy()`); padded rows and `mono8` are handled, other encodings get a clear reply. `Int32`
    actions answered "Sent" and published nothing. `allowed_users` given as strings (YAML) refused
    everyone.
  - `xpi_top` showed a `BatteryState` as a temperature (it has a `temperature` field too).
  - `serial_bridge` did not reopen a port that disappeared while running (only one missing at
    start); an unknown `mode` stops the node instead of falling back to text.
  - `w25qxx`: a write crossing a 256-byte page boundary wrapped around and overwrote the start of
    the page; it is now refused with a warning.
  - `modbus_rtu`: a missing port or an invalid `register_map` stops the node instead of a node that
    publishes nothing or `{}`.
  - `ssd1306` without luma.oled: bitmaps in mock mode crashed.

- **Hexapod simulation**: Gazebo crashed while loading the model (the URDF pointed at the
  controller file by an absolute path on one developer's Mac); the controllers are loaded with
  controller_manager's spawner (`ros2 control load_controller` failed through the ros2 daemon);
  `view_hexapod.launch.py` read a `hexapod.urdf` that does not exist. `Dockerfile.sim` adds
  Gazebo, ros2_control, xacro and RViz to the image for `docker-compose.sim.yml`. The hexapod
  docs now say what is missing: the bridge from foot targets to servos / the simulator.

- **BNO055, MPU9250, MCP23017, PMW3901 (optical flow)**: `mock_hardware` defaulted to "the driver
  library is missing", so without the library these nodes published simulated data that looked
  real. It now defaults to false like everywhere else; a missing library stops the node with the
  package to install.
- **BH1750**: the High Resolution Mode 2 modes read twice the real light (the result is in 0.5 lx
  steps); every reading sent the mode byte again (a block read with the mode as a "register"),
  restarting the measurement; one-time modes are now triggered and waited for on each reading;
  an unknown `mode` name stops the node instead of matching any attribute; `mock_hardware`.
- **BH1750, MAX44009, SW6106, OPT3001, TCS34725, TSL2561**: a missing I2C bus or chip stops the
  node with an error (exit code 1) instead of a node that runs and never publishes; SW6106 read
  errors are logged as warnings instead of debug messages.
- **Sonar trend / pattern analyzers**: one LLM request at a time. Every analysis interval (5 s,
  10 s) started a new request thread without waiting for the previous one; with a slow local
  model and the 120 s LLM timeout that was up to 24 requests at once. An interval is now skipped
  while a request is running.
- **vlm_observer**: one VLM request at a time. The "processing" flag was set inside the request
  thread, so a timer tick and a `~/trigger` right after it started two requests in parallel (the
  race fixed in audio_analyzer in 0.5). The request slot is now taken before the thread starts
  and freed when the request ends or fails; threads are daemons.
- **Serial devices reconnect**: GPS, RTK GPS, Benewake LiDARs (`tf_serial`), HLK mmWave radars,
  PMS5003, BMV080 (Modbus), SEN0682 dToF, DWM1001 UWB, the LTE modem and HC-12 reopen their port
  after the USB adapter is unplugged and plugged in again (they logged a warning every few
  seconds and stayed silent until restarted). New `xpi_commons.serial_port.ReconnectingSerial`:
  on an I/O error it closes the port, logs once and reopens it every second; devices that
  restart with their defaults are configured again (Benewake frame rate, radar tracking mode,
  PMS5003 sleep state, BMV080 measurement settings, SEN0682 frame mode, modem setup).
- **LTE modem, RTK GPS**: a missing serial port at start stops the node (exit code 1) instead of
  a node that never publishes; an SMS while the modem is disconnected is reported as not sent.
- Tests: the rclpy stub enforces rclpy's "one severity per log call site" rule (it found a helper
  that logged both warnings and info from one line and crashed the node on reconnect).

### Documentation
- Reviewed against the code: a platform table (Humble, Jazzy, Kilted, Lyrical and their end of
  life) and the Pi 5 route in ROADMAP; MANUAL_INSTALLATION, DEPLOYMENT_DOCKER, ARCHITECTURE,
  STATUS_INDICATION_SYSTEM, SIMULATION_DESKTOP, TESTING and the MCP docs rewritten; idea and
  strategy docs say what is done; parameter tables for 45 nodes in their block READMEs; new
  READMEs for whisper_stt, audio_analyzer and meshtastic; `tests/test_blocks_index.py` checks
  that every block README is in BLOCKS_INDEX.

### Security
- CI checks the Python locks with `pip-audit` (`scripts/audit-python-deps.py`): a known
  vulnerability fails the build unless its exact version is listed with the reason in
  `requirements-audit-exceptions.txt`. Accepted for now: Pillow 12.3.0, filelock 4.1.0 (the fixed
  releases need Python 3.11; Humble is 3.10), setuptools 79.0.1 (colcon-core requires < 80) and
  protobuf 4.25.9 (mediapipe requires < 5).

## 0.5.0 — 2026-12-04

Docker image: `ghcr.io/karpizin/xpi-blocks:0.5.0`. `/diagnostics` and threshold alerts for every
sensor, the timing-critical GPIO blocks in C++ (HC-SR04, TCS3200, L298 stepper, wheel odometry),
a micro-ROS firmware for ESP32 / Pico motor boards, an LED simulator in the browser with 123
effects and matrix panels, mmWave radars as cmd_vel safety inputs, sensor calibration that
survives restarts (BNO055, HX711, magnetometers, IMU gyro bias), the official YAMNet model with
a checksum, and many sensor fixes found by datasheet and bad-input tests (3824 Python tests,
77 C++ tests).

### ⚠️ Upgrading from 0.4
- **Build `xpi_realtime`**: `sonar.launch.py`, `tcs3200.launch.py`, `diff_drive_odometry.launch.py`
  and `l298.launch.py driver_mode:=stepper` now start C++ nodes (same node names, topics and
  parameters); the Python `sonar_node` and `tcs3200_node` are gone. New ROS dependencies of
  `xpi_realtime`: `diagnostic_msgs`, `nav_msgs`, `geometry_msgs`, `tf2_ros` (`rosdep install`).
- **HC-SR04**: REP 117 ranges: `+inf` when nothing is within `max_distance`, `-inf` closer than
  2 cm (`out_of_range:=max` gives the old `max_distance`); a ranging without an echo publishes
  nothing; a 3-sample median (`median_window`).
- **Wheel odometry**: the encoder counts are `~/left_ticks` / `~/right_ticks` of the odometry node
  instead of `/left_encoder/ticks`; `diff_drive_odometry_node` (Python) stays for counts from
  topics (xpi_mcu).
- **L298**: the Python `l298_driver_node` is DC only (`driver_mode:=stepper` there stops with a
  message); the stepper stops when `~/cmd_speed` is silent for `cmd_timeout` (0.5 s).
- **RC interpreter** listens on `/sbus_receiver/joy` by default (`rc_interpreter.launch.py
  receiver:=crsf|ppm` for the others).
- **YAMNet**: a model cached by 0.4 fails the new checksum and the node stops: delete
  `~/.cache/xpi/yamnet.tflite` and `yamnet_class_map.csv`, or `model_sha256:=''` for your own model.
- **LED effects**: `speed` is a multiplier of the animation clock and the pace no longer depends
  on `update_rate`; rhythmic effects are 120 BPM × speed, `fade_in` / `fade_out` last 1 s / speed,
  `battery_charge` takes its level from `~/set_level`. New output stage: `gamma` 2.2 (`gamma:=1.0`
  for the 0.4 look), perceived `brightness`, `transition_time` 0.3 s.
- **Sensors renamed or tightened**: `qmc5883l` `declination` (rad) → `declination_deg`;
  `vl53l1x` `mode` → `distance_mode`; `mpu9250` `~/mag` in the IMU's axes; the MAX17048 launch
  file names the node `max17048` (topics `/max17048/...`); no target is `+inf` for VL53L1X,
  Benewake LiDARs and APDS-9960 (its proximity was backwards); `gps_node` publishes NaN without a
  fix; `+inf` / `-inf` count as beyond alert limits.
- **Missing hardware stops the node** with one error instead of idling or inventing data (BME680,
  INA219, MAX17048, TSL2591, HTU21D, AS7341, CCS811, SGP30, PN532, EEPROM, MCP4725, TFT, PIR,
  RCWL-0516, VL53L1X, GPS, ...): use `mock_hardware:=true` to run without it.
- **Every sensor node publishes `/diagnostics`** once per second (`diagnostics:=false` turns it off).
- **Stricter commands**: `mcp23017` `~/set_output` takes `pin:0|1`; `esc_driver` refuses
  `stop_value` outside [-1, 1] and `timeout <= 0`; NaN commands are dropped (DAC, ESC, bargraph);
  `lte_modem` phone numbers are digits and `+` only.
- **meshtastic**: the position goes out at most every `telemetry_period` (30 s).
- **A second Ctrl-C** during shutdown is ignored (`XPI_KEEP_SIGINT=1` for the old behaviour).
- **New dependency**: `adafruit-circuitpython-mlx90640` (in the locks and the image).

- **LED simulator in the browser** (`led_web_preview_node`, `led_simulator.launch.py`): shows
  what `ws2812_driver` puts on the LEDs as a strip, ring or matrix (with the driver's own matrix
  wiring) and works as a remote (effect, speed, colour, brightness, text, level). With the driver
  in `mock_hardware` mode no strip is needed. Audio for the reactive effects: a synthetic test
  song (`lib/synthetic_audio.py`) or the browser microphone. Token and origin checks as
  web_joystick.
- `ws2812_driver`: new topics `~/pixels` (frames after brightness, gamma and the current limit, at
  `preview_rate`, only while subscribed; `preview_topic` `''` = off), `~/layout` and `~/state`
  (latched JSON).
- `xpi_commons.web_access`: the token / Origin / bind-address checks of web pages, shared by
  web_joystick and led_web_preview.

- **L298 / L293 stepper in C++**: `l298_stepper_node` (xpi_realtime) replaces the stepper mode of
  the Python `l298_driver_node`, which stepped from a Python thread with `time.sleep` (jitter,
  no ramp). Same topics and parameter names; new: real-time step thread, acceleration ramp,
  `wave` / `full` / `half` sequences, enable lines on only while moving, `~/position`.
  `l298.launch.py driver_mode:=stepper` starts it under the old name. The Python node keeps the
  DC mode; `driver_mode:=stepper` there now says where the stepper went. Fixed on the way:
  `l298.launch.py driver_mode:=dc_dual` passed the PWM pins as the string `'None'`, which
  failed on real hardware (mock mode only logged an error).
- Stepper nodes (`a4988`, `unipolar`, `l298`): `cmd_timeout` stops continuous rotation when
  `~/cmd_speed` goes silent; default 0.5 s for L298 (as the Python mode had), 0 (off) for the others.

- **HC-SR04 sonar in C++**: `sonar_node` (xpi_realtime) replaces the Python node, which timed the
  echo with gpiozero in Python callbacks (0.1 ms of latency = 1.7 cm). Both echo edges now carry
  kernel timestamps (libgpiod). Same launch file, node name, topics and parameters (temperature
  and humidity compensation, `~/alert`, `/diagnostics`). Changed: REP 117 — `+inf` for nothing
  within `max_distance` and `-inf` closer than 2 cm (`out_of_range:=max` gives the old
  `max_distance`); a ranging without an echo pulse publishes nothing instead of a stale value;
  `median_window` (3) filters single bad echoes; at most one ranging per 60 ms (datasheet).

- **TCS3200 colour sensor in C++**: `tcs3200_node` (xpi_realtime) replaces the Python node, which
  counted pulses in gpiozero callbacks over the sample window (off by a whole pulse: ±20 % at
  50 Hz / 100 ms). Each filter's frequency now comes from the kernel timestamps of its rising
  edges. Same launch file, node name, topics and parameters; `/diagnostics` (dark sensor = ERROR);
  `~/color` stays zero while the clear channel is dark; the LEDs go off at exit.
- xpi_realtime GPIO: edge inputs can report rising or falling edges only (`Edge::kRising`).

- **Wheel odometry in C++**: `wheel_odometry_node` (xpi_realtime) reads both wheel encoders from
  kernel edge events and publishes `/odom` and the TF. The wheel speeds come from the edge
  timestamps: with two `rotary_encoder_node`s and the Python odometry the `~/ticks` topics and the
  odometry timer were not in step, so a period saw 0, 1 or 2 new counts and the twist jumped.
  `diff_drive_odometry.launch.py` now starts the C++ node (same parameters, name
  `diff_drive_odometry`; the counts are on `~/left_ticks` / `~/right_ticks` instead of
  `/left_encoder/ticks`). `diff_drive_odometry_node` (Python) stays for counts from topics
  (xpi_mcu).

- RC interpreter: the default `input_joy_topic` is `/sbus_receiver/joy`, the topic of
  `sbus.launch.py` (it was `/sbus_receiver_node/joy`, so the two launch-file setups did not
  connect). New `rc_interpreter.launch.py receiver:=sbus|crsf|ppm`; a test checks that it and the
  default match the receivers' launch files.
- **Documentation refresh**: `NEXT_KEY_TASKS.md` rewritten as the open work (hardware checks incl.
  the micro-ROS firmware, executor blocking, swarm message authentication, CI time, LED ideas);
  `CAPABILITIES.md` and `BLOCKS_INDEX.md` describe the LED library (123 effects, 2D, smooth output)
  and the microcontroller modules; the LED effects catalog lists exactly the implemented effects
  (5 were missing, 2 marked done did not exist, 2 rows were merged into one line) with a test that
  keeps it so; the WS2812 README's outdated checklist became a group table; MAX471 / KY-013:
  working commands and the real topic names (`/analog_sensor_interpreter/...`); RC interpreter:
  quick start, topics, parameters.

- `yamnet_node`: the model now comes from Google's MediaPipe model zoo (version 1 pinned) and its
  SHA-256 is checked (`model_url`, `model_sha256`; `''` = your own model). It used to be fetched
  from an unofficial repository without any check, with the class map from `tensorflow/models`
  master; the labels are now read from the model itself. A model already in the cache that
  fails the check stops the node with what to do (delete it or set `model_sha256:=''`).
- **Tests for the least covered nodes** (yamnet 5 → 95 %, whisper_stt 6 → 91 %, audio_analyzer
  6 → 97 %, consensus_engine 32 → 100 %, lte_modem 34 → 95 %, gps_rtk 38 → 94 %, ntrip_client
  44 → 88 %, meshtastic 42 / 58 → 94 %; all tests 85 → 87 %), on fakes: ML models and audio
  devices, a scripted AT modem, real UBX frames through pyubx2, a local NTRIP caster. Bugs found
  and fixed:
  - `gps_rtk_node` never worked with pyubx2 1.4: the rate configuration raised TypeError (no
    message mode), which skipped the reader thread; and the positions were scaled twice (pyubx2
    already gives degrees): every fix came out at about 0 N 0 E, the heading 100 000 times
    too small. The reader thread also stops now and backs off on serial errors.
  - `lte_modem_node`: SMS were never sent (`AT+CMGS virtual "..."`); the network type was never
    published (`+CNSMOD` answers a number, not "4G"); a phone number could inject AT commands
    (now digits and + only); control characters are stripped from the text, 160 characters max.
  - `meshtastic_bridge_node`: the GPS position went over LoRa with every fix (e.g. 10 per
    second); now at most every `telemetry_period` (30 s), no NaN. The vote quorum counts only
    robots heard within `neighbor_timeout` (600 s).
  - `consensus_engine`: division by zero with no nodes, TypeError on list / object votes,
    proposals without a quorum kept for ever (now 5 min), equal ids for two proposals in a second.
  - `audio_analyzer_node`: a burst of loud levels started several recordings of one sound.
  - `whisper_stt_node`: a capture error looped at full speed logging; the thread now stops on
    shutdown. `yamnet_node`: shutdown crashed without an audio device; a class map shorter than
    the model crashed the audio callback. `ntrip_client_node`: shutdown waited for a 10 s socket
    timeout.
- **Bad-input test for every actuator** (`tests/test_actuator_inputs.py`): each subscription of
  each xpi_actuators / xpi_hci node, in each of its modes, gets NaN / inf, long strings and
  arrays and odd strings; no programming error may escape a callback, no NaN may be published,
  timers keep running, `destroy_node()` completes. It found: `tft_display` `~/cmd` raised AttributeError on JSON
  that is not an object (`5`, `1.5`) and accepted any x / y / color, now validated with a
  warning; `mcp23017` `~/set_output` logged parse errors as errors and accepted any state
  (`0:5`), now `pin:state` with state 0 or 1, else a warning; `buzzer` stopped a melody on an
  empty note (`a,,b`) and divided by zero on `b=0`.
- **NaN-safe outputs.** `xpi_commons.numeric.clamp_finite(value, lo, hi, default)`: the
  `max(lo, min(hi, x))` pattern let NaN through or turned it into full scale. `mcp4725` put out
  VCC on NaN; now non-finite commands are dropped with a warning (the
  output keeps its last value). `esc_driver` passed NaN to gpiozero; now NaN / inf stop the motor
  at once and do not feed the watchdog. `ht16k33` `~/set_level` no longer raises on NaN.
- `esc_driver`: the command timeout runs on `time.monotonic()` (a wall-clock jump no longer
  delays the stop); `stop_value` outside [-1, 1] and `timeout <= 0` are configuration errors.
- **Matrix effects** for LED panels (WS2812 driver in matrix mode): `fire_2d` (Fire2012 per
  column, `fire_cooling` / `fire_sparking`), `plasma_2d`, `rain_2d` (digital rain down the
  columns), `text_scroll` (own 5x7 font with Latin and Cyrillic; `~/set_text`, parameter
  `text`), `equalizer` (bars with falling peaks from `/audio/spectrum`, parameter
  `spectrum_topic`) and `clock` (HH:MM in 3x5 digits, one or two lines, or scrolling).
  `LedEffects(n, width, height)`; on a plain strip the 2D effects run as a 1-row matrix.
- `beat_detector_node` publishes `/audio/spectrum` (`spectrum_bands` log-spaced bands 60 Hz -
  16 kHz, 0..1 with auto-gain; `spectrum_rate`, `spectrum_window`; `0` bands = off).
- LED effects that drew the wrong thing: `rhythmic_alternating` lit one LED instead of every
  second one (`clear()` inside the loop); `sos` cut the second S to one dot, and `sos` /
  `morse_code` now use standard Morse timing (`morse_code` showed dashes as short as dots);
  `heartbeat` lost its P / T / dip in any colour but red; `fade_to_black` turned every channel
  at 10 or below black at once (dim colours vanished) - it now takes at least 1 per call and
  keeps the rest; `matrix` drops now run along the strip with a green tail (they died after
  one step); `fire_2012` takes `fire_cooling` / `fire_sparking` (driver parameters, also at
  run time).
- **LED effects run on a clock, speed is a multiplier** (WS2812 driver, `lib/led_effects`).
  The pace no longer depends on `update_rate`: time-based effects read an animation clock, the
  others (positions, fades, sparks, fire) advance in ticks of 1/30 s of effect time, so at
  speed 1.0 they look as they did at the old default 30 fps; a higher `update_rate` is now
  smoother instead of faster. `speed` is the same everywhere: a multiplier of that clock (0 =
  frozen, negative = backwards), limited to +-100.
  **Changed meaning:** the rhythmic effects are 120 BPM x speed (speed was the BPM);
  `fade_in` / `fade_out` last 1 s / speed (speed was the duration); `battery_charge` takes its
  level from the new `~/set_level` (0..1; speed was the percentage). `color_wipe`,
  `reverse_wipe` and `wipe_random` no longer leave gaps at high speed.
- WS2812 driver output stage: `gamma` (default 2.2; `1.0` = the previous look), perceived
  `brightness` 0..1 and `~/set_brightness` (ramped), `transition_time` (default 0.3 s) cross-fade
  between effects. `effect_names()` no longer lists the helper `names`.

- xpi_mcu firmware: **LED effects on the board** (`lib/xpi_core/xpi_led_fx.h`): `solid`, `off`,
  `blink`, `breathe`, `static_rainbow`, `rainbow_cycle`, `comet`, `larson_scanner`,
  `theater_chase`, `color_wipe`, `sparkle`, `fire_2012`, with the names and the clock of the Pi's
  driver (speed multiplier, frame-rate independent). `<node>/leds_effect` (`"comet 1.5"`) picks
  the effect, `<node>/leds` the colour and brightness; the animation runs without the Pi;
  `XPI_LED_EFFECT` / `XPI_LED_RGB` / `XPI_LED_SPEED` set it at power-on. Gamma 2.2 with the
  brightness before it and `XPI_LED_MAX_BRIGHTNESS` as a cap after it. 14 host tests.
- `run_node`: a second Ctrl-C while a node shuts down is ignored. `ros2 launch` forwards the
  SIGINT the terminal already sent to every process, so each node got two, and the second raised
  KeyboardInterrupt inside `destroy_node` (a traceback per node, and a cleanup that could be
  cut short). Python's Ctrl-C handler is back afterwards; `XPI_KEEP_SIGINT=1` keeps the old
  behaviour to break out of a hanging cleanup.

- WS2812 driver / LED effects survive bad input: NaN or inf on `~/set_speed` made 78 of the 118
  effects raise on every frame and stopped the driver's timer; it is now ignored (logged), and
  the effect library itself treats a non-finite speed as 0 and a non-finite colour channel as 0.
  NaN on `~/set_color` raised in the callback: ignored; channels outside 0..1 are clamped.
  A negative speed crashed `fire` / `blue_fire` (negative `randint` range). Speed is limited to
  +-1000 (a huge value made `meteor_rain` loop for seconds per frame). `initial_speed` /
  `initial_color` are checked at start (invalid configuration instead of a crash later).

- **micro-ROS smart block for ESP32 and Raspberry Pi Pico** (`firmware/xpi_mcu`,
  `blocks/mcu/xpi_mcu`): PlatformIO firmware (ESP32 USB serial or Wi-Fi, Pico, Pico 2) for two DC
  motors (TB6612 / L298N / DRV8833-style drivers) with quadrature encoders on interrupts, a
  100 Hz feed-forward + PI speed loop, an emergency-stop button, a battery divider and
  `/diagnostics`. Topics fit the existing blocks: `diff_drive_node` drives it, the encoder counts
  feed `diff_drive_odometry_node`, the button latches `cmd_vel_mux_node`. On the board: command
  watchdog, motors stop when the agent is lost, re-arm only after zero commands, reconnection.
  `rover_mcu.launch.py`, a `micro-ros-agent` service (profile `mcu`) in `docker-compose.yml`,
  host tests of the board-independent logic (`pio test -e native`) and a CI job that builds every
  board.
- xpi_mcu firmware for the **ESP32-S3** and **ESP32-C3**: builds over the USB-serial chip, native
  USB (C3 SuperMini, S3 "USB" port) and Wi-Fi; pins for each chip (the C3 defaults to a two-PWM
  driver for its few GPIOs); `/diagnostics` names the chip; CI builds all of them.
- xpi_mcu **peripheral modules**, each behind a build flag and running on the micro-ROS side
  (never in the control loop): IMU (MPU6050 with a Madgwick filter and gyro-bias calibration on
  the board, or BNO055 fusion) -> `sensor_msgs/Imu`; range (HC-SR04 timed by interrupts, or
  VL53L0X; median filter) -> `sensor_msgs/Range`, with an **obstacle gate** in the control loop
  (no forward motion closer than STOP, slower up to SLOW, turning and reversing allowed, stale
  sensor = obstacle); servos on pins or a PCA9685 with a rate limit; a WS2812 strip with a status
  LED; GPIO outputs (off when the agent is lost), debounced inputs and ADC channels. Two example
  environments (`example_esp32_rover`, `example_pico_arm`); the build refuses a micro-ROS library
  compiled with too few publishers / subscriptions; 17 more host tests for the filters.
- `run_node` everywhere: the GPS, MAX17048, Benewake (TF-Luna / TFmini / TF02 / TF03), MLX90640 and
  SEN0682 nodes stop quietly on Ctrl-C / `ros2 launch` and exit 1 with one line on a bad
  configuration. `run_node` also treats a parameter of the wrong type (`refresh_rate:=7` for a
  float) or one rejected by its range as a configuration error instead of a traceback, and logs
  under the executable's node name (`tfmini_plus_node`, not `tf_serial_node`).
- CI: the arm64 image build no longer fails at random under QEMU (`CMAKE_LIBRARY_ARCHITECTURE`
  passed to CMake instead of detected; one clean retry of the build; `dpkg --audit` after rosdep);
  apt, `rosdep update` and the ROS setup step retry network errors; a failed upload to the GitHub
  Actions cache (HTTP 504) no longer fails a successful build.

- **BME280 pressure was wrong on real hardware** (about −2.8 MPa for a normal atmosphere): the
  last step of the compensation divided by 2^33 and 2^5 instead of Bosch's 2^31 and 2^15. The
  mock mode does not use the formula, so it went unnoticed; `~/altitude` was wrong with it. Now
  checked against the datasheet example (100653.27 Pa).
- Tests against datasheet examples / reference code for BME280 (temperature, pressure, humidity
  vs Bosch's integer code, calibration unpacking), BMP085, TSL2561, TCS34725, APDS-9960 and every
  `analog_sensor_interpreter` type. Fixes found by them: TSL2561 read 0 lux for light without
  infrared (LEDs); `soil_moisture` gave nonsense for capacitive probes (dry voltage above wet);
  an LDR or HR202 at the top of the divider read as darkness / 0 % instead of bright / wet;
  APDS-9960 proximity was mapped backwards (a hand on the sensor read as far away; now `+inf`
  for nothing in front). APDS-9960 also gets `mock_hardware` and a clear error without hardware.

- Tests for the L298 driver (DC direction / PWM / limits / NaN, watchdog per motor, stop on exit,
  stepper sequence, step counts, speed timing, enable pin) and the RC chain (CRSF frames, CRC,
  resync, failsafe, port loss; RC interpreter and joy mapper). Fixes found by them:
  - **L298 stepper speed was ignored**: every `~/cmd_speed` ran at full speed (the computed
    delay was never used) and the step sleep held the lock. The enable pin is now on only while
    stepping; a bad `driver_mode` is an error instead of `rclpy.shutdown()` from the
    constructor; mock mode drives gpiozero mock pins instead of skipping the pin writes.
  - **CRSF failsafe:** with uplink LQ 0 in the link statistics the node no longer publishes the
    receiver's held / failsafe channels; signal loss is logged; channels are clamped to ±1; a
    bad CRC resyncs from the next byte; CRC warnings are throttled.
  - **RC interpreter / joy mapper:** `signal_timeout` sends one zero Twist when the input goes
    silent; NaN axes count as centred, out-of-range values are clamped; the RC interpreter
    rejects a deadzone ≥ 1. Joy mapper `axis_as_btn` bindings never worked (they were taken
    for buttons).

- MLX90640 32×24 thermal camera (`thermal_mlx90640_node`): same topics as the MI48 node (32FC1
  image, min/max, hot spot), refresh rate, emissivity per frame, flips; reads in a background
  thread (the Adafruit library's maths is pure Python, ~1–2 frames/s on a Pi 4/5). The MI48 node
  and it share `thermal_image.py`. test_docs also counts topics created by a node's helper modules.

- DFRobot SEN0682 64×8 dToF solid-state LiDAR (`dtof64x8_node`): organized PointCloud2, 32FC1
  depth image, LaserScan (64 beams over 120°, height band) and nearest obstacle as Range;
  configurable axes and range limits; frames triggered in a background thread. Protocol in
  `dtof64x8.py`, with a simulated sensor that goes through the same serial code.

- MAX17048: charging / discharging / full status, `~/charge_rate` (%/h), `~/time_to_empty` and
  `~/time_to_full`, and the chip's own alert (`low_soc_alert` 1..32 %, optional voltage limits)
  as a latched `~/low_battery`. Own register driver (`max17048.py`) on smbus instead of Blinka;
  `i2c_bus`, `frame_id`, `location`, `mock_hardware`; a missing chip stops the node with a clear
  error. The launch file named the node `battery_gauge`, so the documented `/max17048/...`
  topics did not exist; it is `max17048` now.

- Benewake LiDARs (TFmini Plus, TF-Luna, TFmini/-S, TF02-Pro, TF03): `frame_rate` set at start
  (rounded to what the model can do), `min_strength`, no target published as `+inf`, saturated
  readings dropped, checksums checked, and each message is the median of all frames since the
  previous one — the old reader took one frame per tick, so the range lagged further and further
  behind a 100 Hz sensor. `tfmini_plus_node` and `tf_lidar_node` share one implementation
  (`benewake.py`, `tf_serial_node.py`); `tfmini_plus_node` gained `~/temp` and `model`.

- HX711: `~/calibrate` service (known weight from the `calibration_weight` parameter, settable at
  run time) computes `reference_unit`; the zero offset and `reference_unit` are saved to
  `calibration_file` (atomically) after every tare and calibration and loaded at start, so a
  scale weighs correctly without a new tare (`tare_on_start:=false` for scales that start loaded).

- GPS (`gps_node`): `~/vel` (TwistStamped, east/north), `~/speed`, `~/course` from RMC / VTG;
  fix quality in `/diagnostics` (fix and fix type, satellites used and in view, constellations,
  HDOP/VDOP/PDOP, GST error; WARN without a fix, on dead reckoning or above `max_hdop`);
  NavSatFix status SBAS/GBAS, NaN position without a fix, covariance from GST or DOP × `uere`;
  `~/time_reference` now carries the GPS time (it was empty); non-blocking reads, `mock_hardware`,
  and a missing port stops the node with a clear error. New `gnss.py`.
- SensorNode: `extra_diagnostics()` lets a node add device state (level, message, values) to
  its `/diagnostics` status.

- `xpi_commons.run.run_node()` replaces the init / spin / shutdown boilerplate in the `main()` of
  120 nodes (all packages and the hexapod project). Stopping a node from `ros2 launch` (SIGTERM)
  no longer prints a traceback; missing hardware and invalid parameters end with one fatal line
  and exit code 1 instead of a traceback; cleanup (closing a port, blanking the LCD1602 — before
  only on Ctrl-C) also runs on SIGTERM and errors; no double `rclpy.shutdown()`. A test keeps
  new nodes on it. `xpi_top` shuts down cleanly as well.

- TSL2591, HTU21D, AS7341, CCS811, SGP30, PN532 NFC reader, EEPROM, MCP4725 and the TFT display:
  a missing device or library now stops the node with one clear error (`hardware_unavailable`)
  instead of logging and idling; `mock_hardware` for each; `i2c_bus` is honoured (it was
  ignored by HTU21D, missing elsewhere); Blinka is imported only on hardware. Fixes: CCS811
  waited forever for its first sample, the EEPROM node passed `size=` to the library (a
  TypeError, so it never started), TSL2591 published 0 lux when saturated, invalid
  `gain` / `integration_time` / `display_type` were silently replaced; read errors are throttled.
### LED strips: WS2812 over SPI, current limit, matrices
- `ws2812_driver_node` drives WS2812/SK6812 strips from SPI MOSI (`strip_type: ws2812_spi`,
  `sk6812_rgbw_spi`): each data bit is three SPI bits at 2.4 MHz. Works on the Raspberry Pi 5
  (where `rpi_ws281x` does not) and without root. A frame that does not fit into the spidev buffer
  (445 RGB LEDs by default) is refused at start with the `spidev.bufsiz` to set.
- `spi_speed_hz` now defaults to `0` = usual for the type (APA102/SK9822 still 4 MHz).
- Current limit: `max_current_ma` dims frames whose estimated supply current is above it
  (model: `led_current_ma` per color channel, `led_idle_current_ma` per LED); the estimate is on
  `~/current_ma`.
- Matrix mode: `matrix_width` × `matrix_height` with `matrix_start`, `matrix_serpentine`,
  `matrix_vertical`. Effects run in reading order; `~/set_frame` (`sensor_msgs/Image`, any size,
  scaled) shows an image until `frame_timeout` passes. With `frame_topic:=/robot_face/eyes_image`
  the robot face appears in color on a 16×16 panel.

### mmWave radars and safety inputs for the cmd_vel mux
- New `mmwave_radar_node` (`mmwave_radar.launch.py`): Hi-Link **HLK-LD2450** (24 GHz, 3 targets,
  x/y and speed) and **HLK-LD6004** (60 GHz, 3 targets in 3D, TinyFrame) over UART.
  `~/targets` (PoseArray, x ahead / y left / z up), `~/nearest`, `~/distance`, `~/target_count`,
  and `~/stop`: true while a target is closer than `stop_distance` within `stop_angle` (plus
  `release_time`), and while no frame arrives for `data_timeout`. Sends LD2450 multi/single-target
  tracking and LD6004 side/top mounting at start. The HLK-LD2461 is not supported yet (its
  coordinate format is not documented openly).
- `cmd_vel_mux_node`: `safety_inputs` (`'name:topic:timeout'`, std_msgs/Bool). While one says true
  or is silent past its timeout the output is zero (`~/active_input` = `safety:<name>`); it
  releases by itself, unlike the emergency stop. Empty by default: nothing changes for existing
  setups.

### BNO055: calibration kept across restarts
- `bno055_node` saves the chip's calibration profile (accelerometer, gyroscope and magnetometer
  offsets and radii) to `calibration_file` (`~/.config/xpi/bno055_calibration.json`) the first
  time the status reaches 3/3/3/3, and writes it back at start: no more figure-eights after every
  power-up. `~/save_calibration` (`std_srvs/Trigger`) saves on demand; `save_calibration: false`
  turns the automatic save off, `calibration_file: ''` the file. A damaged or incomplete file is
  ignored with a warning.

### IMUs: gyro bias at start and a built-in Madgwick filter
- `mpu6050_node`, `mpu9250_node`, `bmi323_node` measure the gyro bias during the first
  `gyro_calibration_time` (2 s, the robot must stay still; movement restarts the window) and
  remove it; `~/calibrate_gyro` (`std_srvs/Trigger`) repeats it.
- Orientation from a Madgwick filter (`orientation`, `madgwick_beta`) in the Imu message:
  `mpu6050_node` adds `~/imu/data` (`~/imu/data_raw` stays without orientation), the others fill
  `~/imu`. Yaw is relative without a magnetometer; `use_magnetometer` (MPU9250, BMI323 + BMM350)
  makes it absolute. No `imu_filter_madgwick` needed.
- ⚠️ `mpu9250_node` publishes `~/mag` in the IMU's axes (`mag_axes: 'y,x,-z'`), not the AK8963's.
- Fixed: `mpu6050_node` wrote `accel_fsr` into CONFIG (0x1A, the low-pass filter) instead of
  ACCEL_CONFIG (0x1C), so the range stayed ±2 g while the scale assumed the chosen one.
- Fixed: `mpu9250_node` in mock mode reported 96 m/s² (m/s² treated as g), and published an
  identity orientation as if it were measured.
- Guide: `docs/IMU_FUSION.md`.

### Magnetometers: calibration on the robot and compass heading
- `xpi_sensors/mag_calibration.py`: hard-iron offset and soft-iron scale per axis from a turn of
  the robot (an axis not turned through, z on a floor robot, is left alone and reported), saved to
  a file; heading in degrees clockwise from north, tilt-compensated when an accelerometer is known.
- `qmc5883l_node`: `~/calibrate_mag` (`std_srvs/Trigger`, turn the robot around within
  `mag_calibration_time`), `calibration_file`, `heading_offset_deg`, `i2c_address`, `frame_id`,
  `mock_hardware`. ⚠️ `declination` (radians) is replaced by `declination_deg`.
- Fixed in `qmc5883l_node`: the field was 4x too large (3000 LSB/G used for the ±2 G range, which
  is 12000 LSB/G); a missing sensor left the node running silently instead of stopping it; the
  README promised `offset`/`scale` parameters that did not exist.
- `bmi323_node` with a BMM350: the same calibration (`~/calibrate_mag`, `mag_calibration_file`),
  calibrated `~/mag`, and `~/heading`, tilt-compensated with the BMI323's accelerometer.

### PMS5003: sleep between measurements
- `pms5003_node` `measure_interval` (s, 0 = always on as before): the sensor is put to sleep
  (fan and laser off) between measurements, woken for each, given `warmup_time` (30 s) and read
  for `measure_time` (10 s); the average is published once. A measurement every 5 minutes runs
  the sensor about 13 % of the time, stretching its ~8000 h laser life from one year to several.
  `~/sleeping` (Bool) shows the state. Needs the Pi's TX on the sensor's RX.
- The UART stream is parsed properly (resync on the header, checksum and length checked)
  instead of byte-by-byte reads that dropped frames whenever 128 bytes had piled up.
- `SensorNode.expect_data_every()`: a duty-cycled node tells the diagnostics its interval.

- SCD4x: `measurement_mode` (`periodic`, `low_power` every 30 s, `single_shot` on SCD41),
  `automatic_self_calibration` on/off, forced recalibration on `~/calibrate`, altitude and
  ambient-pressure compensation (`pressure_topic` for a live barometer). The node polls data-ready
  and publishes only new samples; reads use plain I2C transfers with CRC checks. New `scd4x.py`.

- BME280 / BME680: `~/altitude` (barometric, from `sea_level_pressure` in hPa), `~/dew_point`
  (Magnus) and `~/set_altitude` (a known altitude sets the sea-level pressure). New
  `atmosphere.py`. BME280 reads its data registers in one burst (byte-by-byte reads could mix two
  measurements). BME680: `mock_hardware`, and a missing sensor now stops the node with a clear
  error instead of leaving it running without a timer.

- INA219: energy (`~/energy`, Wh) and charge (`~/consumed_charge`, Ah) counters, `~/power`, state of
  charge in `BatteryState.percentage` (coulomb counting with `capacity_ah`, or from the voltage
  per `chemistry`), charging status, `cell_count`, services `~/reset_energy` and `~/set_full`,
  `invert_current`, `mock_hardware`; a missing INA219 stops the node with a clear error. New
  `battery.py`; the launch file exposes the new parameters.

- HC-SR04 (`sonar_node`): speed of sound from the air temperature — `temperature` parameter,
  `temperature_topic` and `humidity_topic` (gpiozero assumed 343.26 m/s, a 2.5 % error at 5 °C).
  README wiring table fixed (Trig pin).

- VL53L1X: `distance_mode` (`short` / `medium` / `long`; replaces `mode`, whose 2 was medium rather
  than long), `timing_budget_ms` with a matching inter-measurement period, region of interest
  (`roi_width`, `roi_height`, `roi_center_x`, `roi_center_y`; `field_of_view` follows it),
  `i2c_address`. Readings the sensor rejects are no longer published as distances: no target is
  `+inf` (REP 117), other failures are dropped. A missing library or sensor stops the node
  instead of silently switching to mock data.
- Alerts: `+inf` / `-inf` now count as beyond the limits (only NaN keeps the state), so a cliff
  sensor that loses the floor raises its `alert_above`. optical_flow ignores non-finite heights.

- PIR and RCWL-0516: `~/presence` (latched, on change) that stays on until there has been no
  motion for `hold_time` s, with an optional false-trigger filter (`trigger_count` onsets within
  `trigger_window`). New `presence.py`. Both nodes: `mock_hardware` with a simulated passer-by
  (PIR's mock pins never triggered), and a missing GPIO stops the node with a clear error
  (RCWL-0516 used to keep running without a publisher).
### Sensor health on /diagnostics and threshold alerts
- All 61 nodes of `xpi_sensors` now derive from `xpi_commons.sensor_node.SensorNode`, which adds,
  with no code in the nodes:
  - **`/diagnostics`** (`diagnostic_msgs/DiagnosticArray`, once per second): OK while data comes;
    WARN when the node logged warnings or errors in the last 10 s; ERROR when data stops (3x the
    usual interval, at least 3 s, or `stale_timeout`) or never came. Values: rate per topic, time
    since the last data, warning count, the last warning. Parameters `diagnostics`,
    `diagnostics_period`, `stale_timeout`. RCWL-0516 and YAMNet publish on events and are never
    stale.
  - **Threshold alerts**: `alert_source` (a topic of the node, `topic.field` for messages with
    several values), `alert_above`, `alert_below`, `alert_hysteresis` -> `~/alert`
    (`std_msgs/Bool`) with every value; usable as a relay command or a cmd_vel_mux safety input.
- Warnings are counted through a logger wrapper that registers itself with rclpy's list of
  internal callers, so `throttle_duration_sec` and `once` still see the node's own call site.
- `mcp_server_node` reads `/diagnostics`: `get_robot_state` has `sensor_health` (count of OK nodes,
  and the ones that warn, fail or stopped reporting). New parameters `diagnostics_topic`,
  `diagnostics_stale`.
- Guide: `docs/SENSOR_DIAGNOSTICS.md`.

## 0.4.0 — 2026-12-01

Docker image: `ghcr.io/karpizin/xpi-blocks:0.4.0`. An MCP server for Claude and other MCP
clients, new sensors (VL53L5CX/L8CX multizone ToF, STCC4, BMV080, BMI323 + BMM350, an 80×62
thermal camera, LTR-390, VEML7700), UWB on a real DWM1001, BLE SLAM mapping, more LED strips and
displays, an unprivileged container and MQTT over TLS (2676 tests).

### ⚠️ Upgrading from 0.3
- **Topic names of 22 launch files lost the doubled namespace**: `/scd4x/scd4x/co2` is now
  `/scd4x/co2`, `/vl53l1x/vl53l1x/range` is `/vl53l1x/range`, `/lora/lora_raw/...` is
  `/lora_raw/...` and so on (list below). Update your remaps, bag filters and dashboards.
- **The container runs the nodes as user `xpi`** (UID 1000), with the groups of the devices you
  pass in. WS2812 over `/dev/mem` needs `XPI_RUN_AS_ROOT=1`; `docker exec` is root unless
  `-u xpi`. `yamnet_node` keeps its model in `~/.cache/xpi/`.
- **MQTT**: `mqtt_bridge_node` has no `password` parameter any more (use `password_file` or
  `XPI_MQTT_PASSWORD`); a password is not sent without TLS to a broker on another machine
  (`allow_insecure_password:=true` on a trusted network).
- **WS2812**: an unknown effect name is refused instead of becoming `solid`; a wrong
  `initial_effect` stops the node. `status_indicator_node` now really reaches the strip
  (`/ws2812_strip_driver/set_*`); both strip launch files name the node `ws2812_strip_driver`.
- **TM1637**: text longer than the display scrolls instead of being cut.
- **UWB**: `uwb_ranging_node`'s `simulate` is renamed `mock_hardware`.
- **BLE SLAM**: LOCALIZATION needs a `beacons_file` with 3+ beacons; a bad `mode` or a missing file
  stops the node.
- **ADS1115**: invalid `channels`, `pga`, `data_rate` or a sweep longer than the publish period
  stop the node; a failed channel is skipped (NaN in `~/all_voltages`), not 0 V.
- **Gesture control** needs the MediaPipe hand model (`model_path`; the Docker image has it).
- **New dependencies**: `mcp>=2.3,<3`, `circuitpython-vl53lxcx`, `adafruit-circuitpython-ht16k33`
  (in the locks and the image).

### Launch files: no more doubled topic names
- ⚠️ 22 launch files ran their node with both `name='x'` and `namespace='x'`, so private topics
  came out as `/x/x/...` (e.g. `/veml6070/veml6070/uv_index_level`, `/scd4x/scd4x/co2`,
  `/aht20/aht20/temperature`, `/vl53l1x/vl53l1x/range`). The namespace is dropped: topics are now
  `/x/...`, as the READMEs and the consumers expect. This reconnects `mcp_agent` / `mcp_server`
  to CO2, temperature, humidity and UV, and `optical_flow` to `/vl53l1x/range`. Affected:
  aht20, analog_mux_4067, bno055, buzzer, hc12, hx711, lora_raw (was `/lora/lora_raw/...`, now
  `/lora_raw/...`), mcp23017, mpu9250, optical_flow, pir, rain_gauge, respeaker, scd4x, sht3x,
  tcs3200, tf_lidar, tfmini_plus, veml6070, vl53l1x, wind_vane, wind_vane_digital.
- `wind_vane_node` read `/ads1115/voltage_ch0`; the ADS1115 launch file publishes
  `/ads1115_adc/voltage_ch0`, now the default.
- `test_topic_wiring` resolves names with the launch file's namespace (and f-string topics such
  as `~/voltage_ch{ch}`), checks `mcp_server_node`'s inputs and outputs, and refuses a launch
  namespace that repeats the node name.

### The container no longer runs the nodes as root
- ⚠️ The image has a user `xpi` (UID 1000, `--build-arg XPI_UID` to change). The entrypoint
  (`docker/entrypoint.sh`) adds it to the groups of the devices passed to the container, whatever
  their numbers on the host, and runs the command as `xpi` (setpriv). Devices that belong to root
  only are reported at start. `XPI_RUN_AS_ROOT=1` keeps root, needed only for WS2812 (`/dev/mem`).
  `docker exec` is root unless `-u xpi`; the docs use `-u xpi`.
- `yamnet_node` downloaded its model into the working directory (`/xpi_ws`, not writable by
  `xpi`); it now uses `~/.cache/xpi/` (`model_path` default `~/.cache/xpi/yamnet.tflite`).

### MQTT: TLS, and no password in parameters
- ⚠️ `mqtt_bridge_node` no longer has a `password` parameter (readable by anyone with
  `ros2 param get`). The password comes from `password_file` or the environment variable named
  by `password_env` (default `XPI_MQTT_PASSWORD`).
- Both MQTT nodes (`mqtt_bridge_node`, `mqtt_gateway_node`, which had no authentication at all)
  share `mqtt_common`: `username`, TLS with certificate and host-name checks (`tls`, `ca_file`,
  client certificate `cert_file` / `key_file`, `tls_insecure` for test brokers). ⚠️ A password is
  not sent in clear text to a broker on another machine: without TLS the node refuses to start
  (`allow_insecure_password:=true` on a trusted network).
- paho-mqtt 2.x callback API (the deprecated 1.x one was used); the client connects in the
  background and reconnects when the broker drops or starts later (it used to give up if the
  broker was not up at start); a failing connection (e.g. a TLS certificate the CA does not
  sign) is logged every 30 s instead of silently retried.
- `mqtt_gateway_params.yaml` applied to a node named `mqtt_gateway`, so with `ros2 run` it was
  ignored; it now uses `/**`, and lists `std_msgs/String` topics that exist.

### LED strips: APA102 / SK9822, SK6812 RGBW, color order
- `ws2812_driver_node` drives more strip types (`strip_type`): `ws2812` (as before),
  `sk6812_rgbw` (white LED from the grey part of each color, `white_mode`), and `apa102` /
  `sk9822` over SPI (`spidev`; no timing constraints, works on the Pi 5 and without root). The
  APA102 frame works for both chips (zero reset frame for the SK9822, zero end bits, so no extra
  white LED), and `led_brightness` uses their 5-bit global brightness.
- `color_order` (`GRB`, `RGB`, `BGR`, ...; '' = usual for the type) for strips wired in another
  order. The outputs live in `lib/led_strips.py`; the mock keeps the last frame.

### LED blocks: fixes from an audit
- `status_indicator_node` published on `/ws2812/set_*`, which no node listens to: statuses never
  reached the strip. It now uses `/ws2812_strip_driver/set_*` (parameters `effect_topic`,
  `color_topic`, `speed_topic`), checked by `test_topic_wiring`; its README lists the real statuses.
- `ws2812_driver.launch.py` named the node `ws2812_driver`, `ws2812.launch.py` `ws2812_strip_driver`:
  both now use `ws2812_strip_driver`.
- Effects: `bounce`, `larson_scanner`, `kitt_scanner`, `dual_scan` and `double_rainbow` crashed on a
  single LED (division by zero); `aurora_borealis` produced negative colors. Fixed, every effect's
  output is clamped to integers 0–255, and a test runs all 117 effects on 1, 2, 7 and 60 LEDs.
- ⚠️ `ws2812_driver_node`: an unknown effect name is refused with a warning (it silently became
  `solid`), and a wrong `initial_effect` stops the node. The names are published on the latched
  `~/available_effects`. The beat input is the `beat_topic` parameter (`''` = none).
- `led_matrix_node` (MAX7219): `~/display_bitmap` called `device.set_pixel`, which luma does not
  have (failed on real hardware); `brightness` was not applied. Frames are now drawn as images;
  text uses luma's 8-pixel font and scrolls when longer than the display (`scroll_speed`), as the
  README promised. Invalid `block_orientation` / `rotate` / `cascaded_devices` are errors.
- `led_bar_node` no longer logs every command at INFO. Removed the unused `lib/led_effects.py`.

### Segment and LED boards: TM1637 upgrade, new HT16K33 driver
- `tm1637_node`: the library's `encode_char` raised on `.` and `:` (the README's own example
  `98.7` crashed the callback). Formatting is now done in `lib/segment_text.py`: `.`/`,` light the
  decimal point of the digit before them, `:` the colon; `~/display_number` (Float64, right-aligned,
  as many decimals as fit, `----` on overflow), `~/show_clock` (blinking separator), `~/display_raw`,
  and long text scrolls (`scroll_speed`). New parameters `display_type` (`clock` = colon module,
  `decimal` = points module), `digit_map` (6-digit modules wired out of order), `clock_24h`,
  `clock_at_start`. ⚠️ Text longer than the display scrolls instead of being cut.
- New `ht16k33_node`: Adafruit-style HT16K33 backpacks over I2C (`adafruit-circuitpython-ht16k33`,
  added to the locks): 7-segment (`seg7x4`, `bigseg7x4`) and 14-segment (`seg14x4`) displays,
  chainable over several addresses, with the same text / number / clock / scrolling behaviour;
  8x8, 16x8 and bicolor matrices (`~/display_bitmap`, `~/display_image` scaled and thresholded);
  the 24-bar bargraph (`~/set_level`). Brightness 0-15 and hardware blinking. Launch file
  `ht16k33.launch.py`.

### New sensors (2025–2026 modules)
- **STCC4** (`stcc4_node`, `stcc4.launch.py`): Sensirion's miniature CO2 sensor, `~/co2`,
  `~/temperature`, `~/humidity`; pressure compensation (parameter or FluidPressure topic),
  RH/T compensation topics for a bare STCC4, forced recalibration on `~/calibrate`.
- **BMV080** (`bmv080_node`, `bmv080.launch.py`): Bosch's fanless PM sensor on the DFRobot
  Gravity module SEN0662, over I2C short frames or Modbus RTU; `~/pm1_0`, `~/pm2_5`, `~/pm10`,
  `~/obstructed`, `~/out_of_range`; mode, algorithm, integration time and duty cycle. Bare BMV080
  boards need Bosch's closed SDK and are not supported.
- **BMI323 + BMM350** (`bmi323_node`, `bmi323.launch.py`): Bosch IMU (`~/imu`, no orientation)
  and optional magnetometer (`~/mag`) with the BMM350 factory (OTP) compensation ported from
  Bosch's BMM350_SensorAPI (BSD-3-Clause); addresses found automatically (DFRobot SEN0695/0697).
- **Waveshare 80×62 thermal camera** (`thermal_mi48_node`, `thermal_mi48.launch.py`): MI48 over
  I2C + SPI with DATA_READY; `~/image` (32FC1, °C), `~/max_temperature`, `~/min_temperature`,
  `~/hotspot`; emissivity, offset, chip filters, frame CRC check; GPIO chip select for a Pi 5.
- All four have their own drivers on smbus2 / spidev / pyserial (no new dependencies), simulated
  hardware for `mock_hardware:=true` and tests (`tests/test_sensor_drivers_2026.py`). None of them
  has been tried on real hardware yet.

### New sensors
- **LTR-390UV-01** (`ltr390_node`, `ltr390.launch.py`): UV index (`~/uv_index`) and lux
  (`~/illuminance`); alternates UV and visible measurements (`mode: both | uv | light`), gain
  ×1–×18, 13–20 bit, cover `window_factor`; part ID checked at start.
- **VEML7700** (`veml7700_node`, `veml7700.launch.py`): lux (`~/illuminance`) and white channel,
  auto range over gain and integration time (about 0.004–120 000 lux), Vishay's non-linearity
  correction above 1000 lux.
- Both use their own register drivers on smbus2 (`xpi_sensors/ltr390.py`, `veml7700.py`), no new
  dependency, with a simulated sensor for `mock_hardware:=true`.

### Piper TTS no longer blocks
- `piper_tts_node` spoke inside the `~/say` callback: the node was stuck for the whole phrase and
  nothing could interrupt it. Speech now runs in its own thread with a queue (`queue_size`);
  new `~/say_now` (interrupt and speak), `~/stop` and `~/speaking` (Bool, to mute a microphone).
  Block README added.

### ADS1115 reads in its own thread
- `ads1115_node` waited for every conversion (1/data_rate, ~8 ms at 128 SPS) inside its timer
  callback, holding the executor for channels × that each period. A reader thread now does the
  sweeps. A channel that fails to read is no longer published as 0 V (skipped; NaN in
  `~/all_voltages`).
- ⚠️ Invalid `channels`, `pga` or `data_rate`, or a sweep longer than the publish period, now stop
  the node with an error instead of falling back to defaults.

### Gesture control on the MediaPipe Tasks API
- `gesture_control_node` used `mp.solutions.hands`, removed in MediaPipe 0.10.30. It now uses
  `HandLandmarker` (Tasks API, VIDEO mode), which works on the pinned 0.10.18 and newer releases.
  New parameters: `model_path` (default `/opt/xpi/models/hand_landmarker.task`; the Docker image
  downloads the model and checks its SHA-256), `min_detection_confidence`, `min_tracking_confidence`.
- Fixed: a swipe in joy mode raised IndexError (5 buttons, button 5 set); the joy message was
  published on `/joy` instead of the documented `~/joy`; frames were decoded as BGR regardless of
  `encoding` and row padding (`rgb8`/`bgr8` handled, others refused); with no hand in view the node
  published a zero Twist every frame, which kept the `cmd_vel/gesture` mux input active (now one stop,
  then idle). The unused `~/debug_image` publisher is removed; an invalid `mode` is an error.

### UWB ranging with a DWM1001
- `uwb_ranging_node` had no driver (simulation only). It now reads a Qorvo/Decawave **DWM1001** tag
  with the PANS firmware over UART (`dwm_loc_get` of the TLV API; DWM1001-DEV over USB or the module
  UART), returns the UART from shell mode, and fails with an error if the module does not answer.
  New topics `~/anchors` (all anchors with quality and configured positions) and `~/position`
  (the tag's location-engine position); parameters `port`, `baud_rate`, `publish_rate`,
  `min_quality`, `frame_id`. Reads run in a thread.
- ⚠️ `simulate` is renamed `mock_hardware`, like the other nodes. The simulation now drives a circle
  among 4 anchors (it used to repeat distances from (0, 0)). Anchor IDs in `~/raw_ranges` are hex UWB
  addresses. `beacon_slam.launch.py` takes `mock_hardware` (default `true`) and `port`.

### BLE SLAM: mapping mode on a pose graph
- `ble_slam_node` MAPPING was a placeholder (it only stored the odometry, without limit). It now
  runs range-only SLAM on a sliding-window pose graph (`range_pose_graph.py`): keyframe positions
  and beacon positions from odometry and RSSI range constraints, solved with `least_squares`
  (Huber loss). New beacons are added once heard from 4 keyframes off a straight line; beacons in
  `beacons_file` stay fixed; `save_beacons_file` writes the map for LOCALIZATION on shutdown.
  `~/pose` carries the solver's covariance (it was a constant 0.5) and, in MAPPING, the odometry
  heading; `~/mapped_beacons` is published.
- New parameters: `ranges_topic` (was hard-coded), `window_size`, `keyframe_distance`, `odom_noise`,
  `range_sigma`, `range_sigma_rel`, `init_spread`, `save_beacons_file`. LOCALIZATION weights ranges
  by distance and uses a Huber loss.
- ⚠️ LOCALIZATION without a `beacons_file` of 3+ beacons, a missing file, or an unknown `mode` now
  stop the node with an error (it used to run without ever publishing).

### VL53L5CX / VL53L8CX multizone ToF
- New `vl53lxcx_node` (xpi_sensors): ST's 8×8 / 4×4 zone ToF sensors over I2C, as a small depth
  camera. Publishes an organized `~/points` (PointCloud2 with x, y, z, intensity), a `32FC1`
  `~/depth` image and `~/nearest` (Range: the closest valid zone, `+inf` when clear, optionally
  limited to a height band to ignore the floor). Zones are mirrored from the sensor's order
  (lens flip) into image order; invalid zones (target status, range limits) are NaN. Reads run
  in a thread; mock mode simulates a scene. Launch file `vl53lxcx.launch.py`.
- Driver: `circuitpython-vl53lxcx` (MIT, ships the ST firmware), added to the requirements and
  locks. Its 0.0.5 does not find its firmware file on CPython; the node fixes the lookup.

### MCP server with safety rules
- New `mcp_server_node` (xpi_llm): a standard MCP server (MCP Python SDK 2.x) over stdio or
  Streamable HTTP, so Claude Desktop / Claude Code and other MCP clients can use the robot without
  `mcp_agent`'s built-in LLM. Tools: `get_robot_state` (also resource `robot://state`), `look`
  (VLM, waits for the answer), `move`, `set_relay`, `set_led_effect`, `say`, `set_analog_voltage`,
  plus `stop` and `emergency_stop`.
- Safety in code: only the tools in the `tools` whitelist exist (read-only by default); `stop` and
  `emergency_stop` always; no way to release the e-stop; motion only through the `cmd_vel_mux`
  input `cmd_vel/agent`, clamped, self-ending, refused while the e-stop is active or the mux is not
  running; relays limited to `allowed_relays`; rate limit; every call (refused ones included) on
  `~/audit`. HTTP binds to 127.0.0.1 by default and requires a bearer token off the loopback.
- New dependency `mcp>=2.3,<3` (locks updated). Launch file `mcp_server.launch.py` (HTTP).

## 0.3.0 — 2026-11-30

Docker image: `ghcr.io/karpizin/xpi-blocks:0.3.0`. Safe motion by default, real-time C++ nodes,
Raspberry Pi 5 GPIO, pinned dependencies, and a large audit pass: parameters, topics and docs are
now checked against the code by tests (1769 tests).

### ⚠️ Upgrading from 0.2
- **Motion goes through `cmd_vel_mux_node`.** Velocity sources publish to their own input
  (`cmd_vel/rc`, `cmd_vel/gamepad`, `cmd_vel/web`, `cmd_vel/ble`, `cmd_vel/gesture`,
  `cmd_vel/agent`, `cmd_vel/swarm`) and `diff_drive_node` listens only to `cmd_vel_safe`.
  Without the mux nothing moves: start `rover_tb6612.launch.py`, or add `cmd_vel_mux_node`, or
  remap your own teleop to an input. Bench test without the mux: `cmd_vel_topic:=cmd_vel/web`.
- **Hexapod:** teleop publishes on a mux input (e.g. `cmd_vel/web`), not `/cmd_vel`; the gait
  stands down after 0.5 s without a moving command. Launch files are started by path
  (`ros2 launch projects/hexapod_master/scripts/hexapod_full.launch.py`).
- **LLM:** `tool_calling_node` allows no PWM channel until `pwm_allowed_channels` lists some;
  `mcp_agent_node` `set_led_effect` takes an effect name (`effect: rainbow_cycle`) and its sensor
  inputs are `*_topic` parameters.
- **Encoder, steppers, LD19, HX711 are C++** (`xpi_realtime`, same executable names). The encoder
  counts X4 by default (`mode: 1` for the old scale); A4988 ramps speed changes
  (`acceleration_rpm_per_s: 0` for instant) and `step_delay_s` defaults to 0.0001; LD19 scans have
  a fixed `num_bins` (450). The container needs `/dev/gpiochip0` (compose passes it and grants
  `SYS_NICE` / `rtprio`).
- **Pi 5 GPIO:** Python GPIO uses gpiozero 2.x on lgpio through `/dev/gpiochip0`, not
  `/dev/gpiomem`; Ubuntu's python3-gpiozero 1.6 and RPi.GPIO are gone.
- **Topic and parameter renames:** `bh1750_node` publishes `~/illuminance` (was `/illuminance`);
  `ble_bridge_node` reads `BatteryState` on `battery_topic`; `swarm_controller_node` reads
  `NavSatFix` on `gps_topic`; `aruco_tracker_node` reads `image_topic` / `camera_info_topic`;
  `audio_analyzer_node` reads `db_topic`; `diff_drive_odometry` provides `/odom` for the SLAM
  nodes. Removed parameters that never worked: `rc_interpreter_node` `ch_yaw`, `ch_pitch`,
  `drive_type`; `frame_id` of `ads1115`, `anemometer`, `pms5003`, `nfc_reader`; `ble_slam`
  `base_frame`; `uwb_ranging` `port` (it now needs `simulate:=true`, no DWM1000 driver yet);
  `dht` `publish_rate` was documented, the parameter is `polling_rate`.

### New
- **`cmd_vel_mux_node`** (#13, #24): priorities, per-input timeouts and a latched emergency stop
  (topic, normally-closed GPIO button, `~/release_estop`); **`diff_drive_node`** with
  acceleration limit and timeout; `rover_tb6612.launch.py`.
- **Emergency stop everywhere it matters**: LLM tools refuse motion, PWM and relays under the stop
  (#22); the hexapod gait freezes and lowers all feet, the body holds its pose (#28).
- **`xpi_realtime`** (#17, #21): C++ rotary encoder (kernel-timestamped edges), A4988/DRV8825 and
  ULN2003 steppers (real-time step thread, trapezoidal ramp), LD19 lidar (CRC, fixed scan),
  HX711 (timed clock, disturbed readings rejected), all on libgpiod v1/v2.
- **Wheel odometry** (#31): `diff_drive_odometry_node`, `/odom` + TF from two encoders.
- **LoRa** (#19): own SX1276/77/78 driver; the old node imported a library that does not exist.
- `direct_servo_node` (#29), Telegram `~/notify` (#30), joy_mapper `drive_type: tank` (#27).

### Fixed
- **Nodes that could not start:** every node of `xpi_navigation`, `xpi_vision` and `xpi_tools`
  (no `setup.cfg`: `ros2 run` did not find them, #31); `audio_level_node` (#23); meshtastic bridge
  (modules outside the package, #18); `hdc1080_node`, `rcwl0516_node` entry points (#16).
- **Wrong data:** BNO055 quaternion order and acceleration without gravity (#30); MCP agent
  subscribed to topics nobody published and gave humidity 0-1 as percent (#30); declared
  parameters with no effect in 17 nodes, e.g. MPU9250 address, INA219 shunt calibration, VEML6070 that was
  never initialised, RTC temperature read from the CPU sensor (#27).
- **Timing** (#21): SBUS IndexError on the first frame; beat detector and TCS3200 no longer block
  the executor; WS2812 effect switching; PCA9685 writes a channel in one I2C transaction (#16).
- **Wiring** (#30, #31): BLE battery telemetry, swarm GPS, ArUco camera topics, audio analyzer
  input, LED and DAC tools of the MCP agent.
- **Packaging** (#16, #25): missing ROS dependencies in 9 package.xml files.

### Dependencies and CI
- Python dependencies pinned per architecture: `requirements-amd64.lock` / `-arm64.lock`
  generated from `requirements.txt` (#18, #20); one OpenCV (`opencv-contrib-python`); mediapipe
  0.10.18; the ~20 packages nodes imported but the image lacked.
- CI (#26, #32): superseded runs cancelled; every node module imported inside the built image;
  ruff on `projects/`; gpiozero from the lock; `rosdep install` retried after QEMU dpkg crashes.
- Consistency tests: parameters read are declared and declared ones are used; package.xml matches
  imports and launch targets; `setup.cfg` per package; default topics of the agent, BLE bridge,
  swarm and SLAM nodes have a peer; docs (`ros2 run` / `ros2 launch`, links, parameters with
  defaults, topics) match the code (#23, #25, #27, #29, #30, #31).

### Docs (#29)
- README: Docker quick start with the released image and explicit devices, safety, C++ nodes,
  tests; Library Index with Motion & Safety; CONTRIBUTING with the conventions the tests enforce.

Not verified on hardware: the test suite runs every node in mock mode and checks the ROS side,
not the wiring. A bench checklist is the next step.

## 0.2.0 — 2026-11-28

First tagged release. Docker image: `ghcr.io/karpizin/xpi-blocks:0.2.0`.

### ⚠️ Changes in behaviour
- **ROS 2 topics stay on the robot** (`ROS_LOCALHOST_ONLY=1` in the image and in compose). Set
  `ROS_LOCALHOST_ONLY=0` to use rviz/rqt from another machine, on a trusted network only.
- **Missing hardware stops the node** with a clear error instead of publishing simulated data.
  Simulation only with `mock_hardware:=true`.
- **Web joystick**: listens on `127.0.0.1` by default (`host:=0.0.0.0` for phones) and needs the
  access token from the log link.
- **Motor drivers stop** when commands stop for `cmd_timeout` (0.5 s): publishers must stream.
- **docker-compose** pins the image version and passes only the needed devices (no `privileged`,
  no `/dev`).
- **PCA9685**: `NaN` in `~/cmd` now leaves a channel unchanged (it used to mean full on).
- **LLM nodes**: default model `gemini-3.6-flash`; `llm_model` empty = the backend's default.

### Safety and security (#3, #6, #8, #9)
- Command watchdog and speed limits for DC motor drivers; `move_robot` of the LLM agent bounded in
  speed and duration.
- No silent fallback to mock data (`get_smbus()` and ~35 nodes); SBUS/CRSF stop publishing on a
  serial error instead of faking sticks.
- Web joystick: token, `Origin` check (cross-site WebSocket hijacking), message size limit, local
  nipplejs. BLE bridge: encrypted pairing required, robot stops on disconnect.
- LLM tools: every argument validated in code; PWM sets only one channel; `control_relay` honours
  `relay_id`; commands handled one at a time, in order.

### Fixes (#3, #7, #9, #11)
- I2C sensors (`self.bus.mock_mode` broke 10 nodes), `i2c_mux` (topic instead of a missing
  service), BLE bridge (rewritten against the real bless API), PPM receiver (pigpio), WS2812 no
  longer segfaults off-target, rclpy parameter typing (`[]` defaults), many drivers.
- Gemini tool calling (google-genai), Ollama error handling, `vlm_observer` and sonar analyzers.
- Launch files pass parameters the nodes declare (`smart_motor.launch.py` drove the wrong GPIOs);
  TB6612 `stby_pin` and single-motor setups.

### New (#10)
- LLM backends: Ollama (Qwen 3.5, Gemma 4, native tool calling), llama.cpp `llama-server`, any
  OpenAI-compatible server, Qwen on DashScope, Gemma 4 on the Gemini API; `llm_think`. See
  `docs/LOCAL_LLM.md`.

### Tests and CI (#3, #4, #5)
- ROS-free smoke test for every node (139 entry points), config and launch-parameter checks,
  "no simulated data without the mock flag", unit tests for drivers and LLM clients: 513 tests.
- CI: smoke-test job, Docker image only pushed outside PRs, rosdep layer cached (~8 min instead of
  15–17), `setuptools<80`, `mediapipe<0.10.30`.
- Releases: a `vX.Y.Z` tag publishes the image as `X.Y.Z` and `X.Y`.
