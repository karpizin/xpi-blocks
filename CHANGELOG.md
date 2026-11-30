# Changelog

## Unreleased

### Fixed: xpi_navigation, xpi_vision and xpi_tools nodes could not be started
- Their packages had no `setup.cfg`, so colcon installed the executables in `bin/` instead of
  `lib/<package>`, where `ros2 run` and `ros2 launch` look: every node of the three packages was
  "not found" (beacon/BLE SLAM, BLE ranging, optical flow, UWB, ArUco, xpi-top).
  `tests/test_package_manifests.py` checks the `setup.cfg` of every Python package.

### Fixed: topics nobody published
- `ble_bridge_node` battery telemetry read a Float32 on `/battery/voltage`, which no node
  publishes. It reads `sensor_msgs/BatteryState` on `battery_topic` (default
  `/ina219/battery_state`) and sends `bat` (V) plus `soc` (%) when the monitor knows it.
  `ina219_node` reports the charge as NaN (unknown), not 0 %.
- `swarm_controller_node` read its own position as a JSON String on `/gps/state`, which no node
  publishes, so collision avoidance never ran. It reads `sensor_msgs/NavSatFix` on `gps_topic`
  (default `/gps/fix`, from `gps.launch.py`) and forgets the position when the fix is lost;
  `neighbors_topic` is a parameter too.
- `aruco_tracker_node` subscribed to `~/image_raw` / `~/camera_info`, where nothing publishes
  without a remap. `image_topic` / `camera_info_topic` default to `camera.launch.py`'s
  `/camera/image_raw` and `/camera/camera_info`; an uncalibrated camera (K = 0) no longer replaces
  the default intrinsics with zeros.
- New `diff_drive_odometry_node` + `diff_drive_odometry.launch.py` (xpi_navigation): `/odom`
  (`nav_msgs/Odometry`) and TF `odom` → `base_link` from two wheel encoders. Nothing in the
  repository published `/odom` before. `beacon_slam_node` reads it as `nav_msgs/Odometry` on
  `odom_topic` (it expected PoseWithCovarianceStamped).

### Fixed: Telegram notifications
- `telegram_bot_node` `~/notify` did nothing (empty callback with a TODO). The text is now sent to
  every user in `allowed_users`, scheduled on the bot's asyncio loop from the ROS callback; a failed
  send is logged; before the bot is connected the message is dropped with a warning.

### Fixed: MCP agent sees its sensors
- `mcp_agent_node` subscribed to fixed topics that nothing published (`/bh1750/illuminance`,
  `/audio_level/db`, `/htu21d/...`, `/sgp30/...`). Every input is now a parameter (`co2_topic`,
  `noise_topic`, `temperature_topic`, `humidity_topic`, `light_topic`, `uv_topic`, `eco2_topic`,
  `tvoc_topic`, `temperature_precise_topic`, `humidity_precise_topic`, `battery_topic`,
  `scene_topic`; `''` = off) whose default is where the repository's node publishes.
- AHT20 humidity reached the model as `hum_pct: 0.45`; it is converted to percent now.
- Tools: ⚠️ `set_led_effect` takes an effect name (`effect: "rainbow_cycle"`) and publishes it on
  `led_effect_topic` (`/ws2812_strip_driver/set_effect`); it sent an integer to `/ws2812/effect`,
  which no node reads. `set_analog_voltage` → `dac_topic` (`/mcp4725_node/cmd_voltage`, was
  `/mcp4725/cmd_voltage`), `vlm_trigger_topic`. The unused display publisher is gone.
- ⚠️ `bh1750_node` publishes on `~/illuminance` (was the global `/illuminance`), so several light
  sensors do not mix; with `bh1750.launch.py` that is `/bh1750/illuminance`.
- `tests/test_topic_wiring.py`: the agent's default topics have a publisher (or, for tools, a
  subscriber) among the repository's nodes, under their own or their launch-file name.

### Fixed: BNO055 orientation and acceleration
- `bno055_node` published the quaternion in the wrong order: adafruit_bno055 returns
  (w, x, y, z), the node wrote it as (x, y, z, w), so every orientation was wrong.
- `~/imu` acceleration now includes gravity (`sensor.acceleration`), as sensor_msgs/Imu expects
  (REP-145); it was the gravity-free `linear_acceleration`. Missing readings are marked with
  covariance[0] = -1 instead of zeros.

### Documentation revision
- `tests/test_docs.py` checks every Markdown file against the code: `ros2 run` / `ros2 launch`
  commands name existing executables and launch files, relative links resolve, and in block
  READMEs the documented parameters (and their defaults) and topics exist in the nodes started.
- Fixed what it found: 9 commands for launch files that did not exist, parameters that do not exist
  (`dht` `publish_rate` → `polling_rate`, `max44009` `mode`, `rcwl0516` `active_state` →
  `pull_up`, `nfc` `i2c_address`), wrong defaults, and wrong topics (WS2812 per-pixel topics,
  EPEver `~/status` → `~/data`, ACS712 `~/current` → `~/current_ch<N>`, CD74HC4067 service →
  `~/select` topic, UWB/beacon SLAM, VLM `/vlm/detected_objects` → `/vlm/scene_description`).
- `bh1750.launch.py`, `camera.launch.py` (xpi_sensors) and `vlm_observer.launch.py` (xpi_llm)
  moved from `blocks/` into the packages, so `ros2 launch` finds them; the VLM launch file set
  the undeclared `prompt` (now `default_prompt`).
- New `direct_servo_node` + `direct_servo.launch.py` (xpi_actuators): the "Direct GPIO Servo"
  block was documented but had no node.
- `ina219_node`: `i2c_bus` and `i2c_address` (documented, were missing).
- `audio_analyzer_node` listened to `audio_level/db`, which nothing publishes; now
  `db_topic` (default `/audio_level_node/db`).
- README: Docker quick start with the released image and devices instead of `--privileged`, the
  mux/e-stop, C++ nodes and test commands; Library Index: Motion & Safety section, rover, hexapod
  and SwarmNet; CONTRIBUTING: the conventions the tests enforce; TESTING, CAPABILITIES,
  NEXT_KEY_TASKS, ROADMAP updated.

### CI
- `build-and-test` takes gpiozero from the lock, not Ubuntu's python3-gpiozero 1.6.
- Ruff checks `projects/` too (9 findings fixed in the hexapod nodes).
- The image's `rosdep install` is retried up to 3 times with `dpkg --configure -a` in between:
  under QEMU (arm64) dpkg's libc-bin trigger sometimes segfaults (exit 139).

### Hexapod emergency stop
- `hexapod_full.launch.py` starts `cmd_vel_mux_node` (inputs rc, gamepad, web, ble, agent and the
  hexapod's own heading, circle, scenario controllers; `estop_gpio` launch argument). The gait
  node walks only on `cmd_vel_safe`.
- While the stop is active the gait freezes and lowers every foot to the neutral stance at
  `settle_speed`; the body node holds its pose and arm and drops `body_pose` / `arm_target`.
  After the release the feet return to the gait's pose before walking resumes.
- Without a moving command for `cmd_timeout` (0.5 s) the gait stands down as well; it used to
  keep walking on the last command forever, or freeze with three legs in the air.
- ⚠️ `heading_controller`, `circular_motion` and `test_scenario` publish to `cmd_vel/heading`,
  `cmd_vel/circle`, `cmd_vel/scenario` instead of `/cmd_vel` (the first two used to fight over
  it); publish teleop on a mux input such as `cmd_vel/web`.
- `EstopMonitor` moved to `xpi_commons.estop` (still importable from `xpi_llm.estop`).
- Docs: the hexapod launch files are started by path (they are not installed in
  `xpi_projects`).

### Fixed: declared parameters that did nothing
- `mpu9250_node` `i2c_address` (0x68/0x69) reaches the driver; `bno055_node` `i2c_bus` selects
  the bus (via `adafruit-extended-bus` for buses other than 1).
- `ina219_node` `shunt_ohms` / `max_amps` set the PGA range and calibration; the library default
  (0.1 Ω, 3.2 A) read wrong currents with any other shunt.
- `nfc_reader_node` `reset_pin` / `req_pin` are passed to the PN532 driver (default now `-1`,
  not wired, matching the documented wiring); `frame_id` removed (String has no header).
- `joy_mapper_node` `drive_type: tank` (new `axis_left` / `axis_right`); unknown types are refused.
- `piper_tts_node` `config_path` is passed to Piper, and aplay plays at the voice's sample rate
  from that config (16 kHz "low" voices played at 22050 Hz before).
- `wind_vane_node` `v_ref` scales the reading to the 3.3 V table.
- `buzzer_node` `is_passive: false` drives an active buzzer on/off; `tm1637_node`
  `display_digits` pads/cuts the text; `veml6070_node` `integration_time` is written to the sensor
  (the init command was missing altogether); `rtc_monitor_node` `i2c_bus` picks the DS3231 hwmon
  (it read `hwmon0`, usually the CPU temperature).
- Removed parameters that cannot work: `rc_interpreter_node` `ch_yaw`, `ch_pitch`, `drive_type`;
  `frame_id` of `ads1115_node`, `anemometer_node`, `pms5003_node` (headerless messages);
  `ble_slam_node` `base_frame`; `uwb_ranging_node` `port`, which now refuses to start without
  `simulate:=true` instead of publishing empty ranges.
- `tm1637_node` imports off a Pi (RPi.GPIO's RuntimeError), so mock mode works on a desktop.
- `tests/test_parameters_used.py`: a declared parameter that is never read, or read into an
  attribute nobody uses, fails the suite.

### CI
- A newer push to the same branch or pull request cancels the older run (`concurrency`).
- The amd64 image is loaded on the runner and `scripts/check_image_imports.py` imports every node
  module in it before the multi-platform build.

### Fixed
- Missing ROS dependencies in 9 package.xml files (`std_msgs`, `geometry_msgs`, `sensor_msgs`,
  `nav_msgs`, `rcl_interfaces`, `cv_bridge`, `ament_index_python`, `tf2_ros`, `launch`,
  `launch_ros`, `xpi_comms` for the EPEver launch file): rosdep on a clean machine did not install
  them. `tests/test_package_manifests.py` now checks package.xml against the imports and the
  launch-file targets. `slam_toolbox` and `rviz2` (only `slam.launch.py`) stay optional.

### ⚠️ Motion goes through cmd_vel_mux by default
- Velocity sources publish to their mux input instead of `cmd_vel`: `rc_interpreter` →
  `cmd_vel/rc`, `joy_mapper` → `cmd_vel/gamepad`, `web_joystick` → `cmd_vel/web`,
  `gesture_control` → `cmd_vel/gesture`, `ble_bridge` → `cmd_vel/ble` (was `/cmd_vel`),
  `swarm_controller` → `cmd_vel/swarm` (was `/cmd_vel`).
- `diff_drive_node` subscribes to `cmd_vel_safe` (the mux output) instead of `cmd_vel`. Without the
  mux nothing moves; a bench test without it: `diff_drive.launch.py cmd_vel_topic:=cmd_vel/web`.
  `rover_tb6612.launch.py` no longer needs remappings.
- `tool_calling_node`: `pwm_allowed_channels` is empty by default and `set_pwm_channel` is offered
  to the model only when channels are listed.

### audio_level_node starts again
- It read the parameter `sample_rate` without declaring it and stopped at start with
  ParameterNotDeclaredException; `sample_rate` (default 16000 Hz) is declared now. Without a
  working audio input the node stops with an error instead of running silently; `mock_hardware`
  publishes simulated levels.
- `tests/test_parameters_declared.py` checks every Python node: a parameter read with
  `get_parameter()` must be declared in the same file (or by a helper it calls). Smoke tests
  had not seen this node because they skip nodes whose libraries are missing.

### Raspberry Pi 5: Python GPIO
- gpiozero 2.x (lgpio pin factory), lgpio, rpi-lgpio (the RPi.GPIO module on lgpio) and gpiod
  (Adafruit Blinka pins) come from the lock; Ubuntu's python3-gpiozero 1.6 and RPi.GPIO 0.7,
  which do not support the Pi 5, are gone (RPi.GPIO excluded in `requirements-overrides.txt`).
- All Python GPIO now uses the GPIO character device: compose passes `/dev/gpiochip0`
  instead of `/dev/gpiomem` (Pi 5 kernels before 6.6.45: also `/dev/gpiochip4`).
- `LG_WD=/tmp` in the image for lgpio's notification pipes.

### Timing fixes
- **HX711** is a C++ node in `xpi_realtime` (same topics, service and parameters, plus `average`,
  `tare_samples`, `tare_on_start`): the clock comes from a real-time thread and every high phase is
  timed; a reading whose clock stayed high long enough to power the chip down is rejected, with the
  next one, instead of published. `hx711.launch.py` starts it.
- **SBUS**: fixed an IndexError on the first valid frame (the flags byte was read past the data),
  which stopped the node; one UART read per cycle instead of one per byte; SBUS2 end bytes accepted;
  nothing is published in failsafe unless `publish_on_failsafe` is set.
- **beat_detector**: audio is read in its own thread; the 1 ms timer around a blocking read held the
  executor.
- **TCS3200**: measures in its own thread (it slept ~0.4 s in a timer); output divider
  `frequency_scaling` (default 2 %; the fixed 20 % produced more edges than Python can count);
  `~/raw_frequencies` is now in Hz.
- **WS2812**: switching effects resets the animation state; a long-running effect left a step counter
  that made the next effect (meteor_rain) freeze the node for seconds.

### LLM agents obey the emergency stop
- `mcp_agent_node` `move_robot` publishes `Twist` on `cmd_vel/agent` (the mux input `agent`) instead
  of the motor driver topics, so the e-stop and higher-priority sources apply; new `turn` argument,
  `max_linear_speed` / `max_angular_speed`. The old direct output stays available as
  `motion_output: motors` (with a warning: not stopped by the e-stop).
- Both LLM nodes follow `/cmd_vel_mux_node/estop_active`: while it is active, motion, PWM changes and
  relays ON are refused and a move in progress is stopped; the agent's model sees the state.
- `tool_calling_node`: `pwm_allowed_channels` limits the PCA9685 channels the LLM may set.

### New: `xpi_realtime` (C++) for timing-critical blocks
The rotary encoder, the A4988/DRV8825 and ULN2003 stepper drivers and the LD19 lidar are now C++
nodes in the new package `xpi_realtime` (GPIO through libgpiod). Executable and topic names and the
existing parameters are unchanged; the launch files in `xpi_inputs`, `xpi_actuators`,
`xpi_navigation` and `xpi_projects` start the new nodes. The Python versions are removed.
- **Encoder**: kernel-timestamped edge events decoded in order in a dedicated thread; no lost counts
  at high rates; X4 by default (`mode: 1` for the former X1 counts); missed edges are reported.
- **Steppers**: real-time step thread with absolute deadlines, trapezoidal acceleration
  (`acceleration_rpm_per_s`), `~/position` topic; `driver: drv8825` for its microstep table;
  ULN2003 `sequence: wave | full | half`.
- **LD19**: 47-byte packets with CRC check (the old node read 44 and checked nothing), per-packet
  angles, fixed scan size (`num_bins`, SLAM Toolbox), `+inf` for no return, counterclockwise angles.
- Docker: pass `/dev/gpiochip0`; compose grants `SYS_NICE` and `rtprio` for real-time priority.

### ⚠️ Changes in behaviour
- Encoder counts 4x more per revolution by default (X4). Set `mode: 1` to keep the old scale.
- A4988: `step_delay_s` defaults to `0.0001` (was `0.001`, which capped speed at 1000 steps/s);
  speed changes are ramped (`acceleration_rpm_per_s: 0` for the old instant changes);
  `enable_pin` "not wired" is `-1` (`None` is still accepted).
- LD19 scans have `num_bins` points (450) at fixed angles instead of a varying count.

### Python dependencies
- **Pinned**: the image installs `requirements-amd64.lock` / `requirements-arm64.lock` (every
  package, exact versions, Python 3.10), generated from `requirements.txt` by
  `scripts/update-requirements-lock.sh`; CI fails when they disagree. The smoke tests install
  with the same lock as constraints.
- **Added** the packages nodes imported but the image lacked: adafruit-circuitpython-bno055 and
  -mcp230xx, aubio, luma.oled, luma.led_matrix, raspberrypi-tm1637, VL53L1X, pmw3901,
  mpu9250-jmdev, rpi_ws281x, tflite-runtime, transforms3d, pyusb, sounddevice, smbus2, requests,
  pyyaml. openai and google-genai moved from the Dockerfile into the lock.
- **One OpenCV**: `opencv-python-headless` removed; `opencv-contrib-python` (required by
  mediapipe, has cv2.aruco) is the only one.
- mediapipe 0.10.18 on both architectures (amd64 had 0.10.21).
- meshtastic_bridge: its driver and consensus engine are now modules of `xpi_comms`; the node
  loaded them from `blocks/` through `sys.path`, which is not installed, so it could not start.

### LoRa (lora_raw_node) rewritten
- Own SX1276/77/78 register driver over spidev (`xpi_comms/sx127x.py`), no third-party LoRa
  library: the node imported `from pyLoRa import LoRa`, which no package provides, and so could
  never run. Configurable bandwidth, coding rate, TX power (up to +20 dBm), sync word, preamble,
  CRC; CRC errors are dropped; RSSI and SNR published; binary payloads on `~/tx_bytes` /
  `~/rx_bytes`; DIO0 wakes the radio thread.
- `mock_hardware` defaults to `false` (it silently defaulted to mock when the library was
  missing); mock mode is a loopback.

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
