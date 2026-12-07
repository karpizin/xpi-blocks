# XPI-Blocks: Next Key Tasks

What is open, in order of importance. Done work is in the [CHANGELOG](../CHANGELOG.md); new
devices are in the [Device Roadmap](../ROADMAP.md).

## 1. Hardware Verification

None of the nodes is checked on hardware by the test suite: the tests run in mock mode, on a
fake GPIO chip and with stubbed libraries. A bench checklist and a script that starts a block and
reports topic rates and diagnostics are the next step, first for:

*   **Drivers fixed from the datasheet alone:** HDC1080 (measurement trigger and read), LM75A
    below 0 °C, BH1750 in High Resolution Mode 2, IP5306 battery steps.
*   **Timing-critical C++ nodes** (`xpi_realtime`): encoders, steppers, HX711, LD19.
*   **The micro-ROS firmware** (`firmware/xpi_mcu`): every board builds in CI, none has run with an
    agent in this project. One run on an ESP32 and one on a Pico: connection, motors and the
    watchdog, the stop button, an LED effect.
*   **Drivers written from datasheets alone:** VL53L5CX/L8CX, STCC4, BMV080 (Gravity),
    BMI323 + BMM350, the MI48 thermal camera (CRC byte order), APA102/SK6812 strips, HT16K33.
*   **Recovery on a real Pi:** unplugging and replugging USB serial devices, respawn of nodes,
    lifecycle start and stop of the motor drivers, the PCA9685 and GPIO servo watchdogs with an ESC.
*   **xpi_doctor's ID tables** against real chips, and its AI step with a local model
    (Ollama on a Pi 5) and a hosted one, on boards it should and should not recognise.

## 2. Hexapod: from foot targets to servos

The hexapod stack (gait, body kinematics, leveling, heading) ends at a foot target per leg
(`/hexapod/<leg>/goal_point`). Nothing turns these into the 18 joint angles and sends them on:
no node drives the servos (PCA9685 channels) and none feeds the Gazebo controller
(`/hexapod_joint_controller/commands`), so the robot stands still in the simulator. Needed: one
IK node for the six legs with two outputs, servo channels and the ros2_control command, and the
hexapod launch file starting it.

## 3. Platform: ROS 2 Jazzy

Humble ends in May 2027. Build and test the packages on Jazzy (Ubuntu 24.04, Python 3.12) in CI,
fix what breaks (rclpy API, setuptools, Gazebo classic → Gazebo Sim for the simulation), then
publish a Jazzy image. Jazzy also runs natively on the Raspberry Pi 5.

## 4. Safety

*   **E-stop deactivates the drivers:** a small lifecycle manager next to the mux deactivates the
    motor, ESC and servo nodes while the stop is active, so a stop does not depend on the mux
    and diff_drive alone (audit M3).
*   **Timeouts for MCP4725 and relays:** the DAC (often a motor controller's speed input) and the
    relays keep their last value forever (audit M4).
*   **Lifecycle for the C++ stepper nodes** (rclcpp_lifecycle), like the Python actuators.

## 5. CI

*   Build the arm64 image only after a merge (or on a native arm64 runner): QEMU takes 39 of the
    56 minutes of a pull request run.
*   Run the C++ tests under AddressSanitizer / UBSan (clean today) and cppcheck; ThreadSanitizer
    with clang once the test fakes are free of races.
*   ruff with bugbear rules (`zip()` without `strict=`, `raise` without `from`).
*   Integration tests in a real ROS 2 graph (launch_testing) for the rover and the mux: the stub
    cannot check QoS, launch files or real lifecycle transitions.

## 6. Executor Blocking

`hc12` (AT command, ~0.7 s) and `lte_modem` (AT exchange in a timer) sleep inside callbacks and
stop their node's executor meanwhile. Move the AT exchange to a worker thread with a queue.
`buzzer` should switch its PWM off when stopped in the middle of a melody.

## 7. Swarm Message Authentication

`swarm_controller` reacts to neighbour JSON from the mesh without checking who sent it; a forged
message can make a robot back away or win a vote. A shared-key HMAC (or a `trusted_ids` list) on
the swarm messages closes it.

## 8. Smaller Fixes

`web_access` checks the Origin against the Host header, which does not stop DNS rebinding (the
token does); a generated token is logged in full and reaches `/rosout`; `rain_gauge` still calls
its mock parameter `use_mock`; the LLM nodes keep running without a client when the API key is
missing.

## 9. LED Blocks

Ideas not built yet: MAX7219 images and faces, `led_bar` and `status_indicator` (TTL)
refinements, effect segments, presets and playlists, a `~/set_state` service. Planned effects are
the ❌ rows of the [Effects Catalog](../blocks/actuators/leds/ws2812_effects/EFFECTS_CATALOG.md).
