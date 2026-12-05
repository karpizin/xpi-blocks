# XPI-Blocks: Next Key Tasks

What is open, in order of importance. Done work is in the [CHANGELOG](../CHANGELOG.md).

## 1. Hardware Verification

None of the nodes is checked on hardware by the test suite: the tests run in mock mode, on a
fake GPIO chip and with stubbed libraries. A bench checklist and a script that starts a block and
reports topic rates and diagnostics are the next step, first for:

*   **Timing-critical C++ nodes** (`xpi_realtime`): encoders, steppers, HX711, LD19.
*   **The micro-ROS firmware** (`firmware/xpi_mcu`): every board builds in CI, none has run with an
    agent in this project. One run on an ESP32 and one on a Pico: connection, motors and the
    watchdog, the stop button, an LED effect.
*   **Drivers written from datasheets alone:** VL53L5CX/L8CX, STCC4, BMV080 (Gravity),
    BMI323 + BMM350, the MI48 thermal camera (CRC byte order), APA102/SK6812 strips, HT16K33.
*   Pi 5 GPIO (lgpio), PCA9685 and the rover with its stop button.
*   **xpi_doctor's ID tables** against real chips, and its AI step with a local model
    (Ollama on a Pi 5) and a hosted one, on boards it should and should not recognise.

## 2. Executor Blocking

`hc12` (AT command, ~0.7 s) and `lte_modem` (AT exchange in a timer) sleep inside callbacks and
stop their node's executor meanwhile. Move the AT exchange to a worker thread with a queue.
`buzzer` should switch its PWM off when stopped in the middle of a melody.

## 3. Swarm Message Authentication

`swarm_controller` reacts to neighbour JSON from the mesh without checking who sent it; a forged
message can make a robot back away. A shared-key HMAC (or a `trusted_ids` list) on the swarm
messages closes it.

## 4. Motion Control

**Done:** `diff_drive_node`, `cmd_vel_mux_node` (priorities, emergency stop), wheel odometry,
hexapod IK and gaits, encoder and stepper nodes in C++, motors on a microcontroller, lifecycle
(configure / activate / guaranteed stop) for the Python motor, ESC and servo nodes.

**Open:** lifecycle for the C++ stepper nodes (rclcpp_lifecycle); the e-stop deactivating the
drivers (a small lifecycle manager next to the mux, so a stop does not depend on the mux and
diff_drive alone); omni-drive (mecanum) bases; inverse kinematics for simple arms outside the
hexapod.

## 5. CI Time

A full CI run takes about 40 minutes, most of it the firmware build for every board in one job.
A build matrix per board, a path filter (firmware jobs only when `firmware/**` changes) and a
checked micro-ROS library cache would cut it to a few minutes for most changes.

## 6. LED Blocks

Ideas not built yet: MAX7219 images and faces, `led_bar` and `status_indicator` (TTL)
refinements, effect segments, presets and playlists, a `~/set_state` service. Planned effects are
the ❌ rows of the [Effects Catalog](../blocks/actuators/leds/ws2812_effects/EFFECTS_CATALOG.md).

## 7. New Hardware

Feetech bus servos, HUSKYLENS 2, LG290P RTK and Victron VE.Direct; the HLK-LD2461 radar needs
Hi-Link's protocol document. The list and the reasons are in the [Device Roadmap](../ROADMAP.md#-high-priority-next-up).
