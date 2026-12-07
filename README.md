# XPI-Blocks: Open Source ROS2 Humble Library for Raspberry Pi Robotics & AI

[![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-blue?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/index.html)
[![CI Build](https://github.com/karpizin/xpi-blocks/actions/workflows/ros2-ci.yml/badge.svg)](https://github.com/karpizin/xpi-blocks/actions)
[![Multi-Arch](https://img.shields.io/badge/Platform-amd64%20%7C%20arm64-green)](https://github.com/karpizin/xpi-blocks/pkgs/container/xpi-blocks)
[![License](https://img.shields.io/badge/License-Apache_2.0-yellow.svg)](https://opensource.org/licenses/Apache-2.0)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10+-blue.svg?logo=python&logoColor=white)](https://www.python.org/)
[![Linting: Ruff](https://img.shields.io/endpoint?url=https://raw.githubusercontent.com/astral-sh/ruff/main/assets/badge/v2.json)](https://github.com/astral-sh/ruff)
[![Repo Size](https://img.shields.io/github/repo-size/karpizin/xpi-blocks?style=flat-square&color=blue)](https://github.com/karpizin/xpi-blocks)

[![Hardware](https://img.shields.io/badge/Hardware-RPi%204%20%7C%205%20%7C%20Zero%202W-green?style=for-the-badge&logo=raspberrypi)](ROADMAP.md)
[![Devices](https://img.shields.io/badge/Devices-140+%20Nodes-blue?style=for-the-badge)](docs/BLOCKS_INDEX.md)
[![AI Stack](https://img.shields.io/badge/AI-LLM%20%7C%20VLM%20%7C%20Whisper%20%7C%20Piper-blueviolet?style=for-the-badge)](docs/AUDIO_AI_STRATEGY.md)

`xpi-blocks` is a comprehensive, modular library of ROS2 components specifically optimized for **Raspberry Pi 4, 5, and Zero 2W**. Our mission is to lower the barrier to entry for robotics by providing perfectly documented "building blocks" that combine low-level hardware drivers with high-level intelligence (LLM/VLM).

## 🚀 Core Features
*   **140+ Nodes**: Ready-to-use drivers for popular sensors, actuators, and displays, including
    recent modules (STCC4 CO2, fanless BMV080 PM, BMI323 + BMM350 IMU, 80x62 thermal camera,
    VL53L5CX multizone ToF).
*   **Safe Motion by Default**: every velocity source (RC, gamepad, web, BLE, gestures, LLM agent)
    goes through [`cmd_vel_mux`](blocks/actuators/cmd_vel_mux/README.md) with priorities and a
    latched emergency stop (topic or GPIO button); the drive nodes listen only to its output.
    Motor, ESC and servo drivers are lifecycle nodes ([guide](docs/ACTUATOR_LIFECYCLE.md)):
    hardware opened with every output stopped, commands only while active, a guaranteed stop on
    deactivate. The e-stop deactivates them too, also when the mux itself has died.
*   **Sensor Health and Alerts** ([guide](docs/SENSOR_DIAGNOSTICS.md)): every sensor node reports
    OK / WARN / ERROR on `/diagnostics` (`rqt_robot_monitor`, and the MCP server tells the model),
    and any of its values can drive a Bool alert with hysteresis (`alert_source`, `alert_above`).
*   **Real-time C++ Nodes** ([`xpi_realtime`](src/xpi_realtime/README.md)): quadrature encoder and
    wheel odometry, A4988/DRV8825, ULN2003 and L298 steppers, HC-SR04 sonar, TCS3200 colour
    sensor, HX711 and the LD19 LiDAR, on libgpiod with real-time threads.
*   **Nodes that recover**: a node without its hardware stops with an error instead of publishing
    made-up data; launch files restart a node that exits, and serial devices come back after the
    USB cable is replugged.
*   **ROS2 Hexapod Stack**: Inverse kinematics and gait generation, behind the same mux and e-stop
    (the output to the servos is still to be written).
*   **Embedded AI & LLM**: Gemini, OpenAI-compatible servers, OpenRouter, Ollama and llama.cpp for
    natural language robot control; LLM tools obey the emergency stop.
*   **MCP Server** ([`mcp_server_node`](blocks/llm/mcp_server/README.md)): Claude Desktop/Code and
    other MCP clients see sensors and call a whitelist of tools, with motion through the mux and an
    audit log.
*   **LEDs and Displays**: WS2812B, SK6812 RGBW and APA102 strips, TM1637 / HT16K33 / MAX7219 displays.
*   **Power Monitoring**: INA219 (any shunt), MAX17048, EPEver MPPT, analog current sensors.
*   **Lidar & Computer Vision**: LDROBOT LD19, ToF/TFmini rangefinders, OpenCV/ArUco, VLM scene description.
*   **LoRa Mesh & Swarm**: Decentralized robot-to-robot communication via Meshtastic and raw SX127x LoRa.

## 🏗 Block Architecture
Each "Block" in this library is atomic and includes:
*   **ROS2 Node**: Clean, idiomatic Python/C++ code.
*   **Hardware Interface**: Standardized HAL (GPIO, I2C, SPI, UART).
*   **Documentation**: Wiring diagrams, Bill of Materials (BOM), and Topic interfaces.
*   **Launch Files**: Configuration with sane defaults.

## 📂 Repository Structure
*   **`src/`**: ROS2 packages categorized by function (actuators, sensors, vision, etc.).
*   **`blocks/`**: Individual block documentation, diagrams, and specifications.
*   **`firmware/`**: micro-ROS firmware for an ESP32 / Raspberry Pi Pico next to the Pi ([xpi_mcu](blocks/mcu/xpi_mcu/README.md)).
*   **`projects/`**: Integrated systems (e.g., Hexapod, Weather Station, Swarm Net).
*   **`docs/`**: Technical guides on AI, Lidar strategy, Testing, and Deployment.
*   **`scripts/`**: Setup utilities and udev rules.

## 🚀 Getting Started (Docker - Recommended)
The easiest way to run XPI-Blocks is the pre-built multi-arch image (amd64 and arm64, Pi 4/5):

```bash
# 1. Pull a released image (or build your own: docker build -t xpi-blocks .)
docker pull ghcr.io/karpizin/xpi-blocks:0.6.0

# 2. Run with the devices a block needs (no --privileged required)
docker run -it --network host --device /dev/i2c-1 --device /dev/gpiochip0 \
    ghcr.io/karpizin/xpi-blocks:0.6.0 ros2 launch xpi_sensors bme280.launch.py
```
`docker compose up -d` with the repository's `docker-compose.yml` passes the usual devices and the
real-time limits the C++ nodes need. Details: [Deployment Guide](docs/DEPLOYMENT_DOCKER.md);
without Docker: [Manual Installation](docs/MANUAL_INSTALLATION.md).

Not sure what is wired where? `xpi_doctor` checks the Pi and names the block for each device it
finds on I2C, serial ports and 1-Wire (`--ai ollama` adds an LLM for the unclear cases):
```bash
docker run -it --network host --device /dev/i2c-1 --device /dev/ttyUSB0 \
    ghcr.io/karpizin/xpi-blocks:0.6.0 ros2 run xpi_tools xpi_doctor
```

A first rover (TB6612 driver, differential drive, mux with a stop button on GPIO 21):
```bash
ros2 launch xpi_projects rover_tb6612.launch.py web:=true estop_gpio:=21
```

## 🛠 Tech Stack & Standards
*   **OS**: Ubuntu Server 22.04 LTS (64-bit) on a Pi 4 / Zero 2W, or Raspberry Pi OS (64-bit) with
    the Docker image on any Pi; the Pi 5 needs the second way (Ubuntu 22.04 does not support it).
*   **ROS2 Distro**: Humble Hawksbill (LTS, until May 2027); Jazzy is the next target
    ([platforms](ROADMAP.md#-platforms-os-ros-2--python)).
*   **GPIO Access**: `gpiozero` 2.x on lgpio (Python, every Pi including the Pi 5) and libgpiod
    (C++); all through `/dev/gpiochip0`.
*   **I2C Access**: `smbus2` via `xpi_commons`; Adafruit CircuitPython drivers via Blinka.
*   **Python dependencies**: pinned per architecture in `requirements-{amd64,arm64}.lock`.
*   **Universal Input**: `joy_mapper_node` for Gamepads, Keyboards, and Mice.

## 📋 Prerequisites
Before connecting hardware, ensure:
1.  **I2C/SPI Enabled**: via `sudo raspi-config`.
2.  **Permissions**: User must be in `gpio`, `i2c`, `spi` and `dialout` groups (the Docker image
    does this for its user `xpi`).
3.  **Power**: Use a stable 5V/3A+ power supply for the Raspberry Pi.

## 🧪 Testing
```bash
# No ROS needed: every node starts in mock mode against an rclpy stub, plus the docs checks
pip install -r tests/requirements.txt -c requirements-amd64.lock
python -m pytest tests/ projects/hexapod_master/test

# In a ROS 2 workspace (C++ gtests of xpi_realtime included)
colcon build && colcon test && colcon test-result --verbose
```
See [Testing](docs/TESTING.md). Nothing here has been verified on real hardware by the tests:
mock mode checks the ROS side, not the wiring.

## 📈 Project Roadmap & Capabilities
*   [🚀 Project Capabilities](docs/CAPABILITIES.md) — High-level feature overview.
*   [🎮 Desktop Simulation Guide](docs/SIMULATION_DESKTOP.md) — Run XPI-Blocks in Gazebo on your PC.
*   [📚 Library Index](docs/BLOCKS_INDEX.md) — Direct links to all implemented blocks.
*   [🗺️ Device Roadmap](ROADMAP.md) — List of targeted and completed devices.
*   [🤖 LLM Scenarios](docs/LLM_VLM_SCENARIOS.md) — Plan for AI integration.
*   [📝 Changelog](CHANGELOG.md) — What changed, including changes in behaviour.

## 🤝 Community & Contributing
We welcome contributions from the community! Whether you are fixing a bug or adding a new device driver, please refer to our guidelines:
*   [🌿 Contributing Guidelines](CONTRIBUTING.md) — How to get started.
*   [📜 Code of Conduct](CODE_OF_CONDUCT.md) — Standards for our community.
*   [🛡️ Security Policy](SECURITY.md) — How to report vulnerabilities.

## 👥 Maintainers
*   **Viacheslav Karpizin** ([@karpizin](https://github.com/karpizin)) — Lead Architect.
*   **vcb88** ([@vcb88](https://github.com/vcb88)) — CI/CD & Infrastructure.

## ⚖️ License
This project is licensed under the **Apache License 2.0** - see the [LICENSE](LICENSE) file for details.
