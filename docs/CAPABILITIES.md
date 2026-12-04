# XPI-Blocks: Project Capabilities

This document lists the high-level functional capabilities of the library.

## 🌦️ Weather & Environment
*   **Full Weather Station:** Real-time monitoring of temperature, humidity, atmospheric pressure, wind speed, wind direction, and precipitation (Rain Gauge).
*   **Precision Environment:** High-accuracy indoor monitoring using sensors like **HDC1080**, SCD4x (CO2), and BME680.
*   **Air Quality Lab:** Detection of CO2 (SCD4x NDIR, miniature STCC4), TVOC, and particulate matter (PM1.0, PM2.5, PM10) with a fan (PMS5003) or fanless (BMV080).

## 🎙️ Audio Intelligence
*   **Real-time Beat Detection:** On-device analysis of live audio to detect musical beats and rhythm intensity using `aubio`.
*   **Acoustic Perception:** Determining the direction of sound sources (DOA) using 4-microphone USB arrays (ReSpeaker).
*   **Pattern Recognition:** Real-time local classification of 500+ sounds using YAMNet Edge AI.
*   **Scene Analysis:** Deep contextual understanding of audio clips and speech using Gemini (audio input needs the Gemini API).

## 💡 Advanced Lighting
*   **Reactive Visuals:** WS2812/NeoPixel effects that flash and morph in sync with live audio beats, and an equalizer from the live spectrum.
*   **Modular Library:** 123 effects including Physics simulations (Fire, Water), Ambient environments (Starry Night, Forest), Rhythmic patterns (BPM-sync), Special effects (Matrix, DNA, Morse) and 2D matrix effects (fire, plasma, digital rain, scrolling Latin / Cyrillic text, clock, a spectrum equalizer from the microphone).
*   **Smooth Output:** the effects run on a clock (speed is a multiplier, independent of the frame rate), with gamma correction, perceived brightness and cross-fades between effects; NaN or out-of-range commands are refused instead of reaching the LEDs.
*   **Standardized Status Indication (USIS):** A high-level system for visual communication of robot states (errors, battery, connection) through predefined LED patterns.
*   **Visual Feedback:** High-density status indicators, progress bars, and battery levels using LED strips and rings.
*   **Strips and Displays:** WS2812B, SK6812 RGBW and APA102/SK9822 strips in any color order (WS2812 over SPI on the Pi 5, without root), supply current limit, LED matrices showing effects or images (the robot face); 7- and 14-segment displays, clocks, bargraphs and dot matrices (TM1637, HT16K33, MAX7219).

## 👁️ Visual Perception
*   **Marker Navigation:** ArUco-based precise indoor localization and marker tracking.
*   **AI Vision:** Scene interpretation, object description, and obstacle detection using multimodal VLMs.
*   **Microwave Perception:** Motion detection through non-metallic obstacles using **RCWL-0516** Doppler radar.
*   **Thermal Vision:** 80x62 temperature image with hottest/coldest pixel and hot spot position (Waveshare MI48 camera), or 32x24 from the low-cost MLX90640.
*   **Depth Sensing:** 8x8 multizone ToF (VL53L5CX/VL53L8CX) as a small point cloud; 64x8 points over 120° from the SEN0682 solid-state LiDAR, also as a LaserScan.

## 🗺️ Navigation & Localization
*   **Autonomous Mapping (SLAM):** Creation of 2D Occupancy Grid maps using LiDAR and `slam_toolbox`.
*   **High-Precision GPS:** Centimeter-level positioning using **GPS RTK** and NTRIP corrections.
*   **Indoor Positioning:** BLE RSSI trilateration and UWB ranging with a DWM1001 tag for environments without GPS.
*   **Motion Sensing:** IMUs from the MPU6050 to the Bosch BMI323 with a BMM350 magnetometer.

## 📡 Decentralized Communication
*   **Swarm Networking:** Reliable long-range communication (up to 1km+) using LoRa Mesh (Meshtastic) or HC-12 wireless serial.
*   **Consensus:** Distributed decision-making and shared state across multiple robots.
*   **Bridges:** Bi-directional gateways for MQTT, Modbus RTU, CAN Bus, and LTE/4G.

## 🔌 Microcontroller Blocks
*   **ESP32 / Pico over micro-ROS:** motors with an encoder speed loop, IMU, range sensors with an obstacle stop, servos, an LED strip with effects computed on the board, GPIO and ADC, as ordinary ROS 2 topics; on dual-core boards the control loop runs on its own core.

## 🎮 Universal Control
*   **Multi-Modal Input:** Control robots via Joysticks (Bluetooth/USB), Keyboards, Web UI, Telegram Bot, or Hand Gestures (MediaPipe).
*   **Semantic Mapping:** Abstracting raw hardware inputs (SBUS, CRSF, PPM) into meaningful robot commands (Twist).

## 🤖 AI Agents
*   **MCP Server:** Claude and other MCP clients read the robot's sensors and call a whitelist of tools; motion goes through the mux, the emergency stop can be engaged by the model but released only by a person, every call is logged.
*   **Local or Cloud Models:** Gemini, OpenAI-compatible servers, Ollama and llama.cpp behind the same agent node.

## 🛑 Motion Safety
*   **Sensor Watchdog:** every sensor node reports OK / WARN / ERROR on `/diagnostics`; a threshold on any value (too close, cliff, CO2, battery) becomes a Bool alert that switches a relay or stops the robot through the mux.
*   **People Nearby:** an mmWave radar (LD2450 / LD6004) stops the robot while a person is closer than a set distance, and lets it go on when they step back (a safety input of the cmd_vel mux).
*   **One path to the motors:** every velocity source publishes to its input of `cmd_vel_mux`; only the mux output drives the wheels (rover) or the gait (hexapod).
*   **Microcontroller safety net:** motors on an ESP32 / Pico (micro-ROS) stop by themselves when commands stop, the Pi or the agent goes away, or the board's stop button is pressed.
*   **Validated commands:** every actuator node is tested with NaN, infinities, empty and oversized messages; a bad value is dropped or stops the motor, never reaches the hardware as full scale.
*   **Emergency stop:** latched, from a topic or a normally-closed GPIO button, released by a service call; LLM tools refuse motion, PWM and relays while it is active.

## 💾 Hardware Abstraction
*   **Unified HAL:** Standardized access to GPIO (gpiozero on lgpio, libgpiod in C++) and I2C (smbus2) with built-in mock support for development without hardware.
*   **No silent simulation:** a node whose hardware is missing stops with an error; simulated data only with `mock_hardware:=true`.

## 🔒 Security
*   **Unprivileged container:** nodes run as user `xpi` with only the devices passed in (root only on request, for WS2812 over `/dev/mem`).
*   **MQTT over TLS:** certificates and the password come from files or the environment, never from ROS parameters; a clear-text password to a remote broker is refused.