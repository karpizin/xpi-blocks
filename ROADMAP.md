# XPI-Blocks: Device Roadmap

What is implemented, what comes next and on which platforms it runs. Open engineering work
(hardware verification, CI, safety) is in [Next Key Tasks](docs/NEXT_KEY_TASKS.md); what changed in
each release is in the [CHANGELOG](CHANGELOG.md).

## 🛠 Platforms (OS, ROS 2 & Python)

| ROS 2 Distro | Ubuntu | Python | End of life | XPI-Blocks |
| :--- | :--- | :--- | :--- | :--- |
| **Humble Hawksbill** | **22.04 LTS** | **3.10** | May 2027 | ⭐ **Supported**: CI, the Docker image and every test run on Humble |
| Jazzy Jalisco | 24.04 LTS | 3.12 | May 2029 | Not built or tested yet: the next target (see below) |
| Lyrical Luth | 26.04 LTS | | May 2031 | Not built or tested |
| Kilted Kaiju | 24.04 | 3.12 | Dec 2026 | Not planned (not LTS) |
| Iron / Foxy | 22.04 / 20.04 | | ended | No |

**Raspberry Pi 5:** Ubuntu 22.04, which Humble needs, does not support the Pi 5. On a Pi 5 run
Raspberry Pi OS (64-bit) with the [Docker image](docs/DEPLOYMENT_DOCKER.md): the image brings
Ubuntu 22.04 and Humble, and GPIO goes through `/dev/gpiochip0` on every Pi. On a Pi 4 or Zero 2W
either way works ([manual installation](docs/MANUAL_INSTALLATION.md) on Ubuntu 22.04).

**Humble ends in May 2027.** Moving to Jazzy (Ubuntu 24.04, Python 3.12, native on the Pi 5) is
the next platform step: build and test the packages on Jazzy in CI, then publish a Jazzy image.

## ✅ Implemented

### Communication & Comms (Wireless & Wired)
*   **Serial Bridge (UART / Arduino / ESP32)** -> `xpi_comms/serial_bridge`
*   **micro-ROS firmware (ESP32 / Raspberry Pi Pico)** -> `firmware/xpi_mcu`, `xpi_projects/rover_mcu.launch.py`
*   **MQTT Bridge (Standardized Telemetry)** -> `xpi_comms/mqtt_bridge_node`
*   **Web Virtual Joystick (Browser + WebSocket)** -> `xpi_inputs/web_joystick_node`
*   **LoRa Raw Radio (SX1276/SX1278)** -> `xpi_comms/lora_raw_node`
*   **CAN Bus Interface (MCP2515)** -> `xpi_comms/can_bridge_node`
*   **RTK GPS Integration (u-blox ZED-F9P)** -> `xpi_sensors/gps_rtk_node`
*   **NTRIP Client (RTCM Corrections)** -> `xpi_sensors/ntrip_client_node`

### Sensors (Environment & Light)
*   **Bosch BME280 / BME680 (I2C/SPI)** -> `xpi_sensors/bme280`
*   **Bosch BMP085 / BMP180 / BMP280** -> `xpi_sensors/bmp085`
*   **Sensirion SHT30 / SHT31 / SHT35** -> `xpi_sensors/sht3x_node`
*   **AHT10 / AHT20 (I2C Humidity/Temp)** -> `xpi_sensors/aht20`
*   **BH1750 / TSL2561 / TSL2591 / OPT3001 / MAX44009 (Lux Meter)** -> `xpi_sensors/bh1750_node`, `tsl2561_node`, `tsl2591_node`, `opt3001_node`, `max44009_node`
*   **HTU21D / SHT20 (I2C)** -> `xpi_sensors/htu21d_node`
*   **HDC1080 Temp/Humidity** -> `xpi_sensors/hdc1080_node`
*   **Sciosense CCS811 Air Quality (VOC)** -> `xpi_sensors/ccs811_node`
*   **Sensirion SCD40 / SCD41 (True CO2 NDIR)** -> `xpi_sensors/scd4x_node`
*   **Sensirion SGP30 Gas/eCO2 (I2C)** -> `xpi_sensors/sgp30_node`
*   **PMS5003 Dust Sensor (PM1.0/2.5/10)** -> `xpi_sensors/pms5003_node`
*   **VEML6070 (UV Light)** -> `xpi_sensors/veml6070_node`
*   **LTR-390 (UV Index + Light)** -> `xpi_sensors/ltr390_node`
*   **VEML7700 (High Accuracy Ambient Light)** -> `xpi_sensors/veml7700_node`
*   **Analog Sensor Interpreter (via ADS1115)** -> `xpi_sensors/analog_sensor_interpreter`
*   **Sensirion STCC4 (Miniature CO2)** -> `xpi_sensors/stcc4_node`
*   **Bosch BMV080 (Fanless PM, DFRobot Gravity module)** -> `xpi_sensors/bmv080_node`
*   **Hi-Link mmWave Radars LD2450 / LD6004 (people positions, stop signal)** -> `xpi_sensors/mmwave_radar_node`

### Sensors (Motion, Distance & Lidar)
*   **Ultrasonic HC-SR04 / JSN-SR04T (GPIO)** -> `xpi_realtime/sonar_node` (C++)
*   **MPU6050 / MPU9250 (6/9-DOF IMU)** -> `xpi_sensors/mpu6050`
*   **Bosch BNO055 Absolute Orientation** -> `xpi_sensors/bno055_node`
*   **Bosch BMI323 IMU + BMM350 Magnetometer** -> `xpi_sensors/bmi323_node`
*   **Waveshare 80x62 Thermal Camera (MI48)** -> `xpi_sensors/thermal_mi48_node`
*   **MLX90640 32x24 Thermal Camera** -> `xpi_sensors/thermal_mlx90640_node`
*   **UWB Ranging (Qorvo DWM1001, PANS firmware)** -> `xpi_navigation/uwb_ranging_node`
*   **ST VL53L1X Time-of-Flight (ToF)** -> `xpi_sensors/vl53l1x_node`
*   **ST VL53L5CX / VL53L8CX Multizone ToF (8x8)** -> `xpi_sensors/vl53lxcx_node`
*   **TF-Luna / TFmini Plus (Lidar Range)** -> `xpi_sensors/tfmini_plus_node`
*   **LDROBOT LD19 / D300 (360 Lidar)** -> `xpi_realtime/ld19_node` (C++)
*   **DFRobot SEN0682 64x8 dToF Solid-State LiDAR** -> `xpi_sensors/dtof64x8_node`
*   **RCWL-0516 Doppler Radar** -> `xpi_sensors/rcwl0516_node`
*   **PIR Motion Sensors (HC-SR501, AM312)** -> `xpi_sensors/pir_node`
*   **HX711 (Load Cell / Weight Sensor)** -> `xpi_realtime/hx711_node` (C++; the launch file stays `xpi_sensors/hx711.launch.py`)

### Inputs (Human & RC)
*   **Joystick / Gamepad (Standard USB/BT)** -> `joy_linux/joy_node` via `xpi_inputs/launch/joystick.launch.py`
*   **Keyboard-as-Gamepad** -> `xpi_inputs/keyboard_to_joy_node`
*   **Rotary Encoder (GPIO)** -> `xpi_realtime/rotary_encoder_node` (C++)
*   **RC Receivers (SBUS, CRSF, PPM)** -> `xpi_inputs/sbus_receiver_node`, `xpi_inputs/crsf_receiver_node`, `xpi_inputs/ppm_receiver_node`
*   **Telegram Bot Control** -> `xpi_inputs/telegram_bot_node`
*   **Gesture Control (MediaPipe)** -> `xpi_inputs/gesture_control_node`
*   **Joy Mapper (Universal Input Translator)** -> `xpi_inputs/joy_mapper_node`

### Power, Storage & Memory
*   **INA219 Power Monitor (Voltage/Current)** -> `xpi_sensors/ina219_node`
*   **MAX471 Voltage/Current Sensor** -> `xpi_sensors/analog_sensor_interpreter_node` (type `max471`, via ADS1115)
*   **ACS712 Current Sensor** -> `xpi_sensors/analog_sensor_interpreter_node` (type `acs712`, via ADS1115)
*   **MAX17048 Battery Fuel Gauge** -> `xpi_sensors/max17048_node`
*   **IP5306 Power Bank IC (I2C)** -> `xpi_sensors/ip5306_node`
*   **SW6106 Fast Charge Power Bank IC** -> `xpi_sensors/sw6106_node`
*   **AT24Cxxx EEPROM (I2C)** -> `xpi_commons/eeprom_node`
*   **W25Qxx Flash (SPI)** -> `xpi_commons/w25qxx_node`

### Actuators & HCI
*   **PCA9685 (16-Ch PWM I2C)** -> `xpi_actuators/pca9685_node`
*   **Addressable LED Strips (WS2812B, SK6812 RGBW, APA102 / SK9822)** -> `xpi_actuators/ws2812_driver`
*   **Status Indicator (USIS Standard)** -> `xpi_actuators/status_indicator_node`
*   **LCD 1602 / OLED SSD1306 (I2C)** -> `xpi_actuators/lcd1602_node`, `xpi_actuators/ssd1306_node`
*   **LED Displays: TM1637, HT16K33 backpacks, MAX7219 matrix** -> `xpi_actuators/tm1637_node`, `ht16k33_node`, `led_matrix_node`
*   **Stepper Drivers (A4988 / DRV8825)** -> `xpi_realtime/a4988_driver_node` (C++)
*   **L298/L293 DC Motor Drivers** -> `xpi_actuators/l298_driver_node`
*   **Servo Controller (PCA9685)** -> `xpi_actuators/pca9685_node`
*   **Buzzer / RTTTL Melodies** -> `xpi_actuators/buzzer_node`

### Tools
*   **Hardware check and device identification** -> `xpi_tools/xpi_doctor`
*   **Terminal sensor dashboard** -> `xpi_tools/xpi_top`

### AI & LLM
*   **MCP Server (Claude and other MCP clients, with safety rules)** -> `xpi_llm/mcp_server_node`
*   **Tool Calling / Function Calling** -> `xpi_llm/tool_calling`
*   **Audio Pattern Analyzer (LLM)** -> `xpi_llm/audio_analyzer_node`
*   **Voice Output (Piper TTS)** -> `xpi_audio/piper_tts_node`
*   **Speech-to-Text (Whisper)** -> `xpi_audio/whisper_stt_node`
*   **Sonar Trend Analysis** -> `xpi_llm/sonar_trend_analyzer`
*   **Facial Expressions (Procedural HCI)** -> `xpi_hci/expression_engine_node`

## 🚧 High Priority (Next Up)
New modules from the 2025–2026 market survey (AliExpress, DFRobot, Waveshare, Hi-Link, Seeed):
*   **HLK-LD2461 radar (24 GHz, 5 targets)** - Needs Hi-Link's serial protocol document to
    decode the coordinates (LD2450 and LD6004 are done).
*   **Feetech STS / SCS bus servos (STS3215, SO-101 / LeRobot arm)** - Position, load and
    temperature of each servo on one half-duplex UART bus.
*   **HUSKYLENS 2 (Kendryte K230)** - On-camera detection (YOLO, faces, tags) over UART/I2C into
    ROS topics; its own MCP service fits next to `mcp_server_node`.
*   **Quectel LG290P quad-band RTK** - Check and extend `gps_rtk_node` for the low-cost Waveshare
    board (L1/L2/L5/E6, RTCM 3 base mode).
*   **Victron VE.Direct Driver** - Support for high-end solar controllers.
*   **3D / Depth Perception Expansion** - Next step after the current RTK and 2D LiDAR baseline.

## 📋 Backlog (Future Supported Sensors)
*   **DPS310** - High-Precision Barometric Pressure.
*   **SPS30** - Industrial-grade PM sensor.
*   **AS5600 Magnetic Encoder** - 12-bit joint positioning.
*   **TMC2209 Silent Steppers** - UART control.
*   **Smart Gripper logic** - Force/position feedback.
*   **Bare BMV080 chip** - Needs Bosch's closed SDK (only the DFRobot Gravity module is supported).
*   **Bosch BMP581** - Barometer on the DFRobot SEN0697 board.
*   **Wi-Fi HaLow (802.11ah) links** - Kilometre-range IP link for robots (Heltec, Seeed modules).
