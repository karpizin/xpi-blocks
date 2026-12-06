# XPI-Blocks: Library Index

This index provides direct links to the documentation for every implemented block in the library.

Every sensor node also reports its health on `/diagnostics` and can raise a threshold alert on
`~/alert`: see [Sensor Health and Threshold Alerts](SENSOR_DIAGNOSTICS.md). Motor, ESC and servo
nodes are lifecycle nodes with a guaranteed stop on deactivate: see
[Actuator Lifecycle](ACTUATOR_LIFECYCLE.md).

## 📦 Projects (Integrated Systems)
*   **Rover (TB6612)** - `ros2 launch xpi_projects rover_tb6612.launch.py`: motor driver + [diff drive](../blocks/actuators/diff_drive/README.md) + [cmd_vel mux with emergency stop](../blocks/actuators/cmd_vel_mux/README.md).
*   **Rover with a microcontroller** - `ros2 launch xpi_projects rover_mcu.launch.py`: motors, encoders and the stop button on an [ESP32 / Pico over micro-ROS](../blocks/mcu/xpi_mcu/README.md); diff drive, mux and odometry on the Pi.
*   **[Hexapod](../projects/hexapod_master/README.md)** - Six-legged walker: IK, gaits, leveling and emergency stop up to the foot targets; the servo output is not written yet ([operations guide](../projects/hexapod_master/docs/OPERATIONS_GUIDE.md)).
*   **[Smart Motor Unit](../projects/smart_motor/README.md)** - Closed-loop motor control (Driver + Encoder + Current).
*   **[Weather Station](../projects/weather_station/README.md)** - Integrated environment monitor (BME280 + CCS811 + MAX44009).
*   **[SwarmNet](../projects/swarm_net/README.md)** - Decentralized swarm protocol over LoRa mesh (concept and plan).

## 🛑 Motion & Safety
*   **[cmd_vel Mux & Emergency Stop](../blocks/actuators/cmd_vel_mux/README.md)** - Priorities between velocity sources, timeouts, latched e-stop (topic / GPIO button / release service); `estop_lifecycle_manager_node` deactivates the lifecycle drivers while the stop holds or the mux is silent.
*   **[Differential Drive](../blocks/actuators/diff_drive/README.md)** - Twist from the mux to two wheel speeds, with acceleration limit and command timeout.
*   **[Wheel Odometry](../blocks/navigation/wheel_odometry/README.md)** - `/odom` and TF from two wheel encoders.
*   **[Real-time C++ nodes (`xpi_realtime`)](../src/xpi_realtime/README.md)** - Encoder, steppers, HX711, LD19 with libgpiod and real-time threads.

## 🛠 Developer Tools
*   **[xpi_doctor](../src/xpi_tools/README.md#-xpi_doctor-hardware-check)** - Checks the Pi, finds I2C / serial / 1-Wire devices, names the block to start; an optional LLM step for what the rules cannot decide.
*   **[xpi-top Monitor](../src/xpi_tools/README.md)** - TUI dashboard for viewing sensor data (SSH-friendly).

## 🎙️ Audio & Sound Intelligence
*   **[Speech-to-Text (Whisper)](../blocks/audio/whisper_stt/README.md)** - Local speech recognition using faster-whisper.
*   **[Text-to-Speech (Piper)](../blocks/audio/piper_tts/README.md)** - High-quality local neural voice output.
*   **[Audio Beat Detector](../blocks/sensors/audio/beat_detector/README.md)** - Real-time musical beat tracking and rhythm analysis.
*   **[ReSpeaker Mic Array v2.0](../blocks/sensors/audio/respeaker/README.md)** - 4-mic array with Direction of Arrival (DOA) and voice detection.
*   **[Audio Level Monitor](../blocks/sensors/audio/analyzer/README.md)** - Real-time noise level (dB) and RMS monitoring.
*   **[YAMNet Sound Classifier](../blocks/sensors/audio/yamnet/README.md)** - Local Edge AI classification of 500+ sound types (Siren, Bark, etc.).
*   **[Audio Scene Analyzer (LLM)](../blocks/llm/audio_analyzer/README.md)** - A clip recorded when it gets loud, described by a multimodal model (Gemini).

## 👁️ Vision & AI (CV / VLM / MCP)
*   **[LiDAR Strategy](../docs/LIDAR_STRATEGY.md)** - Technical guide on choosing between 1D, 2D, and 3D distance sensors.
*   **[MCP Server](../blocks/llm/mcp_server/README.md)** - Standard MCP server for Claude and other MCP clients: tool whitelist, motion through the mux, e-stop only a person can release, audit log.
*   **[MCP Agent Node](../blocks/llm/mcp_agent/README.md)** - **The Brain.** Context-aware host for real-time sensor monitoring and tool orchestration (Gemini by default, or a local model).
*   **[LLM Tool Calling](../blocks/llm/tool_calling/README.md)** - LLM function calls for relays and allowed PWM channels; refused under the emergency stop.
*   **[VLM Observer](../blocks/llm/vlm_observer/README.md)** - Scene description using Vision-Language Models.
*   **[Camera (USB/CSI)](../blocks/sensors/camera/README.md)** - Standard V4L2 camera setup.
*   **[Thermal Camera 80×62 (MI48)](../blocks/sensors/camera/thermal_mi48/README.md)** - Waveshare thermal HAT/module: temperature image, min/max and hot spot (I2C + SPI).
*   **[Thermal Camera 32×24 (MLX90640)](../blocks/sensors/camera/thermal_mlx90640/README.md)** - Low-cost thermal camera, same topics as the MI48 (I2C).
*   **[ArUco Navigation](../blocks/vision/aruco_navigation/README.md)** - Precise visual positioning using fiducial markers.
*   **[Sonar Trend Analysis](../blocks/llm/sonar_trend_analysis/README.md)** - Intelligent obstacle distance analysis.
*   **[Sonar Pattern Analysis](../blocks/llm/sonar_pattern_analysis/README.md)** - Identifying movement patterns.

## 📡 Communication & Interfaces
*   **[MQTT Bridge](../blocks/comms/mqtt_bridge/README.md)** - Bidirectional gateway to Home Assistant / IoT (Smart Gateway with JSON support), TLS and password from a file or the environment.
*   **[Raw LoRa (SX1276/SX1278)](../blocks/comms/lora_raw/README.md)** - Low-level long-range SPI radio communication.
*   **[Meshtastic LoRa Mesh & Swarm](../blocks/comms/meshtastic/README.md)** - Positions, commands and votes between robots over a LoRa mesh; neighbour avoidance through the mux.
*   **[HC-12 Wireless Serial](../blocks/comms/hc12/README.md)** - Long-range 433MHz wireless UART bridge.
*   **[ESP32 / Pico smart block (micro-ROS)](../blocks/mcu/xpi_mcu/README.md)** - Firmware for an ESP32 / S3 / C3 or Pico / Pico 2 next to the Pi: two motors with an encoder speed loop, stop button, battery; optional modules for an IMU, range sensors with an obstacle stop, servos, an LED strip with on-board effects, GPIO / ADC; watchdogs on the board; USB serial or Wi-Fi.
*   **[Universal Serial Bridge](../blocks/comms/serial_bridge/README.md)** - Bidirectional UART communication (Arduino/ESP32).
*   **[Modbus RTU Master](../blocks/comms/modbus_rtu/README.md)** - Generic RS-485 reader for industrial sensors.
*   **[LTE / 4G Modem](../blocks/comms/lte_4g/README.md)** - Cellular communication, SMS and GPS (SIM7600).
*   **[Real-Time Clock (RTC)](../blocks/comms/rtc/README.md)** - Accurate timekeeping without internet (DS3231/DS1307).
*   **[BLE Bridge](../blocks/comms/ble_bridge/README.md)** - Smartphone control via Bluetooth Low Energy (GATT).
*   **[CAN Bus (MCP2515)](../blocks/comms/can_bus/README.md)** - SocketCAN bridge for automotive/industrial hardware.

## 🎮 Inputs (Human & RC)
*   **[Joystick / Gamepad](../blocks/inputs/joystick/README.md)** - Bluetooth/USB gamepad (Xbox/PS4) teleop.
*   **[Web Virtual Joystick](../blocks/inputs/web_joystick/README.md)** - Smartphone control via browser.
*   **[Telegram Bot Control](../blocks/inputs/telegram_bot/README.md)** - Remote control via chat interface.
*   **[Gesture Control (MediaPipe)](../blocks/inputs/gesture_control/README.md)** - Hand tracking for robot control.
*   **[Joy Mapper (Universal)](../blocks/inputs/joy_mapper/README.md)** - Map Joystick/RC to robot commands (Twist/Bool).
*   **[Mouse & Touchpad](../blocks/inputs/mouse/README.md)** - Use mouse as a joystick (Velocity/Position control).
*   **[Keyboard Teleop](../blocks/inputs/keyboard/README.md)** - Control robot with keyboard arrows.
*   **[Rotary Encoder (GPIO)](../blocks/inputs/rotary_encoder/README.md)** - Quadrature encoder for dials or motor odometry.
*   **[RC Receiver (SBUS)](../blocks/inputs/rc_sbus/README.md)** - FrSky/Futaba radio integration.
*   **[RC Receiver (CRSF)](../blocks/inputs/rc_crsf/README.md)** - TBS Crossfire / ELRS integration.
*   **[RC Receiver (PPM)](../blocks/inputs/rc_ppm/README.md)** - Legacy PPM radio integration.
*   [**RC Interpreter**](../blocks/inputs/rc_interpreter/README.md) - Map RC channels to Twist/Commands with Expo and Deadzone.

## 🌡️ Sensors (Environment & Weather)
*   **[SCD40 / SCD41 CO2 Sensor](../blocks/sensors/environment/scd4x/README.md)** - True NDIR CO2, Temperature, and Humidity (I2C).
*   **[STCC4 CO2 Sensor](../blocks/sensors/environment/stcc4/README.md)** - Tiny thermal-conductivity CO2 sensor with temperature, humidity and pressure compensation (I2C).
*   **[AHT10 / AHT20](../blocks/sensors/environment/aht20/README.md)** - High-precision temperature and humidity (I2C).
*   **[SHT30 / SHT31 / SHT35](../blocks/sensors/environment/sht3x/README.md)** - High-precision temperature and humidity (Sensirion I2C).
*   **[HTU21D / SHT20](../blocks/sensors/environment/htu21d/README.md)** - Reliable temperature and humidity (I2C).
*   **[DHT11 / DHT22 Temperature](../blocks/sensors/dht/README.md)** - Low-cost temp/humidity sensor (GPIO).
*   **[BME280 Environment](../blocks/sensors/environment/README.md)** - Temperature, Humidity, Pressure (I2C).
*   **[BME680 Environment](../blocks/sensors/bme680/README.md)** - Gas, Temperature, Humidity, Pressure (I2C).
*   **[HDC1080 Temp/Humidity](../blocks/sensors/environment/hdc1080/README.md)** - High-precision digital humidity and temperature.
*   **[BH1750 Light Sensor](../blocks/sensors/bh1750/README.md)** - Ambient light intensity (Lux).
*   **[OPT3001 Light Sensor](../blocks/sensors/opt3001/README.md)** - High-precision ambient light (Lux).
*   **[MAX44009 Light Sensor](../blocks/sensors/max44009/README.md)** - Ultra-wide dynamic range lux meter.
*   **[TSL2561 Light Sensor](../blocks/sensors/tsl2561/README.md)** - Dual-diode wide dynamic range light sensor.
*   **[TSL2591 Light Sensor](../blocks/sensors/tsl2591/README.md)** - High Dynamic Range Light Sensor (I2C).
*   **[VEML7700 Light Sensor](../blocks/sensors/veml7700/README.md)** - High accuracy ambient light, 0.004 to 120 000 lux with auto range (I2C).
*   **[VEML6070 UV Sensor](../blocks/sensors/environment/uv_veml6070/README.md)** - Ultraviolet light intensity (I2C).
*   **[LTR-390 UV Sensor](../blocks/sensors/environment/uv_ltr390/README.md)** - UV index and ambient light (I2C).
*   **[TCS34725 Color Sensor](../blocks/sensors/tcs34725/README.md)** - RGB color and light sensor with IR filter.
*   **[APDS-9960 RGB, Gesture & Proximity](../blocks/sensors/apds9960/README.md)** - Ambient light, colour, proximity and swipe gestures (I2C).
*   **[TCS3200 Color Sensor](../blocks/sensors/color/tcs3200/README.md)** - Color-to-frequency converter (GPIO; C++, frequency from kernel edge timestamps).
*   **[AS7341 Spectral Sensor](../blocks/sensors/as7341/README.md)** - 11-Channel spectral color analyzer.
*   **[RFID/NFC (PN532)](../blocks/sensors/nfc/README.md)** - Contactless tag identification via I2C.
*   **[Anemometer Wind Speed](../blocks/sensors/anemometer/README.md)** - Mechanical cup anemometer (GPIO).
*   **[Wind Vane (Analog)](../blocks/sensors/environment/wind_vane/README.md)** - Wind direction (16 points, Analog).
*   **[Wind Vane (Digital)](../blocks/sensors/environment/wind_vane_digital/README.md)** - High-precision wind direction (AS5600 I2C).
*   **[Rain Gauge](../blocks/sensors/environment/rain_gauge/README.md)** - Precipitation intensity and total (GPIO).
*   **[RCWL-0516 Doppler Radar](../blocks/sensors/movement/rcwl0516/README.md)** - Microwave motion detection through obstacles.
*   **[mmWave Radar LD2450 / LD6004](../blocks/sensors/movement/mmwave_radar/README.md)** - Positions of up to 3 people (2D / 3D) over UART, with a stop signal for the cmd_vel mux.
*   **[PIR Motion Sensor](../blocks/sensors/movement/pir/README.md)** - Basic infrared motion detection (GPIO).
*   **[CCS811 Air Quality](../blocks/sensors/ccs811/README.md)** - eCO2 and TVOC sensor.
*   **[SGP30 Air Quality](../blocks/sensors/environment/sgp30/README.md)** - High-performance TVOC and eCO2 sensor.
*   **[MICS-6814 Triple Gas](../blocks/sensors/mics6814/README.md)** - CO, NO2, and NH3 analog gas sensor.
*   **[PMS5003 Particulate Matter](../blocks/sensors/pms5003/README.md)** - PM1.0, PM2.5, PM10 laser dust sensor.
*   **[BMV080 Particulate Matter](../blocks/sensors/environment/bmv080/README.md)** - Fanless PM1/PM2.5/PM10 sensor on the DFRobot Gravity module (I2C or Modbus UART).
*   **[BMP085/180 Pressure](../blocks/sensors/environment/README.md)** - Barometric pressure and altitude (I2C).
*   **[DS18B20 Temperature](../blocks/sensors/temperature/README.md)** - Waterproof 1-Wire temperature sensor.
*   **[HR202 Humidity Sensor](../blocks/sensors/hr202/README.md)** - Low-cost analog resistive humidity sensor.
*   **[KY-013 Thermistor](../blocks/sensors/ky013/README.md)** - Analog NTC thermistor module.
*   **[HC-SR04 Sonar](../blocks/sensors/range/README.md)** - Ultrasonic distance measurement (GPIO; C++, echo timed by the kernel).
*   **[LDROBOT LD19 / D300](../blocks/sensors/lidar/ldrobot_ld19/README.md)** - 360° 2D LiDAR scanner for SLAM.
*   **[DFRobot SEN0682 64×8 dToF](../blocks/sensors/lidar/dfrobot_sen0682/README.md)** - Solid-state LiDAR, 120°×20°, 0.1–5 m: point cloud, depth image, scan and nearest obstacle (UART).
*   **[VL53L1X ToF Sensor](../blocks/sensors/range/vl53l1x/README.md)** - Precision laser distance measurement (I2C).
*   **[VL53L5CX / VL53L8CX Multizone ToF](../blocks/sensors/range/vl53lxcx/README.md)** - 8×8 "mini depth camera": PointCloud2, depth image and nearest obstacle (I2C).
*   **[TFmini Plus LiDAR](../blocks/sensors/range/tfmini_plus/README.md)** - Outdoor long-range distance measurement up to 12m (UART).
*   **[TF02-Pro & TF03-100 LiDAR](../blocks/sensors/range/tf_long_range/README.md)** - Industrial long-range LiDARs up to 100m+ (UART).
*   **[MPU6050 IMU](../blocks/sensors/imu/README.md)** - Accelerometer and Gyroscope (6-DOF).
*   **[MPU9250 IMU](../blocks/sensors/imu/mpu9250/README.md)** - 9-DOF sensor (Accel, Gyro, Mag) via I2C.
*   **[BNO055 IMU](../blocks/sensors/imu/bno055/README.md)** - Intelligent 9-DOF orientation with sensor fusion (I2C).
*   **[BMI323 IMU + BMM350 Magnetometer](../blocks/sensors/imu/bmi323/README.md)** - Bosch 6-axis IMU with an optional TMR magnetometer and factory compensation (I2C).
*   **[HX711 Weight Sensor](../blocks/sensors/weight/hx711/README.md)** - Precision 24-bit ADC for load cells and weight measurement (GPIO).
*   **[Analog Input (ADS1115)](../blocks/sensors/analog_input/README.md)** - Reading analog sensors (Soil, Gas, Light, etc.).
*   **[Digital Input](../blocks/sensors/digital_input/README.md)** - Buttons, switches, IR obstacles.

## 🗺️ Navigation & Localization
*   **[2D LiDAR SLAM](../blocks/navigation/slam/README.md)** - Real-time mapping using Slam Toolbox and LD19.
*   **[GPS RTK (Precise)](../blocks/sensors/navigation/gps_rtk/README.md)** - Centimeter-level positioning for outdoor navigation.
*   **[Optical Flow (PMW3901)](../blocks/navigation/optical_flow/README.md)** - 2D ground tracking for precise indoor velocity and displacement (SPI).
*   **[GPS/GNSS NMEA](../blocks/sensors/gps_nmea/README.md)** - Standard GPS tracking via UART.
*   **[QMC5883L Compass](../blocks/sensors/magnetometer_qmc5883l/README.md)** - 3-Axis digital magnetometer for heading.
*   **[UWB Beacon SLAM (Indoor)](../blocks/navigation/uwb_beacons/README.md)** - Indoor SLAM using radio beacons: DWM1001 tag (PANS firmware, UART) or simulated anchors.
*   **[BLE Beacon SLAM](../blocks/navigation/ble_slam/README.md)** - Indoor localization using Bluetooth Low Energy RSSI trilateration, and range-only SLAM (pose graph) for unknown beacons.
*   **[BLE Beacon Ranging (RSSI)](../blocks/navigation/ble_beacons/README.md)** - Low-cost RSSI-based indoor ranging.

## 🔋 Power & Energy
*   **[INA219 Power Monitor](../blocks/power/ina219/README.md)** - Voltage, Current, Power sensor (I2C).
*   **[MAX17048 Battery Gauge](../blocks/power/max17048/README.md)** - Accurate LiPo fuel gauge (I2C).
*   **[IP5306 Power Bank IC](../blocks/power/ip5306/README.md)** - Battery level in 25 % steps and charging state of budget UPS HATs (I2C).
*   **[SW6106 Fast Charge Power Bank IC](../blocks/power/sw6106/README.md)** - Battery voltage, current and charge of the Waveshare Li-ion Battery HAT (I2C).
*   **[ACS712 Current Sensor](../blocks/power/acs712/README.md)** - Analog Hall-effect current sensor (via ADS1115).
*   **[MAX471 Voltage/Current](../blocks/power/max471/README.md)** - Analog V/A sensor (via ADS1115).
*   **[EPEver Tracer MPPT](../blocks/power/epever_mppt/README.md)** - Solar charge controller monitoring (Modbus RS-485).

## 💾 Storage & Memory
*   **[AT24Cxxx EEPROM](../blocks/storage/eeprom/README.md)** - Non-volatile I2C memory for config and state.
*   **[W25Qxx SPI Flash](../blocks/storage/w25qxx/README.md)** - High-speed SPI Flash memory (2MB - 16MB).

## ⚙️ Actuators (Motion & Expansion)
*   [**MCP4725 DAC**](../blocks/actuators/mcp4725/README.md) - Generate true analog voltage (0-VCC) via I2C.
*   [**I2C Multiplexer (TCA9548A)**](../blocks/actuators/i2c_mux/README.md) - Switch between 8 I2C buses to resolve address conflicts.
*   [**GPIO Expander (MCP23017)**](../blocks/actuators/gpio_expander/mcp23017/README.md) - 16 additional digital I/O pins via I2C.
*   **[Analog Mux (CD74HC4067)](../blocks/sensors/analog_input/cd74hc4067/README.md)** - 16-channel analog input expander.
*   **[Output Shift Register (74HC595)](../blocks/actuators/shift_registers/74hc595/README.md)** - 8-bit serial-to-parallel expander (GPIO).
*   **[Input Shift Register (74HC165)](../blocks/sensors/digital_input/74hc165/README.md)** - 8-bit parallel-to-serial expander (GPIO).
*   [**DC Motor (TB6612 / DRV8833)**](../blocks/actuators/motors_dc/README.md) - Dual DC motor driver control via GPIO.
*   [**High-Power DC Motor (VNH2SP30)**](../blocks/actuators/motors_dc/vnh2sp30.md) - Heavy-duty motor control (30A).
*   [**I2C DC Motor Driver (PCA9685)**](../blocks/actuators/motors_i2c/README.md) - Control DC motors via I2C PWM expander.
*   [**DC/Stepper (L298N)**](../blocks/actuators/motors_dc/README.md) - High power motor driver.
*   **[ESC BLDC Motor](../blocks/actuators/motors_esc/README.md)** - Brushless motor control (Drone/Car).
*   **[Direct GPIO Servo](../blocks/actuators/servos/direct_gpio/README.md)** - Single servo via GPIO (Software PWM).
*   **[Servo Controller (PCA9685)](../blocks/actuators/servos/README.md)** - 16-channel PWM servo driver.
*   **[Stepper (ULN2003)](../blocks/actuators/steppers/README.md)** - Cheap 5V unipolar stepper motor.
*   **[Stepper (A4988/DRV8825)](../blocks/actuators/steppers/README.md)** - Precision bipolar stepper driver.

## 💡 Actuators (Visual & Output)
*   **[Buzzer & Melodies](../blocks/actuators/buzzer/README.md)** - Status beeps and RTTTL music (GPIO/PWM).
*   **[Relay Module](../blocks/actuators/relays/README.md)** - Switching high-voltage/current loads.
*   **[OLED Display (SSD1306)](../blocks/actuators/oled_displays/README.md)** - Small graphical display (I2C).
*   **[TFT SPI Display (ST7789)](../blocks/actuators/displays/tft_spi/README.md)** - Color IPS/TFT display supporting ROS2 Images and layered JSON drawing.
*   **[LCD 1602 Display](../blocks/actuators/lcd1602/README.md)** - Character LCD (16x2) via I2C.
*   **[LED Matrix (MAX7219)](../blocks/actuators/led_displays/README.md)** - 8x8 dot matrix display.
*   **[7-Segment (TM1637)](../blocks/actuators/led_displays/README.md)** - 4/6-digit display: numbers with a decimal point, clock with a colon, scrolling text.
*   **[HT16K33 LED Backpacks](../blocks/actuators/led_displays/README.md#ht16k33-led-backpacks-714-segment-matrices-bargraph)** - I2C 7/14-segment displays (chainable), 8x8/16x8/bicolor matrices, 24-bar bargraph.
*   **[Addressable LED Strips](../blocks/actuators/leds/ws2812_effects/README.md)** - WS2812B/NeoPixel, SK6812 RGBW and APA102/SK9822 (SPI) strips and matrices, any color order, 123 effects (2D matrix effects, audio spectrum, scrolling text), gamma, brightness and cross-fades.
*   **[LED Simulator (web preview)](../blocks/actuators/leds/led_web_preview/README.md)** - Every LED effect in the browser as a strip, ring or matrix, with a remote, a test song and the browser microphone; no strip needed.
*   **[Status Indicator (USIS)](../blocks/actuators/leds/status_indicator/README.md)** - Standardized visual system status manager.
*   **[LED Bar (MY9221)](../blocks/actuators/leds/README.md)** - 10-segment LED bar graph.

## 🎭 Human-Computer Interaction (HCI)
*   **[Robot Face Expressions](../blocks/hci/robot_face/README.md)** - Procedural animated eyes for any display.
