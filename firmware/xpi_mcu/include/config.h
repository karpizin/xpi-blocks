// xpi_mcu configuration: pins, motor driver, control loop.
//
// Every value can also be set from platformio.ini (build_flags = -DXPI_PIN_ESTOP=22 ...), which
// keeps local changes out of this file. -1 disables a pin.
#pragma once

// ----------------------------------------------------------------------------- identity
// Node name, and the prefix of every topic: /xpi_mcu/motor_a/cmd ... Give a second board
// its own name (-DXPI_NODE_NAME=\"xpi_mcu_arm\") to run both on one robot.
#ifndef XPI_NODE_NAME
#define XPI_NODE_NAME "xpi_mcu"
#endif

// ----------------------------------------------------------------------------- transport
#ifndef XPI_SERIAL_BAUD
#define XPI_SERIAL_BAUD 115200          // the micro-ROS agent must use the same: -b 115200
#endif
#ifndef XPI_AGENT_PORT
#define XPI_AGENT_PORT 8888             // Wi-Fi: UDP port of the agent
#endif

// ----------------------------------------------------------------------------- motor driver
// XPI_DRIVER_DIR_PWM: direction pins + one PWM pin per motor (TB6612FNG: IN1, IN2, PWM;
//                     L298N: IN1, IN2, ENA; a single DIR pin: set IN2 to -1).
// XPI_DRIVER_PWM_PWM: two PWM inputs per motor (DRV8833, L9110S, BTS7960 RPWM/LPWM):
//                     IN1 is driven for forward, IN2 for reverse, PWM pin unused (-1).
// Default: DIR_PWM; the ESP32-C3 (few pins) defaults to PWM_PWM.
#define XPI_DRIVER_DIR_PWM 1
#define XPI_DRIVER_PWM_PWM 2
#ifndef XPI_PWM_FREQ_HZ
#define XPI_PWM_FREQ_HZ 20000           // above hearing; L298N works better at 1000-2000
#endif
#define XPI_PWM_BITS 10                 // duty 0..1023

// ----------------------------------------------------------------------------- pins
#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ESP32-S3 DevKitC-1 and similar. Not used: strapping 0, 3, 45, 46; USB 19, 20; UART0 43, 44
// (the "UART" USB port); 26-37 (flash and octal PSRAM of the N8R8 / N16R8 modules); 38 / 48
// (RGB LED, not a plain one).
#ifndef XPI_PIN_A_PWM
#define XPI_PIN_A_PWM 4
#endif
#ifndef XPI_PIN_A_IN1
#define XPI_PIN_A_IN1 5
#endif
#ifndef XPI_PIN_A_IN2
#define XPI_PIN_A_IN2 6
#endif
#ifndef XPI_PIN_B_PWM
#define XPI_PIN_B_PWM 7
#endif
#ifndef XPI_PIN_B_IN1
#define XPI_PIN_B_IN1 15
#endif
#ifndef XPI_PIN_B_IN2
#define XPI_PIN_B_IN2 16
#endif
#ifndef XPI_PIN_ENC_A1
#define XPI_PIN_ENC_A1 17
#endif
#ifndef XPI_PIN_ENC_A2
#define XPI_PIN_ENC_A2 18
#endif
#ifndef XPI_PIN_ENC_B1
#define XPI_PIN_ENC_B1 8
#endif
#ifndef XPI_PIN_ENC_B2
#define XPI_PIN_ENC_B2 9
#endif
#ifndef XPI_PIN_LED
#define XPI_PIN_LED -1                  // the on-board LED is an addressable RGB one
#endif
#ifndef XPI_PIN_MOTOR_ENABLE
#define XPI_PIN_MOTOR_ENABLE -1
#endif
// suggested: stop button 21, battery 1 (ADC1)

#elif defined(CONFIG_IDF_TARGET_ESP32C3)
// ESP32-C3 DevKitM-1 / SuperMini: only 13 usable GPIOs, so a two-PWM driver (DRV8833,
// L9110S) by default: 4 motor pins instead of 6. Not used: strapping 2, 8, 9; USB 18, 19;
// UART0 20, 21 (serial over the USB bridge of the DevKitM-1; free with native USB or Wi-Fi).
#ifndef XPI_MOTOR_DRIVER
#define XPI_MOTOR_DRIVER XPI_DRIVER_PWM_PWM
#endif
#ifndef XPI_PIN_A_PWM
#define XPI_PIN_A_PWM -1
#endif
#ifndef XPI_PIN_A_IN1
#define XPI_PIN_A_IN1 5
#endif
#ifndef XPI_PIN_A_IN2
#define XPI_PIN_A_IN2 6
#endif
#ifndef XPI_PIN_B_PWM
#define XPI_PIN_B_PWM -1
#endif
#ifndef XPI_PIN_B_IN1
#define XPI_PIN_B_IN1 7
#endif
#ifndef XPI_PIN_B_IN2
#define XPI_PIN_B_IN2 10
#endif
#ifndef XPI_PIN_ENC_A1
#define XPI_PIN_ENC_A1 0
#endif
#ifndef XPI_PIN_ENC_A2
#define XPI_PIN_ENC_A2 1
#endif
#ifndef XPI_PIN_ENC_B1
#define XPI_PIN_ENC_B1 3
#endif
#ifndef XPI_PIN_ENC_B2
#define XPI_PIN_ENC_B2 4
#endif
#ifndef XPI_PIN_LED
#define XPI_PIN_LED -1                  // DevKitM-1: RGB LED on 8; SuperMini: blue LED on 8
#endif
#ifndef XPI_PIN_MOTOR_ENABLE
#define XPI_PIN_MOTOR_ENABLE -1
#endif
// suggested: stop button 20 (native USB or Wi-Fi only); the ADC1 pins 0-4 are the encoders

#elif defined(CONFIG_IDF_TARGET_ESP32)
// ESP32 DevKit (esp32dev). Avoids the strapping pins (0, 2, 5, 12, 15) for outputs and
// GPIO36/39 for interrupts (spurious edges while the ADC / Wi-Fi radio switch on).
#ifndef XPI_PIN_A_PWM
#define XPI_PIN_A_PWM 25
#endif
#ifndef XPI_PIN_A_IN1
#define XPI_PIN_A_IN1 26
#endif
#ifndef XPI_PIN_A_IN2
#define XPI_PIN_A_IN2 27
#endif
#ifndef XPI_PIN_B_PWM
#define XPI_PIN_B_PWM 33
#endif
#ifndef XPI_PIN_B_IN1
#define XPI_PIN_B_IN1 32
#endif
#ifndef XPI_PIN_B_IN2
#define XPI_PIN_B_IN2 13
#endif
#ifndef XPI_PIN_ENC_A1
#define XPI_PIN_ENC_A1 18
#endif
#ifndef XPI_PIN_ENC_A2
#define XPI_PIN_ENC_A2 19
#endif
#ifndef XPI_PIN_ENC_B1
#define XPI_PIN_ENC_B1 16
#endif
#ifndef XPI_PIN_ENC_B2
#define XPI_PIN_ENC_B2 17
#endif
#ifndef XPI_PIN_LED
#define XPI_PIN_LED 2                   // on-board LED of most DevKits
#endif
#ifndef XPI_PIN_MOTOR_ENABLE
#define XPI_PIN_MOTOR_ENABLE -1         // TB6612 STBY: tie to 3.3 V, or give it a pin
#endif

#elif defined(ARDUINO_ARCH_RP2040)
// Raspberry Pi Pico / Pico 2: GP numbers
#ifndef XPI_PIN_A_PWM
#define XPI_PIN_A_PWM 2
#endif
#ifndef XPI_PIN_A_IN1
#define XPI_PIN_A_IN1 3
#endif
#ifndef XPI_PIN_A_IN2
#define XPI_PIN_A_IN2 4
#endif
#ifndef XPI_PIN_B_PWM
#define XPI_PIN_B_PWM 6
#endif
#ifndef XPI_PIN_B_IN1
#define XPI_PIN_B_IN1 7
#endif
#ifndef XPI_PIN_B_IN2
#define XPI_PIN_B_IN2 8
#endif
#ifndef XPI_PIN_ENC_A1
#define XPI_PIN_ENC_A1 10
#endif
#ifndef XPI_PIN_ENC_A2
#define XPI_PIN_ENC_A2 11
#endif
#ifndef XPI_PIN_ENC_B1
#define XPI_PIN_ENC_B1 12
#endif
#ifndef XPI_PIN_ENC_B2
#define XPI_PIN_ENC_B2 13
#endif
#ifndef XPI_PIN_LED
#define XPI_PIN_LED LED_BUILTIN         // Pico W / Pico 2 W: driven through the radio chip
#endif
#ifndef XPI_PIN_MOTOR_ENABLE
#define XPI_PIN_MOTOR_ENABLE -1
#endif

#else
#error "xpi_mcu supports ESP32, ESP32-S3, ESP32-C3 and RP2040/RP2350 boards"
#endif

#ifndef XPI_MOTOR_DRIVER
#define XPI_MOTOR_DRIVER XPI_DRIVER_DIR_PWM
#endif

// ----------------------------------------------------------------------------- stop button
// Off by default (as estop_gpio of cmd_vel_mux_node). Suggested pins: ESP32 23 (21 / 22 are I2C), ESP32-S3 21,
// ESP32-C3 20, Pico GP15.
// The button connects the pin to GND (internal pull-up). Normally closed by default, so a
// broken wire also stops the motors; a normally-open button: -DXPI_ESTOP_NORMALLY_CLOSED=0.
#ifndef XPI_PIN_ESTOP
#define XPI_PIN_ESTOP -1
#endif
#ifndef XPI_ESTOP_NORMALLY_CLOSED
#define XPI_ESTOP_NORMALLY_CLOSED 1
#endif

// ----------------------------------------------------------------------------- motors
#ifndef XPI_INVERT_A
#define XPI_INVERT_A 0                  // motor turns the wrong way
#endif
#ifndef XPI_INVERT_B
#define XPI_INVERT_B 0
#endif
#ifndef XPI_INVERT_ENC_A
#define XPI_INVERT_ENC_A 0              // counts down while the wheel drives forward
#endif
#ifndef XPI_INVERT_ENC_B
#define XPI_INVERT_ENC_B 0
#endif

// Closed loop: encoder ticks per second (X4) of a wheel at command 1.0. 0 = open loop (the
// command is the duty). Measure: drive at command 1.0 on the stand, read the ticks rate.
#ifndef XPI_MAX_TICKS_PER_S
#define XPI_MAX_TICKS_PER_S 0
#endif
#ifndef XPI_KP
#define XPI_KP 0.5f
#endif
#ifndef XPI_KI
#define XPI_KI 2.0f
#endif
#ifndef XPI_KD
#define XPI_KD 0.0f
#endif
#ifndef XPI_FEEDFORWARD
#define XPI_FEEDFORWARD 1.0f            // duty at command 1.0 before the PID corrects
#endif

// ----------------------------------------------------------------------------- timing
#ifndef XPI_CMD_TIMEOUT_MS
#define XPI_CMD_TIMEOUT_MS 500          // no command for this long -> motor stops
#endif
#define XPI_CONTROL_HZ 100
#ifndef XPI_TICKS_HZ
#define XPI_TICKS_HZ 50                 // encoder counts to the Pi
#endif
#define XPI_BATTERY_HZ 2
#define XPI_STATUS_HZ 1                 // /diagnostics and the e-stop state

// ----------------------------------------------------------------------------- battery
// Off by default: an unconnected ADC pin reads noise. Suggested: ESP32 34 (ADC1; ADC2 does not
// work while Wi-Fi is on), ESP32-S3 1 (ADC1), Pico GP26 (ADC0). ESP32-C3: free an encoder pin.
#ifndef XPI_PIN_BATTERY
#define XPI_PIN_BATTERY -1
#endif
#ifndef XPI_BATTERY_DIVIDER
#define XPI_BATTERY_DIVIDER ((100.0f + 22.0f) / 22.0f)   // 100k over 22k: up to 18 V
#endif
#ifndef XPI_ADC_REF
#define XPI_ADC_REF 3.3f
#endif

// =============================================================================
// Peripheral modules. All off by default; each is switched on by its flag or its pin, e.g.
//   build_flags = -DXPI_IMU=XPI_IMU_MPU6050 -DXPI_RANGE=XPI_RANGE_HCSR04 -DXPI_PIN_TRIG=... 
// Lists of pins are written with braces: -DXPI_SERVO_PINS="{12,14}".
// =============================================================================

// ----------------------------------------------------------------------------- I2C bus
// Shared by the IMU, the VL53L0X and the PCA9685.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#define XPI_DEFAULT_SDA 11
#define XPI_DEFAULT_SCL 12
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
#define XPI_DEFAULT_SDA 8               // the usual C3 pair; strapping pins, kept high by the pull-ups
#define XPI_DEFAULT_SCL 9
#elif defined(ARDUINO_ARCH_ESP32)
#define XPI_DEFAULT_SDA 21
#define XPI_DEFAULT_SCL 22
#else
#define XPI_DEFAULT_SDA 20              // Pico: I2C0 on GP20 / GP21 (GP4 / GP5 drive motor A)
#define XPI_DEFAULT_SCL 21
#endif
#ifndef XPI_PIN_SDA
#define XPI_PIN_SDA XPI_DEFAULT_SDA
#endif
#ifndef XPI_PIN_SCL
#define XPI_PIN_SCL XPI_DEFAULT_SCL
#endif
#ifndef XPI_I2C_HZ
#define XPI_I2C_HZ 400000               // the BNO055 wants 100000 (clock stretching)
#endif

// ----------------------------------------------------------------------------- IMU
// <node>/imu (sensor_msgs/Imu). MPU6050 (also MPU6500 / MPU9250 as 6-axis): orientation from
// a Madgwick filter on the board, roll / pitch held by gravity, yaw from the gyro only (drifts;
// large covariance). The robot must stand still for ~2 s after power-on (gyro bias).
// BNO055: the chip's own 9-axis fusion (absolute yaw from its magnetometer).
#define XPI_IMU_NONE 0
#define XPI_IMU_MPU6050 1
#define XPI_IMU_BNO055 2
#ifndef XPI_IMU
#define XPI_IMU XPI_IMU_NONE
#endif
#ifndef XPI_IMU_ADDR
#define XPI_IMU_ADDR (XPI_IMU == XPI_IMU_BNO055 ? 0x28 : 0x68)
#endif
#ifndef XPI_IMU_HZ
#define XPI_IMU_HZ 20                   // published; sampled at 100 Hz. Over serial at 115200 more
#endif                                  // does not fit: raise XPI_SERIAL_BAUD (and the agent's -b)
#ifndef XPI_IMU_FRAME
#define XPI_IMU_FRAME "imu_link"
#endif
#ifndef XPI_MADGWICK_BETA
#define XPI_MADGWICK_BETA 0.1f
#endif

// ----------------------------------------------------------------------------- range
// <node>/range (sensor_msgs/Range), median of 5. HC-SR04: XPI_PIN_TRIG / XPI_PIN_ECHO (the echo
// is 5 V: divider, or a 3.3 V part such as the HC-SR04P / RCWL-1601). VL53L0X: on the I2C bus.
#define XPI_RANGE_NONE 0
#define XPI_RANGE_HCSR04 1
#define XPI_RANGE_VL53L0X 2
#ifndef XPI_RANGE
#define XPI_RANGE XPI_RANGE_NONE
#endif
#ifndef XPI_PIN_TRIG
#define XPI_PIN_TRIG -1
#endif
#ifndef XPI_PIN_ECHO
#define XPI_PIN_ECHO -1
#endif
#ifndef XPI_RANGE_FRAME
#define XPI_RANGE_FRAME "range_front"
#endif
#ifndef XPI_AIR_TEMP_C
#define XPI_AIR_TEMP_C 20.0f            // speed of sound for the HC-SR04
#endif
// Obstacle gate (needs a range sensor looking forward): closer than STOP -> no forward motion,
// turning and reversing still work; between STOP and SLOW the forward speed is scaled down.
// A range reading older than 300 ms counts as an obstacle (a dead sensor stops the robot).
// Millimetres (integers, so the preprocessor can test them): -DXPI_OBSTACLE_STOP_MM=250
#ifndef XPI_OBSTACLE_STOP_MM
#define XPI_OBSTACLE_STOP_MM 0          // 0 = off
#endif
#ifndef XPI_OBSTACLE_SLOW_MM
#define XPI_OBSTACLE_SLOW_MM 0          // 0 = no slow zone
#endif

// ----------------------------------------------------------------------------- servos
// <node>/servos (std_msgs/Float32MultiArray, degrees; NaN or a shorter array leaves a servo as
// it is). No pulse until the first command: the servos do not jump at power-on. They hold
// their position when the agent is lost.
// DIRECT: XPI_SERVO_PINS="{a,b,...}", up to 4 (ESP32-C3: 2). PCA9685: XPI_SERVO_COUNT channels
// (0..15) on the I2C bus.
#define XPI_SERVO_NONE 0
#define XPI_SERVO_DIRECT 1
#define XPI_SERVO_PCA9685 2
#ifndef XPI_SERVO
#define XPI_SERVO XPI_SERVO_NONE
#endif
#ifndef XPI_SERVO_COUNT
#define XPI_SERVO_COUNT 16
#endif
#ifndef XPI_PCA9685_ADDR
#define XPI_PCA9685_ADDR 0x40
#endif
#ifndef XPI_SERVO_MIN_US
#define XPI_SERVO_MIN_US 500.0f         // pulse at 0 deg; many servos want 1000
#endif
#ifndef XPI_SERVO_MAX_US
#define XPI_SERVO_MAX_US 2500.0f        // pulse at 180 deg; many servos want 2000
#endif
#ifndef XPI_SERVO_SPEED_DPS
#define XPI_SERVO_SPEED_DPS 0.0f        // rate limit, deg/s; 0 = move at once
#endif

// ----------------------------------------------------------------------------- LED strip
// WS2812 / SK6812 ("NeoPixel") with effects on the board. <node>/leds (std_msgs/ColorRGBA, 0..1,
// a = brightness) sets the colour, <node>/leds_effect (std_msgs/String, "comet" or "comet 2")
// the effect and speed; the animation runs without the Pi. With XPI_LED_STATUS the first LED
// shows the board state instead: blue blinking = waiting for the agent, green = connected, red
// blinking = e-stop, orange = obstacle.
#ifndef XPI_PIN_LEDS
#define XPI_PIN_LEDS -1
#endif
#ifndef XPI_LED_COUNT
#define XPI_LED_COUNT 8
#endif
#ifndef XPI_LED_STATUS
#define XPI_LED_STATUS 1
#endif
#ifndef XPI_LED_MAX_BRIGHTNESS
#define XPI_LED_MAX_BRIGHTNESS 0.3f     // 60 mA per LED at full white: keep USB power alive
#endif
// Effect at power-on (it runs before / without the Pi): a name of xpi_led_fx.h, a colour
// 0xRRGGBB and a speed multiplier, e.g. -DXPI_LED_EFFECT=\"rainbow_cycle\" -DXPI_LED_RGB=0xFF6000
#ifndef XPI_LED_EFFECT
#define XPI_LED_EFFECT "solid"
#endif
#ifndef XPI_LED_RGB
#define XPI_LED_RGB 0x000000
#endif
#ifndef XPI_LED_SPEED
#define XPI_LED_SPEED 1.0f
#endif

// ----------------------------------------------------------------------------- GPIO / ADC
// <node>/gpio_out (std_msgs/UInt32 bitmask, bit i = XPI_GPIO_OUT_PINS[i]); outputs go low when
//   the agent is lost (relays, pumps): XPI_GPIO_OUT_HOLD=1 keeps them.
// <node>/gpio_in (std_msgs/UInt32, bit i = XPI_GPIO_IN_PINS[i], pull-up, debounced 20 ms; on
//   change and every second).
// <node>/adc (std_msgs/Float32MultiArray, volts at XPI_ADC_PINS[i], smoothed; XPI_ADC_HZ).
// #define XPI_GPIO_OUT_PINS {25, 26}
// #define XPI_GPIO_IN_PINS {4}
// #define XPI_ADC_PINS {35}
#ifndef XPI_GPIO_OUT_HOLD
#define XPI_GPIO_OUT_HOLD 0
#endif
#ifndef XPI_ADC_HZ
#define XPI_ADC_HZ 10
#endif

#if defined(XPI_GPIO_OUT_PINS) || defined(XPI_GPIO_IN_PINS) || defined(XPI_ADC_PINS)
#define XPI_HAS_GPIO_MODULE 1
#else
#define XPI_HAS_GPIO_MODULE 0
#endif
