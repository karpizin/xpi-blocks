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
// Off by default (as estop_gpio of cmd_vel_mux_node). Suggested pins: ESP32 21, ESP32-S3 21,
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
