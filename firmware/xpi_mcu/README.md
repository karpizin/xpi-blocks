# xpi_mcu firmware

micro-ROS firmware that turns an ESP32 (also S3, C3) or a Raspberry Pi Pico into an xpi block: two DC motors
with optional encoder speed control, a stop button and a battery monitor. Wiring, topics,
safety and tuning: [blocks/mcu/xpi_mcu](../../blocks/mcu/xpi_mcu/README.md).

```bash
pio run -e esp32_serial -t upload    # ESP32 DevKit, USB serial
pio run -e esp32_wifi -t upload      # ESP32, Wi-Fi (XPI_WIFI_SSID / XPI_WIFI_PASS / XPI_AGENT_IP from the shell)
pio run -e esp32s3_serial -t upload  # ESP32-S3 ("UART" port); esp32s3_usb / esp32s3_wifi
pio run -e esp32c3_serial -t upload  # ESP32-C3 DevKitM-1; esp32c3_usb (SuperMini) / esp32c3_wifi
pio run -e pico_serial -t upload     # Raspberry Pi Pico
pio run -e pico2_serial -t upload    # Raspberry Pi Pico 2
pio test -e native                   # tests of lib/xpi_core on the PC
```

| Path | Content |
|---|---|
| `include/config.h` | Pins, motor driver, speed loop, timeouts; each value can be overridden with `-D`. |
| `src/main.cpp` | Hardware, micro-ROS entities, reconnection, control loop. |
| `lib/xpi_core/xpi_core.h` | Board-independent logic: quadrature, speed estimate, PID, watchdog, agent link. |
| `xpi.meta`, `xpi_pico.meta` | micro-ROS memory limits (publishers, subscriptions). |

Pinned versions: the micro-ROS library commit, `espressif32@6.12.0` (its build script does not
run on the 7.x platforms) and the RP2040 platform commit, all in `platformio.ini`.
