# Communication: Raw LoRa (SX1276/SX1278)

This block provides low-level access to the SX1276/SX1278 LoRa transceivers via SPI. It is designed for point-to-point communication with minimum latency and maximum control over radio parameters.

## 📌 Features
*   **Long Range:** Up to several kilometers depending on terrain and antenna.
*   **Custom Protocols:** Send raw byte buffers or strings.
*   **Adjustable Parameters:** Frequency, Spreading Factor (SF), Bandwidth (BW), and Coding Rate (CR).
*   **Interface:** SPI.

## 🔌 Wiring Diagram

| SX127x Pin | Raspberry Pi Pin | Color (suggested) | Note |
| :--- | :--- | :--- | :--- |
| VCC | 3.3V (Pin 1) | Red | **Do NOT use 5V!** |
| GND | GND (Pin 9) | Black | |
| SCK | SCLK (GPIO 11 / Pin 23) | Yellow | |
| MOSI | MOSI (GPIO 10 / Pin 19) | Blue | |
| MISO | MISO (GPIO 9 / Pin 21) | Green | |
| NSS (CS) | CE1 (GPIO 7 / Pin 26) | White | Or CE0 |
| DIO0 | GPIO 25 (Pin 22) | Orange | Interrupt Pin |
| RESET | GPIO 17 (Pin 11) | Grey | |

> **⚠️ WARNING:** Always connect an antenna before powering the module, otherwise the transmitter may be damaged.

## 🚀 Quick Start

1.  **Enable SPI:** `sudo raspi-config` → Interface Options → SPI. In Docker pass
    `/dev/spidev0.1` (CE1) and `/dev/gpiochip0`/`/dev/gpiomem` for RESET and DIO0.
2.  **Run the Node:** no extra library is needed (the driver talks to the chip's registers
    through `spidev`; works on every Pi, the Pi 5 included).
    ```bash
    ros2 launch xpi_comms lora_raw.launch.py frequency:=433.0
    ```
3.  **Transmit Data:**
    ```bash
    ros2 topic pub --once /lora/lora_raw/tx std_msgs/msg/String "{data: 'Ping'}"
    ```
4.  **Without a module:** `mock_hardware:=true` echoes every sent packet back as a received one.

Both ends must use the same frequency, spreading factor, bandwidth, coding rate and sync word.
Without the radio (or with mock off and no SPI device) the node stops with an error instead of
pretending to work.

## 📊 Topics
*   `~/tx` (`std_msgs/String`): Text to send, UTF-8, at most 255 bytes.
*   `~/tx_bytes` (`std_msgs/UInt8MultiArray`): Binary payload to send.
*   `~/rx` (`std_msgs/String`): Received payload as text (invalid UTF-8 replaced by U+FFFD).
*   `~/rx_bytes` (`std_msgs/UInt8MultiArray`): Received payload, unchanged.
*   `~/rssi` (`std_msgs/Int32`): RSSI of the last packet, dBm.
*   `~/snr` (`std_msgs/Float32`): SNR of the last packet, dB.

Packets with a CRC error are dropped (counted in the log).

## ⚙️ Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `frequency` | `433.0` | MHz. SX1278/Ra-02: 410-525; SX1276/RFM95: 868 or 915 (follow your region's rules). |
| `spreading_factor` | `7` | 7..12: higher = longer range, slower. |
| `bandwidth` | `125000` | Hz: 7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000. |
| `coding_rate` | `5` | 5..8 = 4/5..4/8. |
| `tx_power` | `17` | dBm, 2..20 on PA_BOOST (above 17 the +20 dBm mode is used). |
| `sync_word` | `0x12` | `0x12` private networks, `0x34` LoRaWAN. |
| `preamble_length` | `8` | Symbols. |
| `crc` | `true` | Payload CRC. |
| `spi_bus` / `spi_cs` | `0` / `1` | `/dev/spidev0.1` (CE1). |
| `spi_speed_hz` | `1000000` | |
| `dio0_pin` | `25` | Interrupt pin (wakes the radio thread); `-1` = not wired, poll every `poll_interval`. |
| `reset_pin` | `17` | `-1` = not wired. |
| `poll_interval` | `0.01` | s. |
| `mock_hardware` | `false` | Loopback simulation. |

Air time grows quickly with the spreading factor: 10 bytes take 41 ms at SF7/125 kHz and about
1 s at SF12. Respect the duty cycle limits of your band.
