# GPS/GNSS: NMEA Serial Driver

This block enables GPS/GLONASS/Galileo tracking using any **NMEA-compatible** serial module (e.g., u-blox NEO-M8N, Beitian BN-220).

## ⚙️ System Setup (Mandatory)

By default, Raspberry Pi uses the primary UART for the serial console. You must disable it:

1.  Run `sudo raspi-config`.
2.  Go to **Interface Options** -> **Serial Port**.
3.  **Would you like a login shell to be accessible over serial?** -> **No**.
4.  **Would you like the serial port hardware to be enabled?** -> **Yes**.
5.  Reboot the Pi.

The GPS will usually be available at `/dev/ttyS0` (Pi 3/4/Zero W) or `/dev/ttyAMA0`.

## ⚡ Wiring (UART)

| GPS Module Pin | Raspberry Pi Pin | Description |
| :---           | :---             | :---                 |
| **VCC**        | 3.3V or 5V       | Check your module!   |
| **GND**        | GND (Pin 6)      | Ground               |
| **TX**         | GPIO 15 (Pin 10) | UART RX (RPi RX)     |
| **RX**         | GPIO 14 (Pin 8)  | UART TX (Optional)   |

## 🚀 Usage

### 1. Launch the Node
```bash
ros2 launch xpi_sensors gps.launch.py
```

### 2. Verify Data
```bash
ros2 topic echo /gps/fix
```
Without a receiver: `mock_hardware:=true` (a receiver driving a 20 m circle at 1.5 m/s).

### 3. Fix quality
```bash
ros2 topic echo /diagnostics --field status   # or rqt_robot_monitor
```
shows e.g. `GPS fix, 3D fix, 9 satellites, HDOP 0.9` with satellites in view, constellations,
HDOP/VDOP/PDOP and the error estimate; WARN while there is no fix, on dead reckoning or when
HDOP is above `max_hdop`.

## ⚙️ ROS2 Parameters

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `port` | string | `/dev/ttyS0` | Serial port path. |
| `baudrate` | int | `9600` | Communication speed (default for most GPS). |
| `frame_id` | string | `gps_link` | TF frame for the sensor. |
| `uere` | float | `4.0` | m of position error per unit of DOP, for the covariance when the receiver sends no GST. |
| `max_hdop` | float | `5.0` | Above this the fix is reported as poor (WARN) in `/diagnostics`. |
| `min_course_speed` | float | `0.3` | m/s; slower than this the course is published as NaN (it is noise when standing still). |
| `mock_hardware` | bool | `false` | Simulated NMEA receiver. |

## 🧩 Topics Interface

### Publishers
*   `~/fix` (`sensor_msgs/msg/NavSatFix`) — position; NaN with `STATUS_NO_FIX` while there is no fix.
    Status: `FIX`, `SBAS_FIX` (DGPS/SBAS), `GBAS_FIX` (RTK fixed or float); `service` from the
    constellations in view. Covariance: from the receiver's GST sentence when it sends one
    (`DIAGONAL_KNOWN`, east/north/up), else HDOP/VDOP × `uere` (`APPROXIMATED`).
*   `~/time_reference` (`sensor_msgs/msg/TimeReference`) — UTC from RMC in `time_ref`, source `gps`.
*   `~/vel` (`geometry_msgs/msg/TwistStamped`) — velocity over ground, `linear.x` east and
    `linear.y` north (m/s), as nmea_navsat_driver and robot_localization expect.
*   `~/speed` (`std_msgs/msg/Float32`) — m/s.
*   `~/course` (`std_msgs/msg/Float32`) — degrees clockwise from true north; NaN below `min_course_speed`.

Speed and course come from RMC (with its validity flag), or VTG on receivers that send no RMC.
For a precise error estimate enable GST on the receiver (u-blox: `CFG-MSG` / u-center, Quectel:
`$PAIR`/`$PQTM` commands).
