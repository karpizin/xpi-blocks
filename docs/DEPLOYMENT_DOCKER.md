# XPI-Blocks: Deployment Guide (Docker)

This is the **recommended** way to run XPI-Blocks on your Raspberry Pi. Using Docker ensures all dependencies are correctly installed and provides a consistent environment.

## 🛠 Prerequisites

1.  **Raspberry Pi** with Raspberry Pi OS (64-bit) or Ubuntu 22.04. On a **Raspberry Pi 5** this
    is the way to run XPI-Blocks: Raspberry Pi OS on the host, Ubuntu 22.04 and ROS 2 Humble in
    the image.
2.  **Docker installed:**
    ```bash
    curl -sSL https://get.docker.com | sh
    sudo usermod -aG docker $USER
    # Logout and login again for changes to take effect
    ```

---

## 🚀 Running with Docker Compose (Easiest)

1.  **Download the `docker-compose.yml` file:**
    ```bash
    wget https://raw.githubusercontent.com/karpizin/xpi-blocks/main/docker-compose.yml
    ```
2.  **Start the container:**
    ```bash
    docker compose up -d
    ```
3.  **Enter the container** as the user the nodes run as:
    ```bash
    docker exec -it -u xpi xpi-blocks-container bash
    ```
    *Inside the container, ROS2 and the workspace are already sourced!* Without `-u xpi`,
    `docker exec` gives a root shell (for administration, e.g. `apt install`).

---

## 📦 Pulling Directly from GHCR

You can pull the pre-built and pre-compiled image directly. Use a released version
(`0.6.0`, or `0.6` for the latest 0.6.x); `latest` follows `main` and changes without notice:
```bash
docker pull ghcr.io/karpizin/xpi-blocks:0.6.0
```
Releases are listed on the [releases page](https://github.com/karpizin/xpi-blocks/releases);
each `vX.Y.Z` tag publishes the image as `X.Y.Z` and `X.Y`.

### Run a specific launch file without entering the shell:
```bash
docker run -it --network host --device /dev/i2c-1 --device /dev/gpiochip0 \
    ghcr.io/karpizin/xpi-blocks:0.6.0 ros2 launch xpi_sensors bme280.launch.py
```

---

## 🛠 Local Build

If you made local changes and want to build your own image:
```bash
docker build -t xpi-blocks-local .
```

---

## 🔧 Hardware Access Notes

The container gets **only the devices it needs** (`devices:` in `docker-compose.yml`, `--device`
with `docker run`), not `--privileged` and the whole `/dev`: a privileged container is root on the
host, and the robot's control nodes listen on the network. Uncomment the devices your blocks use:

| Device | Used by |
|---|---|
| `/dev/i2c-1` | I2C sensors (BME280, MPU6050, AHT20, ...), PCA9685, SSD1306, I2C mux |
| `/dev/gpiochip0` (Pi 5 on kernels before 6.6.45: also `/dev/gpiochip4`) | All GPIO, on every Pi including the Pi 5: gpiozero (lgpio pin factory) for motor drivers, relays, buttons, PIR and sonar; RPi.GPIO (rpi-lgpio); Adafruit Blinka pins (gpiod); `xpi_realtime` (libgpiod). `/dev/gpiomem` is no longer used |
| `cap_add: [SYS_NICE]` + `ulimits: rtprio: 99` | real-time priority for the encoder and step threads of `xpi_realtime`; without it they run with more timing jitter |
| `/dev/spidev0.0` | SPI: MAX7219 LED matrix, PMW3901, W25Qxx, LoRa |
| `/dev/ttyAMA0`, `/dev/ttyUSB0`, `/dev/ttyACM0` | UART: SBUS/CRSF, TF LiDARs, PMS5003, HC-12, Meshtastic, GPS |
| `/dev/snd` | audio blocks |
| `/dev/video0` | cameras |
| `/dev/mem` + `cap_add: [SYS_RAWIO]` + `XPI_RUN_AS_ROOT=1` | WS2812 (rpi_ws281x); gives full access to host memory and runs the nodes as root, enable only if needed |

Docker refuses to start the container if a listed device does not exist on the host: enable the
interface (`sudo raspi-config` → Interface Options) or comment the line out. The PPM receiver talks
to the `pigpiod` daemon on the host over the network and needs no device.

`--network host` lets the nodes talk to other ROS 2 processes on the Pi.

## 👤 The nodes do not run as root
The container starts as root only for a moment: the entrypoint gives the user **`xpi`**
(UID 1000) the groups of the devices you passed in (`i2c`, `gpio`, `spi`, `dialout`, `audio`,
`video`; their numbers come from the host), then runs the command as `xpi`. A bug or an exploit
in a node then has the rights of a device group, not root's.

*   On Raspberry Pi OS the devices have these groups already. If a device belongs to root only
    (e.g. `/dev/gpiochip0` on some Ubuntu images), the entrypoint says so at start; give it a group
    with a udev rule on the host (`SUBSYSTEM=="gpio", GROUP="gpio", MODE="0660"`).
*   Real-time priority for `xpi_realtime` works without root: it comes from `ulimits: rtprio: 99`.
*   **WS2812 (rpi_ws281x) needs root** (`/dev/mem`): set `XPI_RUN_AS_ROOT=1` in `environment:`
    together with the `/dev/mem` device. Do it only if you use that block.
*   `docker exec` does not go through the entrypoint and is root by default: use `-u xpi`.
*   Files the nodes write in a mounted folder belong to UID 1000. Build with
    `--build-arg XPI_UID=$(id -u)` if your user on the host has another UID.

## 🔒 ROS 2 on the network
The image sets **`ROS_LOCALHOST_ONLY=1`**: topics are visible only on the robot itself. ROS 2
(DDS) has no authentication, so with the default off any device on the same network could
publish to the motor, relay and LLM-agent topics (`ros2 topic pub` is enough), bypassing the
web joystick's token and the BLE pairing.

To use `rviz`/`rqt` from a laptop, open it explicitly and only on a trusted network:
```bash
docker run ... -e ROS_LOCALHOST_ONLY=0 -e ROS_DOMAIN_ID=42 ...   # or in docker-compose.yml
```
A non-default `ROS_DOMAIN_ID` keeps other ROS 2 systems apart, but it is not security. For a
robot on a shared network, use SROS2 (encrypted, with per-topic permissions).

## ⚠️ Missing hardware
A hardware node started without its device **stops with an error** (for example
`Cannot open /dev/i2c-1: ... or start the node with mock_hardware:=true`). It does not switch to
simulated data on its own. Started from a launch file, it is started again every 3 seconds and
logs the same error each time, so a device plugged in later is picked up; `respawn:=false` keeps
it stopped. If you see this inside the container, the device is probably missing from
`devices:`. For a test run without hardware, pass `mock_hardware:=true` explicitly.

## ✅ Verification
Inside the container, check what the nodes can see:
```bash
# Interfaces, permissions and devices on I2C, serial ports and 1-Wire, with the block to start
ros2 run xpi_tools xpi_doctor

# List ROS2 topics
ros2 topic list
```
