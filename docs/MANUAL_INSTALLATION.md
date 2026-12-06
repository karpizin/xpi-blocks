# XPI-Blocks: Manual Installation Guide

Run XPI-Blocks directly on the host, without Docker. This needs **Ubuntu 22.04 (64-bit)**, the
platform of ROS 2 Humble.

| Board | Ubuntu 22.04 + this guide | Raspberry Pi OS + [Docker](DEPLOYMENT_DOCKER.md) |
| :--- | :--- | :--- |
| Raspberry Pi 4, 400, Zero 2W | ✅ | ✅ |
| Raspberry Pi 5 | ❌ Ubuntu 22.04 does not support the Pi 5 | ✅ the way to go |
| PC (amd64), for development | ✅ | ✅ |

On Raspberry Pi OS, ROS 2 Humble has no packages: use the Docker image there.

## 📋 Prerequisites
1.  Ubuntu 22.04 LTS (64-bit; Ubuntu Server is enough).
2.  ROS 2 Humble (`ros-humble-ros-base`) installed as in the
    [ROS 2 documentation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html),
    plus `python3-colcon-common-extensions` and `python3-rosdep`.
3.  I2C and SPI enabled if your blocks use them: in `/boot/firmware/config.txt`,
    `dtparam=i2c_arm=on` and `dtparam=spi=on`, then reboot.

## 🚀 Installation Steps

1.  **Clone the repository:**
    ```bash
    git clone https://github.com/karpizin/xpi-blocks.git
    cd xpi-blocks
    ```
2.  **Install system dependencies:**
    ```bash
    sudo apt-get update
    sudo apt-get install -y python3-pip libgpiod2 libgpiod-dev portaudio19-dev libusb-1.0-0
    ```
    Python packages, pinned per architecture (gpiozero 2.x included: Ubuntu's
    `python3-gpiozero` 1.6 does not support the Raspberry Pi 5). `setuptools` must stay below 80
    for colcon; the lock already pins it:
    ```bash
    pip3 install -r requirements-$(dpkg --print-architecture).lock
    ```
3.  **Give your user the device groups** (`/dev/gpiochip0`, I2C, SPI, serial ports), then log
    out and in again:
    ```bash
    sudo groupadd -f gpio; sudo groupadd -f i2c; sudo groupadd -f spi
    sudo usermod -aG gpio,i2c,spi,dialout,audio,video $USER
    ```
    On Ubuntu, `/dev/gpiochip0` may belong to root only; a udev rule gives it the group:
    ```bash
    echo 'SUBSYSTEM=="gpio", GROUP="gpio", MODE="0660"' | sudo tee /etc/udev/rules.d/60-gpio.rules
    sudo udevadm control --reload && sudo udevadm trigger
    ```
4.  **Install ROS 2 dependencies:**
    ```bash
    sudo rosdep init 2>/dev/null; rosdep update
    rosdep install --from-paths src --ignore-src -r -y
    ```
5.  **Build the workspace:**
    ```bash
    colcon build --symlink-install
    ```
6.  **Source the workspace** (add it to `~/.bashrc` to keep it):
    ```bash
    . install/setup.bash
    ```
7.  **Check the wiring:** `ros2 run xpi_tools xpi_doctor` checks I2C, SPI, GPIO and the serial
    ports and names the block for each device it finds.

## ⏱ Real-time C++ nodes
The `xpi_realtime` nodes (encoders, steppers, HX711, sonar) ask for real-time priority. Without
it they warn and run on the normal scheduler, with more timing jitter. To allow it for your user:
```bash
echo "$USER - rtprio 99" | sudo tee /etc/security/limits.d/90-xpi-rtprio.conf
```
Log out and in again for it to take effect.

## ✅ Next
Start a block, e.g. `ros2 launch xpi_sensors bme280.launch.py`; every launch file restarts its
node if it exits (`respawn:=false` turns that off). Without the hardware a node stops with an
error; `mock_hardware:=true` runs it on simulated data.
