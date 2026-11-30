#!/bin/bash
# Container entrypoint: source ROS, then run the command as the unprivileged user "xpi".
#
# The container starts as root only to give "xpi" the groups of the devices passed in with
# `devices:` / `--device` (their group IDs come from the host and differ between systems),
# then drops to "xpi" with setpriv. The nodes do not need root: GPIO, I2C, SPI, UART, audio and
# video only need the device's group, and real-time priority comes from `ulimits: rtprio`.
#
# XPI_RUN_AS_ROOT=1 keeps root, e.g. for the WS2812 block (rpi_ws281x writes /dev/mem; /dev/mem
# is never given to "xpi", since its group would let it read the host's memory).
set -e
source /opt/ros/humble/setup.bash
source /xpi_ws/install/setup.bash

if [ "$(id -u)" = 0 ] && [ "${XPI_RUN_AS_ROOT:-0}" != 1 ]; then
    shopt -s nullglob
    for dev in /dev/i2c-* /dev/gpiochip* /dev/spidev* /dev/ttyAMA* /dev/ttyS* /dev/ttyUSB* \
               /dev/ttyACM* /dev/serial[0-9]* /dev/snd/* /dev/video* /dev/media* /dev/hidraw* \
               /dev/input/* /dev/bus/usb/*/*; do
        [ -c "$dev" ] || continue
        gid=$(stat -c %g "$dev")
        if [ "$gid" = 0 ]; then
            [ "$(stat -c %A "$dev" | cut -c8-9)" = "rw" ] || \
                echo "xpi-blocks: $dev belongs to root only; the nodes run as 'xpi' and cannot use it" \
                     "(give it a group on the host, or run with XPI_RUN_AS_ROOT=1)" >&2
            continue
        fi
        group=$(getent group "$gid" | cut -d: -f1)
        if [ -z "$group" ]; then
            group="dev$gid"
            groupadd -g "$gid" "$group"
        fi
        id -nG xpi | tr ' ' '\n' | grep -qx "$group" || usermod -aG "$group" xpi
    done
    export HOME=/home/xpi USER=xpi LOGNAME=xpi
    exec setpriv --reuid=xpi --regid=xpi --init-groups -- "$@"
fi
exec "$@"
