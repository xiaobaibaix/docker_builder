#!/usr/bin/env bash
set -e

# Ensure ROS_DISTRO is set (or pass it via --env / Docker ARG->ENV)
: "${ROS_DISTRO:?ROS_DISTRO must be set}"

for device in /dev/i2c-* /dev/dri/renderD128 /dev/ttyUSB0 /dev/ttyACM0; do
    if [ -e "$device" ]; then
        chmod 666 "$device" 2>/dev/null || sudo chmod 666 "$device" 2>/dev/null
        echo "set success: $device"
    fi
done

source "/opt/ros/$ROS_DISTRO/setup.bash" --
exec "$@"