#!/usr/bin/env bash
set -e

# Ensure ROS_DISTRO is set (or pass it via --env / Docker ARG->ENV)
: "${ROS_DISTRO:?ROS_DISTRO must be set}"

cd /workspace/ros2_ws/ros2_astra_camera/astra_camera/scripts
bash install.sh
udevadm control --reload-rules && udevadm trigger

source "/opt/ros/$ROS_DISTRO/setup.bash" --
exec "$@"