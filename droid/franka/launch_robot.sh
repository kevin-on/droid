#!/usr/bin/env bash
set -e
# Python interpreter, Franka IP, and this arm's Polymetis port.
export PATH="$(dirname "$1"):$PATH"
exec "$1" "$(dirname "$1")/launch_robot.py" robot_client=franka_hardware \
    "robot_client.executable_cfg.robot_ip=$2" "port=$3"
