#!/usr/bin/env bash
set -e
# Python interpreter, stable gripper device path, and its Polymetis port.
CONDA_PREFIX=$("$1" -c 'import sys; print(sys.prefix)')
export CONDA_PREFIX
export PATH="$(dirname "$1"):$PATH"
exec "$1" "$(dirname "$1")/launch_gripper.py" gripper=robotiq_2f \
    "gripper.comport=$2" "port=$3" "${@:4}"
