#!/usr/bin/env bash
set -e
# Args: stable gripper serial path, Polymetis gripper port, server Python.
device="${1:-/dev/ttyUSB0}"
python="${3:-${DROID_PYTHON:-$(command -v python)}}"
CONDA_PREFIX=$("$python" -c 'import sys; print(sys.prefix)')
export CONDA_PREFIX
chmod a+rw "$device"
exec "$python" "$(dirname "$python")/launch_gripper.py" \
    gripper=robotiq_2f "gripper.comport=$device" "port=${2:-50052}"
