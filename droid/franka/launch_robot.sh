#!/usr/bin/env bash
set -e
# Args: Franka IP, Polymetis arm port, Python from the server environment.
python="${3:-${DROID_PYTHON:-$(command -v python)}}"
CONDA_PREFIX=$("$python" -c 'import sys; print(sys.prefix)')
export CONDA_PREFIX
exec "$python" "$(dirname "$python")/launch_robot.py" --config-path="$(cd "$(dirname "$0")/../../config/panda" && pwd)" \
    --config-name=launch_robot \
    "robot_client.executable_cfg.robot_ip=${1:-172.16.0.2}" "port=${2:-50051}"
