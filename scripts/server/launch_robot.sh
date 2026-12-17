#!/usr/bin/env bash
set -e
# Python interpreter, Franka IP, Polymetis port, robot type.
case "$4" in
    panda|fr3) config_dir=$(cd "$(dirname "$0")/../../config/$4" && pwd) ;;
    *) echo "Unsupported robot type: $4" >&2; exit 2 ;;
esac
CONDA_PREFIX=$("$1" -c 'import sys; print(sys.prefix)')
export CONDA_PREFIX
export PATH="$(dirname "$1"):$PATH"
exec "$1" "$(dirname "$1")/launch_robot.py" --config-path="$config_dir" --config-name=launch_robot \
    "robot_client.executable_cfg.robot_ip=$2" "port=$3" "${@:5}"
