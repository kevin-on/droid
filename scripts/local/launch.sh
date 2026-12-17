#!/bin/bash
# One foreground systemd session owns all selected arms, including grandchildren.
set -eo pipefail
unit=droid-nuc
state=/run/$unit
name=${0##*/}

# Only the two native executables per arm run on dedicated CPUs.
if [[ $name =~ ^r[0-9]+-(run_server|franka_panda_client)$ ]]; then
    echo "$$" > "/sys/fs/cgroup/cpuset/$unit-${name%%-*}/cgroup.procs"
    exec "$state/native/${name#*-}" "$@"
fi

self=$(readlink -f "$0")
local_dir=$(dirname "$self")
if [[ ${1:-} != supervise ]]; then
    python=$(command -v "${DROID_PYTHON:-python}")
    if [[ ${1:-} == --help || ${1:-} == -h ]]; then
        exec "$python" "$local_dir/launcher.py" run --help
    fi
    repo=$(cd "${DROID_ROOT:-$local_dir/../..}" && pwd)
    prefix=$("$python" -c 'import sys; print(sys.prefix)')
    if (( EUID != 0 )); then
        if [[ -n ${DROID_SUDO_PASSWORD:-} ]]; then
            printf '%s\n' "$DROID_SUDO_PASSWORD" | sudo -S -p '' -v
        else
            sudo -v
        fi
    fi
    unset DROID_SUDO_PASSWORD
    exec sudo -n "$self" supervise "$python" "$prefix" "$(id -u)" "$repo" "$@"
fi

[[ $EUID == 0 ]] || exit 1
python=$2
prefix=$3
uid=$4
repo=$5
shift 5
exec 9<"$self"
flock -n 9 || { echo "Launcher already running."; exit 1; }
if systemctl is-active --quiet "$unit"; then
    echo "Session already running."
    exit 1
fi

stop_session() {
    trap '' INT HUP TERM
    systemctl stop "$unit" || true
    wait "$runner" || true
    exit
}
trap stop_session INT HUP TERM
setsid systemd-run --unit="$unit" --wait --pipe --collect \
    --setenv=DROID_UID="$uid" --setenv=DROID_SUPERVISOR="$$" \
    --setenv=CONDA_PREFIX="$prefix" --setenv=PYTHONPATH="$repo" --setenv=DROID_ROOT="$repo" \
    --setenv=PATH="$(dirname "$python"):$PATH" \
    -p WorkingDirectory="$PWD" -p RuntimeDirectory="$unit" \
    -p KillMode=control-group -p TimeoutStopSec=15s \
    -p "ExecStopPost=\"$python\" \"$local_dir/launcher.py\" cleanup" \
    "$python" -u "$local_dir/launcher.py" run "$@" </dev/null 9>&- &
runner=$!
wait "$runner"
