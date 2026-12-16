#!/bin/bash
# One foreground systemd session owns all selected arms, including grandchildren.
set -eo pipefail
unit=droid-nuc
state=/run/$unit
name=${0##*/}

# Only the two native executables per arm run on dedicated CPUs.
case "$name" in
    r[01]-run_server|r[01]-franka_panda_client)
        echo "$$" > "/sys/fs/cgroup/cpuset/$unit-${name%%-*}/cgroup.procs"
        exec "$state/native/${name#*-}" "$@"
        ;;
esac

self=$(readlink -f "$0")
repo=$(dirname "$self")/../..
if [[ ${1:-} != supervise ]]; then
    python=$(command -v "${DROID_PYTHON:-python}")
    if [[ ${1:-} == --help || ${1:-} == -h ]]; then
        PYTHONPATH="$repo" exec "$python" -m scripts.server.isolated run --help
    fi
    prefix=$("$python" -c 'import sys; print(sys.prefix)')
    if (( EUID != 0 )); then
        if [[ -n ${DROID_SUDO_PASSWORD:-} ]]; then
            printf '%s\n' "$DROID_SUDO_PASSWORD" | sudo -S -p '' -v
        else
            sudo -v
        fi
    fi
    unset DROID_SUDO_PASSWORD
    exec sudo -n "$self" supervise "$python" "$prefix" "$(id -u)" "$@"
fi

[[ $EUID == 0 ]] || exit 1
python=$2
prefix=$3
uid=$4
shift 4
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
    --setenv=CONDA_PREFIX="$prefix" --setenv=PYTHONPATH="$repo" \
    --setenv=PATH="$(dirname "$python"):$PATH" \
    -p WorkingDirectory="$PWD" -p RuntimeDirectory="$unit" \
    -p KillMode=control-group -p TimeoutStopSec=15s \
    -p "ExecStopPost=$python -m scripts.server.isolated cleanup" \
    "$python" -u -m scripts.server.isolated run "$@" </dev/null 9>&- &
runner=$!
wait "$runner"
