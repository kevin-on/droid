#!/usr/bin/env bash
set -e
python="${DROID_PYTHON:-python}"
CONDA_PREFIX=$("$python" -c 'import sys; print(sys.prefix)')
export CONDA_PREFIX
exec "$python" "$(dirname "$0")/run_server.py" "$@"
