#!/usr/bin/env bash
set -e
exec "${DROID_PYTHON:-python}" "$(dirname "$0")/run_server.py" "$@"
