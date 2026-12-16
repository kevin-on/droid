#!/bin/bash
set -e
if [[ -z ${DROID_PYTHON:-} && -f ~/anaconda3/etc/profile.d/conda.sh ]]; then
    source ~/anaconda3/etc/profile.d/conda.sh
    conda activate polymetis-local
fi
python=${DROID_PYTHON:-python}
CONDA_PREFIX=$("$python" -c 'import sys; print(sys.prefix)')
export CONDA_PREFIX
exec "$python" "$(dirname "$0")/run_server.py" "$@"
