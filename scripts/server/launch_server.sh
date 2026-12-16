#!/bin/bash
source ~/anaconda3/etc/profile.d/conda.sh
conda activate polymetis-local
exec python "$(dirname "$0")/run_server.py" "$@"
