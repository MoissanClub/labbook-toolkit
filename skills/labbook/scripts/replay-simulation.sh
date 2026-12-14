#!/usr/bin/env bash
set -euo pipefail
dir=$(dirname "$(readlink -f "$0")")
env_dir=${G1_REPLAY_ENV:-"$HOME/miniforge3/envs/lerobot-dev"}
if [[ -n "${G1_REPLAY_PYTHON:-}" ]]; then
    py="$G1_REPLAY_PYTHON"
elif [[ -x "$env_dir/bin/python" ]]; then
    py="$env_dir/bin/python"
    export LD_LIBRARY_PATH="$env_dir/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
else
    py=python3
fi
export PYTHONDONTWRITEBYTECODE=1
exec "$py" "$dir/g1_trace_replay.py" simulation "$@"
