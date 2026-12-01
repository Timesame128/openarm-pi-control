#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/env.sh"
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"
exec /usr/bin/python3 "$task_dir/../ros2_multicam_20261019/preview_live.py" \
    --source ros --namespace /openarm_left_real "$@"
