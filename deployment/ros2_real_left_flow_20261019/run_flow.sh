#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/env.sh"
exec flock -n "$task_dir/../left_arm_commissioning/can1-control.lock" \
    /usr/bin/python3 "$task_dir/run_flow.py" "$@"
