#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/../ros2_offline_20261019/env_ros2.sh"
exec /usr/bin/python3 "$task_dir/run_dual_flow.py" "$@"
