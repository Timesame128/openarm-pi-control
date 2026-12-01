#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/env_ros2.sh"
exec /usr/bin/python3 "$task_dir/run_validation.py"
