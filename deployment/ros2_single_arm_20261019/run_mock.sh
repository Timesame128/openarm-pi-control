#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/env.sh"
exec ros2 launch "$task_dir/single_mock.launch.py"
