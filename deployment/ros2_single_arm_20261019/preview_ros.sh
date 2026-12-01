#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$task_dir/../ros2_multicam_20261019/preview_live.sh" --source ros --namespace /openarm_left_mock "$@"
