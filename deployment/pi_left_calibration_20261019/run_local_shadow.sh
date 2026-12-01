#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
printf 'READ-ONLY: real local aperture proxy, provisional zero and frames, no policy actions executed.\n' >&2
exec /usr/bin/python3 "$task_dir/shadow_local.py" --diagnostic-unverified-frames "$@"
