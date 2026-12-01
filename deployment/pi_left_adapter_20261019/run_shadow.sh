#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
printf 'READ-ONLY SHADOW: provisional frames; uncalibrated fingers held at diagnostic zero; actions saved only.\n' >&2
exec /usr/bin/python3 "$task_dir/run_shadow.py" --diagnostic-frame-and-gripper "$@"
