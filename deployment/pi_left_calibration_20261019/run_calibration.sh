#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
exec /usr/bin/python3 "$task_dir/calibration.py" "$@"
