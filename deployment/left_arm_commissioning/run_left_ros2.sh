#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
source "$task_dir/install/setup.bash"
exec flock -n "$task_dir/can1-control.lock" ros2 launch openarm_left_commission left_arm.launch.py "$@"
