#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
source "$task_dir/install/setup.bash"
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
exec flock -n "$task_dir/../left_arm_commissioning/can1-control.lock" /usr/bin/python3 "$task_dir/endpoint.py" "$@"
