#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=78
export ROS_LOCALHOST_ONLY=1
exec flock -n "$task_dir/../left_arm_commissioning/can1-control.lock" \
    /usr/bin/python3 "$task_dir/verify_real_readonly.py" --with-cameras "$@"
