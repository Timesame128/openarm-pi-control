#!/usr/bin/env bash
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
source "$task_dir/install/setup.bash"
export ROS_DOMAIN_ID=89
export ROS_LOCALHOST_ONLY=1
