#!/usr/bin/env bash
if [[ -n "${VIRTUAL_ENV:-}" ]]; then
  echo "Please use a fresh terminal outside the Dora virtual environment." >&2
  return 1 2>/dev/null || exit 1
fi
source /opt/ros/humble/setup.bash || return 1
source /home/timesame/ros2_ws/install/setup.bash || return 1
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
