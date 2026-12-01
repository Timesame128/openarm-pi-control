#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname -- "$task_dir")"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
measurements=(
 "$root/pi_left_calibration_20261019/sessions/20261019T130733Z_fd49dab5/measurement.json"
 "$root/pi_left_calibration_20261019/sessions/20261019T143534Z_b49c1fb6/measurement.json"
 "$root/pi_left_calibration_20261019/sessions/20261019T131233Z_a57e02c2/measurement.json"
)
printf 'READ-ONLY: inherited official left-arm joint calibration; task/tool frames and gripper execution still pending.\n' >&2
exec /usr/bin/python3 "$task_dir/shadow_official.py" --diagnostic-unverified-frames --measurements "${measurements[@]}" "$@"
