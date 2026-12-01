#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=78
export ROS_LOCALHOST_ONLY=1
exec 9>"$task_dir/../left_arm_commissioning/can1-control.lock"
flock -n 9 || { echo 'Another left-arm control process holds the CAN lock.' >&2; exit 1; }
ip link show can1 | head -n 1 | grep -q '<[^>]*UP' || { echo 'can1 is DOWN; configure it first.' >&2; exit 1; }
cleanup() {
    kill "$feedback_pid" 2>/dev/null || true
    wait "$feedback_pid" 2>/dev/null || true
}
/usr/bin/python3 "$task_dir/feedback_bridge.py" &
feedback_pid=$!
trap cleanup EXIT
trap 'exit 130' INT TERM
timeout --signal=INT --kill-after=5s 75s /usr/bin/python3 "$task_dir/record_observations.py" "$@"
