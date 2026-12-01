#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$task_dir")"
run="$task_dir/runs/$(date -u +%Y%m%dT%H%M%SZ)_$(cat /proc/sys/kernel/random/uuid | cut -c1-8)"
mkdir -p "$run/source"
trap 'printf "\nRUN_DIR=%s\n" "$run"' EXIT
cp "$task_dir"/*.py "$task_dir"/*.sh "$run/source/"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 "$root/pi_left_offline_adapter_20261021_v2/export_geometry.py" --root "$root" --output "$run/geometry" > "$run/geometry_export.log" 2>&1
printf '%s\n' "$run/geometry" > "$task_dir/active_geometry_path.txt"
/usr/bin/python3 "$task_dir/export_assembly.py" --output "$run/assembly" > "$run/assembly_export.log" 2>&1
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
flock -n "$root/left_arm_commissioning/can1-control.lock" "$root/.venv/bin/python" "$root/read_feedback.py" --interface can1 --count 3 > "$run/left_snapshot.jsonl"
"$root/.venv/bin/python" -u "$task_dir/prepare_pose.py" --root "$root" --run "$run" > "$run/pose_console.log" 2>&1
cat "$run/pose_summary.json"
