#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$task_dir")"
source_run="${1:-$root/pi_left_libero_contract_20261020/registered_shadow_runs/20261021T022702Z_45c2fd66}"
run="$task_dir/runs/$(date -u +%Y%m%dT%H%M%SZ)_$(cat /proc/sys/kernel/random/uuid | cut -c1-8)"
mkdir -p "$run"
trap 'printf "\nRUN_DIR=%s\n" "$run"' EXIT
mkdir "$run/source"
cp "$task_dir"/*.py "$task_dir"/*.sh "$run/source/"
sha256sum "$run/source/"* > "$run/source-sha256.txt"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 "$task_dir/export_geometry.py" --root "$root" --output "$run/geometry" > "$run/geometry_export.log" 2>&1
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
export OPENARM_OFFLINE_ROOT="$root"
export OPENARM_OFFLINE_GEOMETRY="$run/geometry"
"$root/.venv/bin/python" -u "$task_dir/test_offline_adapter.py" > "$run/tests.log" 2>&1
"$root/.venv/bin/python" -u "$task_dir/review.py" --root "$root" --geometry "$run/geometry" --source "$source_run" --output "$run/review" > "$run/review.log" 2>&1
cat "$run/review/summary.json"
