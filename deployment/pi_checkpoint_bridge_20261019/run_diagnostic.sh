#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if ! task_capture_output="$(bash "$task_dir/../ros2_single_arm_20261019/run_real_readonly.sh")"; then
    printf '%s\n' "$task_capture_output"
    exit 1
fi
task_capture_dir="$(printf '%s\n' "$task_capture_output" | /usr/bin/python3 -c 'import json,sys; r=json.load(sys.stdin); assert r["passed"]; print(r["run_dir"])')"
printf 'Read-only capture passed: %s\n' "$task_capture_dir"
exec env -u PYTHONPATH -u PYTHONHOME -u VIRTUAL_ENV \
    "$task_dir/.venv/bin/python" "$task_dir/diagnostic_client.py" \
    --capture-dir "$task_capture_dir" --diagnostic-zero-state "$@"
