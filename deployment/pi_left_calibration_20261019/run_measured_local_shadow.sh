#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
task_measurements=(
  "$task_dir/sessions/20261019T130733Z_fd49dab5/measurement.json"
  "$task_dir/sessions/20261019T143534Z_b49c1fb6/measurement.json"
  "$task_dir/sessions/20261019T131233Z_a57e02c2/measurement.json"
)
exec bash "$task_dir/run_local_shadow.sh" --measurements "${task_measurements[@]}" "$@"
