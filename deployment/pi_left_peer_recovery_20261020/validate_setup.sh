#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
bash "$task_dir/build.sh"
source "$task_dir/env.sh"
cd "$task_dir"
/usr/bin/python3 -m unittest -v test_audit test_launch test_tracking
replay_result="$(mktemp "$task_dir/provenance/replay_result_XXXXXX.json")"
"$task_dir/build/openarm_left_peer_recovery/test_bounded_target" \
  "$task_dir/provenance/old_trace_and_synthetic_stationary.csv" | tee "$replay_result"
