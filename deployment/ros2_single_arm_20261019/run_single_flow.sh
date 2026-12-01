#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/env.sh"
exec /usr/bin/python3 "$task_dir/run_single_flow.py"
