#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/../ros2_offline_20261019/env_ros2.sh"
export DISPLAY="${DISPLAY:-:0}"
task_xauthority="/run/user/$(id -u)/gdm/Xauthority"
if [[ -z "${XAUTHORITY:-}" && -f "$task_xauthority" ]]; then
  export XAUTHORITY="$task_xauthority"
fi
exec /usr/bin/python3 "$task_dir/preview_live.py" "$@"
