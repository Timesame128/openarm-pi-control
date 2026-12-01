#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_dir/env_ros2.sh"
echo "ROS2 MOCK ONLY; domain=$ROS_DOMAIN_ID; namespace=/openarm_mock; Ctrl+C to exit."
exec ros2 launch "$task_dir/mock_bimanual.launch.py"
