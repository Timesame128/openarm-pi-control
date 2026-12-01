#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
cd "$task_dir"
mujoco_root="$(/home/timesame/openarm_reproduce_20261017/.venv/bin/python -c 'import mujoco,pathlib; print(pathlib.Path(mujoco.__file__).parent)')"
colcon build --packages-select openarm_left_peer_recovery --cmake-args -DBUILD_TESTING=ON -DMUJOCO_ROOT="$mujoco_root"
ctest --test-dir build/openarm_left_peer_recovery --output-on-failure
