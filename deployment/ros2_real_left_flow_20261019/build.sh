#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
cd "$task_dir"
colcon build --packages-select openarm_left_real --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarm_left_real --output-on-failure
source "$task_dir/env.sh"
/usr/bin/python3 -m unittest -v test_contract
