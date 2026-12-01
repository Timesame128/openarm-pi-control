#!/bin/bash
set -euo pipefail
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656
source ./runtime-env.sh
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/episode4-monotonic-GnUoA9nc
for i in $(seq 1 160); do
    test -s after.json && test -s diagnostic.json && break
    sleep 2
done
test -s diagnostic.json
python verify_field.py
python install_clock.py
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656
python -m pytest -q tests/test_drag_teaching.py tests/test_drag_damping_dynamics.py tests/test_split_control.py
