#!/bin/sh
set -eu
cd -- "$(dirname -- "$0")"
export PATH=/home/timesame/openarm_reproduce_20261017/.venv/bin:"$PATH"
export PYTHONPATH=/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/deps:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/collection:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/nodes/dora-openarm/src:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/nodes/dora-openarm-keyboard/src:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/nodes/dora-openarm-kinematics/src:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/nodes/dora-openarm-smoother/src:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/lib/openarm_control/src:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/lib/openarm_driver/src:/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/lib/openarm_mujoco/src
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec dora run dataflow-left-collection.yaml
