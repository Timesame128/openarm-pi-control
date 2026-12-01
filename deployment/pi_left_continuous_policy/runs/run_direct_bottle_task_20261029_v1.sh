#!/usr/bin/env bash
set -u
cd /home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
/home/timesame/openarm_reproduce_20261017/.venv/bin/python -u main.py run-task-runtime --preparation /home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy/runs/direct_bottle_task_preparation_20261029_v1/preparation.json --authorization /home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy/runs/direct_bottle_task_authorization_20261029_v1.json --output runs/direct_bottle_task_hardware_20261029_v1 --endpoint ws://127.0.0.1:18901 > runs/direct_bottle_task_hardware_20261029_v1_console.log 2>&1
rc=$?
printf '%s\n' "$rc" > runs/direct_bottle_task_hardware_20261029_v1_exit_code.txt
exit "$rc"
