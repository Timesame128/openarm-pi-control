#!/bin/bash
set -euo pipefail
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656
source ./runtime-env.sh
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/episode4-disabled-diagnostic-hVCVxJPk
unset OPENARM_LEFT_CONFIG OPENARM_LEFT_HARDWARE_AUTHORIZED
export PYTHONPATH="/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/episode4-adaptive-qwhfoc1u:$PYTHONPATH"
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
export OPENARM_MAIN_CAPTURE_PATH=/dev/v4l/by-path/pci-0000:02:03.0-usb-0:2:1.3-video-index0
cat /sys/class/net/can1/statistics/tx_packets > tx_before.txt
python system_wake.py &
exec dora run graph.yaml >> run.log 2>&1
