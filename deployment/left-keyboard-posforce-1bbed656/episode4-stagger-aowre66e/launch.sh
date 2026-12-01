#!/bin/bash
set -euo pipefail
cd '/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656'
source ./runtime-env.sh
cd '/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656'
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
export OPENARM_LEFT_HARDWARE_AUTHORIZED=1 OPENARM_LEFT_CONFIG='/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/episode4-stagger-aowre66e/session.yaml'
export OPENARM_LEFT_DRAG_REPLAY='/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/episode4-stagger-aowre66e/drag_trajectory.npz'
export OPENARM_MAIN_CAPTURE_PATH=/dev/v4l/by-path/pci-0000:02:03.0-usb-0:2:1.3-video-index0
exec dora run 'dataflow-episode4-stagger-aowre66e.yaml' >> 'episode4-stagger-aowre66e/run.log' 2>&1
