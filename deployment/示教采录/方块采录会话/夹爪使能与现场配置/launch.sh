#!/bin/bash
set -euo pipefail
root=/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656
run=block-pick-enable-gwzTlp
cd "$root"
source ./runtime-env.sh
cd "$root"
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority
export OPENARM_LEFT_HARDWARE_AUTHORIZED=1 OPENARM_LEFT_CONFIG="$root/$run/session.yaml"
export OPENARM_MAIN_CAPTURE_PATH=/dev/v4l/by-path/pci-0000:02:03.0-usb-0:2:1.3-video-index0
exec dora run "dataflow-$run.yaml" >> "$run/run.log" 2>&1
