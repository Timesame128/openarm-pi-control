#!/bin/sh
set -eu
cd -- "$(dirname -- "$0")"
. ./runtime-env.sh
export OPENARM_DRAG_RUN_PID=$$
exec dora run dataflow-left-drag.yaml
