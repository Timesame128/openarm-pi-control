#!/bin/sh
set -eu

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$deploy/runtime-env.sh"
cd -- "$deploy"
export OPENARM_DRAG_RUN_PID=$$
exec dora run dataflow-left-drag.yaml
