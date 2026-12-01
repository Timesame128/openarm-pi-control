#!/bin/sh
set -eu

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$deploy/runtime-env.sh"
if [ "$#" -eq 0 ]; then
    exec "$deploy/run-drag.sh"
fi
exec python "$deploy/collection/drag_task.py" "$@"
