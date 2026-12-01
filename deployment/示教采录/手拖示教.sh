#!/bin/sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
deploy="$root/left-keyboard-posforce-1bbed656"
if [ "$#" -eq 0 ]; then
    exec "$deploy/run-drag.sh"
fi
exec "$root/.venv/bin/python" "$deploy/collection/drag_task.py" "$@"
