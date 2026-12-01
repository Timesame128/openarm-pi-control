#!/bin/sh
set -eu

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
exec /usr/bin/python3 "$deploy/collection/drag_task_dialog.py"
