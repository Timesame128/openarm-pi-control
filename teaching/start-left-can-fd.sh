#!/bin/bash
here=$(CDPATH= cd -P -- "$(dirname -- "$0")" && pwd) || exit 1
exec bash "$here/../src/openarm_motor_manager/scripts/start-left-can-fd.sh" "$@"
