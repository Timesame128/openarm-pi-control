#!/bin/sh
set -eu
here=$(CDPATH= cd -P -- "$(dirname -- "$0")" && pwd)
exec sh "$here/../src/openarm_ros2/openarm_bringup/pico-desktop.sh" "$@"
