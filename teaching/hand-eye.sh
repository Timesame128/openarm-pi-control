#!/bin/sh
set -eu
deploy=$(CDPATH= cd -P -- "$(dirname -- "$0")" && pwd)
. "$deploy/runtime-env.sh"
hand_eye_deps="$deploy/../runtime/hand-eye-deps"
if [ -d "$hand_eye_deps" ]; then
    PYTHONPATH="$hand_eye_deps:$PYTHONPATH"
fi
export PYTHONPATH="$PYTHONPATH:$deploy/../src"
exec python -m openarm_tools.openarm_teach.hand_eye "$@"
