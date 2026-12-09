#!/bin/sh
set -eu
deploy=$(CDPATH= cd -P -- "$(dirname -- "$0")/../../../teaching" && pwd)
. "$deploy/runtime-env.sh"
export PYTHONPATH="$PYTHONPATH:$deploy/../src"
cd -- "$deploy"
exec python -m openarm_teleop_vr.openarm_teleop_vr.vr_launch "$@"
