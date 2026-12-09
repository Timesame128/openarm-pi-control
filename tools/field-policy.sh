#!/bin/sh
# Resolve relative arguments and video output against the field data directory.
set -eu
repo=$(CDPATH= cd -P -- "$(dirname -- "$0")/.." && pwd)
site=${OPENARM_ROBOT_ROOT:-"$HOME/openarm_reproduce_20261017"}
workdir="$site/数据与回放"
cd -- "$workdir"
export PYTHONPATH="$repo/src${PYTHONPATH:+:$PYTHONPATH}"
export OPENARM_VIDEO_ROOT="$workdir/videos"
export OPENARM_POLICY_MANIFEST="$repo/runtime/pi-control/baseline_manifest.json"
if [ "$#" -eq 0 ]; then set -- --help; fi
exec "$repo/runtime/site/bin/python" -P -B -m openarm_control "$@"
