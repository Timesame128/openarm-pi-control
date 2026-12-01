#!/bin/sh
set -eu

caller=$PWD
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
deploy="$root/left-keyboard-posforce-1bbed656"
. "$deploy/runtime-env.sh"
cd -- "$caller"
exec python "$deploy/collection/export_pi05.py" "$@"
