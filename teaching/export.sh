#!/bin/sh
set -eu

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$deploy/runtime-env.sh"
exec python "$deploy/collection/export_pi05.py" "$@"
