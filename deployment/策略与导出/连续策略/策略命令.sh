#!/bin/sh
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
cd -- "$root/pi_left_continuous_policy"
if [ "$#" -eq 0 ]; then
    set -- --help
fi
exec "$root/.venv/bin/python" -B "$root/pi_left_continuous_policy/main.py" "$@"
