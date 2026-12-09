#!/bin/sh
set -eu
repo=$(CDPATH= cd -P -- "$(dirname -- "$0")/../.." && pwd)
exec /bin/sh "$repo/tools/field-policy.sh" "$@"
