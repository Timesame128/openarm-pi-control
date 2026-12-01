#!/bin/sh
set -eu

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$deploy/runtime-env.sh"
cd -- "$deploy"
exec dora run dataflow-left-collection.yaml
