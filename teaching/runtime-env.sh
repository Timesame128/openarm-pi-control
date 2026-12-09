#!/bin/sh
# Source from a launcher after setting deploy to the absolute teaching directory.
set -eu
site="${OPENARM_ROBOT_ROOT:-$HOME/openarm_reproduce_20261017}"
installed="$deploy/../runtime"
if [ -n "${OPENARM_TEACHING_VENV:-}" ]; then
    venv=$OPENARM_TEACHING_VENV
elif [ -x "$deploy/.venv/bin/python" ]; then
    venv=$deploy/.venv
elif [ -n "${VIRTUAL_ENV:-}" ]; then
    venv=$VIRTUAL_ENV
elif [ -x "$installed/site/bin/python" ]; then
    venv=$installed/site
else
    venv=$site/.venv
fi
if [ -x "$venv/bin/python" ]; then
    export PATH="$venv/bin:$PATH"
fi
paths="$deploy/collection"
for package in "$deploy"/nodes/*/src "$deploy"/lib/*/src; do
    paths="$paths:$package"
done
# The site environment uses a separate directory for Pillow and filelock.
if [ "$venv" -ef "$installed/site" ] || [ "$venv" -ef "$site/.venv" ] || [ "$venv" = "$site/.venv" ]; then
    if [ -d "$installed/teaching-deps" ]; then
        paths="$paths:$installed/teaching-deps"
    elif [ -d "$site/left-keyboard-posforce-1bbed656/deps" ]; then
        paths="$paths:$site/left-keyboard-posforce-1bbed656/deps"
    fi
fi
export PYTHONPATH="$paths${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [ -z "${OPENARM_DATASETS_DIR:-}" ]; then
    if [ -d "$site/数据与回放/原始数据集" ]; then
        OPENARM_DATASETS_DIR="$site/数据与回放/原始数据集"
    else
        OPENARM_DATASETS_DIR="$deploy/datasets"
    fi
fi
case "$OPENARM_DATASETS_DIR" in
    /*) ;;
    *) OPENARM_DATASETS_DIR="$PWD/$OPENARM_DATASETS_DIR" ;;
esac
export OPENARM_DATASETS_DIR
