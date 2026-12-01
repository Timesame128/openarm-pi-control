#!/usr/bin/env bash
task_repro_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$task_repro_root/.venv/bin/activate"
export UV_CACHE_DIR="$task_repro_root/cache"
export UV_PYTHON_INSTALL_DIR="$task_repro_root/python"
export UV_INDEX_URL="https://pypi.tuna.tsinghua.edu.cn/simple"
export OPENARM_REPRO_ROOT="$task_repro_root"
