#!/bin/sh
set -eu

usage() {
    cat <<'USAGE'
用法  ./teaching/block-to-box.sh
手拖示教方块入盒，使用既有方块任务语言与双相机。
输出  $OPENARM_DATASETS_DIR/left_arm_drag_block_to_box_rgb_dual/episodes/
在 Ubuntu 桌面启动窗口。现场配置使用 OPENARM_LEFT_CONFIG，使能由操作员在窗口内发起。
USAGE
}

if [ "$#" -gt 0 ]; then
    case "$1" in
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
fi

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
. "$deploy/runtime-env.sh"
cd -- "$deploy"
exec dora run dataflow-block-to-box.yaml
