#!/bin/sh
set -eu

usage() {
    cat <<'USAGE'
用法  ./示教采录/键盘示教.sh
键盘示教和双相机，录制网页在本机 127.0.0.1:8000。
输出  数据与回放/原始数据集/left_arm_keyboard_rgb_dual_peer/episodes/
在 Ubuntu 桌面启动窗口。现场配置使用 OPENARM_LEFT_CONFIG，使能由操作员在窗口内发起。
USAGE
}

if [ "$#" -gt 0 ]; then
    case "$1" in
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
fi

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
deploy="$root/left-keyboard-posforce-1bbed656"
exec "$deploy/run-collection.sh"
