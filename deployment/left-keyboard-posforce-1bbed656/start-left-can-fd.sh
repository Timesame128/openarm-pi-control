#!/bin/bash
set -u

deploy=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd) || exit 1
lock="$deploy/../left_arm_commissioning/can1-control.lock"
interface=/sys/class/net/can1

can1_is_up() {
    local flags
    read -r flags <"$interface/flags" && (( flags & 1 ))
}

connect_can1() (
    if [[ ! -r "$interface/flags" ]]; then
        printf '%s\n' '未找到 can1，请检查左臂 USB-CAN 适配器。'
        exit 1
    fi
    if ! can1_is_up; then
        printf '%s\n' '请输入 Ubuntu 本机管理员密码。输入时不会显示字符。'
        sudo -v || exit 1
        exec 9<"$lock" || exit 1
        flock -n 9 || { printf '%s\n' 'can1 正被另一会话使用。'; exit 1; }
        if ! can1_is_up; then
            sudo -n /usr/sbin/ip link set dev can1 type can bitrate 1000000 sample-point 0.75 sjw 10 \
                dbitrate 5000000 dsample-point 0.75 dsjw 2 fd on restart-ms 0 || exit 1
            sudo -n /usr/sbin/ip link set dev can1 txqueuelen 20 up || exit 1
        fi
    fi
    /usr/sbin/ip -details link show dev can1 || exit 1
    if ! can1_is_up || [[ $(<"$interface/mtu") != 72 ]]; then
        printf '%s\n' 'can1 尚未以 CAN FD 模式启动。'
        exit 1
    fi
)

printf '%s\n' 'OpenArm 左臂 CAN FD 连接'
if connect_can1; then
    printf '\n%s\n' 'can1 CAN FD 已就绪。返回示教窗口继续。'
else
    printf '\n%s\n' '连接未完成，请查看上方提示。'
fi
read -r -p '按 Enter 关闭此终端。'
