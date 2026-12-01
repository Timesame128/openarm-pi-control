#!/bin/bash
set -euo pipefail
cd '/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656'
printf '%s\n' '将 can1 发送队列从 10 调到 20。请输入本机管理员密码。'
sudo -v
source ./runtime-env.sh
cd '/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656'
export PYTHONDONTWRITEBYTECODE=1
python drag-episode3-replay-6NLiGL/read-state.py > 'episode4-adaptive-qwhfoc1u/queue_state_before.json'
exec 9<> '/home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/../left_arm_commissioning/can1-control.lock'
flock -n 9
! pgrep -x dora >/dev/null
test "$(cat /sys/class/net/can1/tx_queue_len)" = 10
/usr/sbin/tc -s qdisc show dev can1 > 'episode4-adaptive-qwhfoc1u/qdisc_before_resize.txt'
grep -Fq 'backlog 0b 0p' 'episode4-adaptive-qwhfoc1u/qdisc_before_resize.txt'
sudo -n /usr/sbin/ip link set dev can1 txqueuelen 20
test "$(cat /sys/class/net/can1/tx_queue_len)" = 20
/usr/sbin/ip -details -statistics link show dev can1 > 'episode4-adaptive-qwhfoc1u/can_after_resize.txt'
/usr/sbin/tc -s qdisc show dev can1 > 'episode4-adaptive-qwhfoc1u/qdisc_after_resize.txt'
printf '%s\n' 'txqueuelen=20' > 'episode4-adaptive-qwhfoc1u/queue_resize_confirmed.txt'
printf '%s\n' 'can1 发送队列已验证为 20。'
sleep 4
