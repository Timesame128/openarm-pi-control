#!/bin/bash
set -euo pipefail
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656
source ./runtime-env.sh
cd /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/episode4-disabled-diagnostic-hVCVxJPk
for i in $(seq 1 180); do
  if [[ -s timing.npz && -s replay_camera/captures.json && -s system-wake.npy && -s scheduler.json ]]; then break; fi
  sleep 2
done
test -s timing.npz && test -s replay_camera/captures.json && test -s system-wake.npy && test -s scheduler.json
systemctl --user stop openarm-shadow-hvcvxjpk.service
test "$(systemctl --user show openarm-shadow-hvcvxjpk.service -p MainPID --value)" = 0
cat /sys/class/net/can1/statistics/tx_packets > tx_after.txt
python /home/timesame/openarm_reproduce_20261017/left-keyboard-posforce-1bbed656/drag-episode3-replay-6NLiGL/read-state.py > after.json
python analyze.py > analysis.out
python make_video.py
python - <<'PY'
import cv2, pathlib, json
p=pathlib.Path('dual_camera.mp4')
cap=cv2.VideoCapture(str(p))
assert cap.isOpened()
n=0
while True:
 ok, frame=cap.read()
 if not ok: break
 assert frame.shape[:2]==(360,1056)
 n+=1
fps=cap.get(cv2.CAP_PROP_FPS)
assert n==int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) and fps==15
cap.release()
ph=json.loads(pathlib.Path('replay_camera/captures.json').read_text())['phases']
assert abs(n/fps-(ph[-1]['observed_time_ns']-ph[0]['observed_time_ns'])/1e9)<=1/fps
pathlib.Path('video_verified.json').write_text(json.dumps(dict(frames=n,seconds=n/fps,width=1056,height=360,fps=fps,bytes=p.stat().st_size)))
PY
sha256sum dual_camera.mp4 diagnostic.json timing.npz system-wake.npy > SHA256SUMS
