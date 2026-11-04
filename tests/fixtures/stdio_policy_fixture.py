"""仅用于 stdio 接入测试的假模型；没有网络、GPU 或电机功能。"""
import argparse
import json
from pathlib import Path
import sys
import time
import numpy as np

p=argparse.ArgumentParser()
p.add_argument('--run',type=Path,required=True)
p.add_argument('--delay-ms',type=float,default=205.)
a=p.parse_args()
metadata=dict(checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',num_steps=10)
print(json.dumps(dict(event='ready',metadata=metadata)),flush=True)
for line in sys.stdin:
    read_ns=time.time_ns()
    request=json.loads(line)
    # 实际读取生产者给出的同一份 NPZ，证明不是绕过观测的常量响应接口。
    with np.load(request['input_path'],allow_pickle=False) as z:
        marker=float(z['model_state'][0])
    before=time.time_ns()
    time.sleep(a.delay_ms/1000.)
    actions=np.array([[marker+i*.01,-.2,.3,.4,-.5,.6,-1.] for i in range(10)])
    with (a.run/f"actions_{request['sequence']}.npy").open('xb') as f:
        np.save(f,actions,allow_pickle=False)
    received=time.time_ns()
    response={k:request[k] for k in ('sequence','session','generation','observation_ns')}
    response.update(worker_read_ns=read_ns,before_send_ns=before,received_ns=received,
                    model_metadata=metadata,shape=[10,7],finite=True)
    print(json.dumps(response),flush=True)
