"""Synthetic active-owner protocol fixture. No model, GPU, CAN or camera."""
import argparse,json,sys,time
from pathlib import Path
import numpy as np

p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True)
p.add_argument('--pattern',choices=['legacy','task_forward'],default='legacy')
p.add_argument('--fail-after',type=int);a=p.parse_args()
metadata=dict(checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',num_steps=10,provider='synthetic_active_owner_fixture_no_model')
print(json.dumps(dict(event='ready',metadata=metadata)),flush=True)
for line in sys.stdin:
    request=json.loads(line);read=time.time_ns()
    if a.fail_after is not None and request['sequence']>a.fail_after:raise RuntimeError('Synthetic input fault for task return fixture')
    with np.load(request['input_path'],allow_pickle=False) as z:marker=float(z['model_state'][0])
    before=time.time_ns();time.sleep(.205)
    actions=np.c_[.01*np.sin(marker+request['sequence']*.3+np.arange(10)[:,None]*.05+np.arange(6)),np.repeat(-1.,10)]
    if a.pattern=='task_forward':actions=np.tile([-.25,0.,0.,0.,0.,0.,-1.],(10,1))
    with (a.run/f"actions_{request['sequence']}.npy").open('xb') as f:np.save(f,actions,allow_pickle=False)
    r={k:request[k] for k in ('session','sequence','generation','observation_ns')}
    r.update(worker_read_ns=read,before_send_ns=before,received_ns=time.time_ns(),model_metadata=metadata,shape=[10,7],finite=True)
    print(json.dumps(r),flush=True)
