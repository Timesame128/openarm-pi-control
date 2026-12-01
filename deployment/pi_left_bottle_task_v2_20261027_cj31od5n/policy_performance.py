"""AutoDL-only isolated policy/transport benchmark; unchanged checkpoint files."""
import argparse
import asyncio
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from openpi.policies import policy_config
from openpi.training import config
from openpi_client import msgpack_numpy
from websockets.asyncio.server import serve


def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path)
    p.add_argument('--port',type=int,default=8001);p.add_argument('--steps',type=int,default=10)
    a=p.parse_args()
    if a.steps not in (5,8,10):raise ValueError('Explicit supported benchmark sampling configuration required')
    checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999'
    started=time.perf_counter()
    policy=policy_config.create_trained_policy(config.get_config('pi05_libero_all40_full'),checkpoint,sample_kwargs={'num_steps':10})
    print(json.dumps(dict(event='loaded',elapsed_s=time.perf_counter()-started)),flush=True)
    rng=np.random.default_rng(42)
    obs={'observation/image':rng.integers(0,256,(224,224,3),dtype=np.uint8),
         'observation/wrist_image':rng.integers(0,256,(224,224,3),dtype=np.uint8),
         'observation/state':np.array([0.,0.,1.6,np.pi,0.,0.,.04,.04],np.float32),
         'prompt':'pick up the object'}
    results={};saved={}
    for steps in (10,8,5):
        policy._sample_kwargs={'num_steps':steps}
        warm=time.perf_counter();policy.infer(obs)
        print(json.dumps(dict(event='warm',steps=steps,elapsed_s=time.perf_counter()-warm)),flush=True)
        elapsed=[]
        for i in range(8):
            before=time.perf_counter();reply=policy.infer(obs);elapsed.append((time.perf_counter()-before)*1000)
            assert np.asarray(reply['actions']).shape==(10,7) and np.isfinite(reply['actions']).all()
        results[str(steps)]=dict(times_ms=elapsed,mean_ms=float(np.mean(elapsed)),p95_ms=float(np.percentile(elapsed,95)))
    # Compare denoising choices with identical noise; this is not a task-success
    # evaluation and the non-default choices are labelled in every response.
    comparison=[]
    for seed in range(3):
        noise=np.random.default_rng(seed).normal(size=(policy._model.action_horizon,policy._model.action_dim)).astype(np.float32)
        for steps in (10,8,5):
            policy._sample_kwargs={'num_steps':steps}
            actions=np.asarray(policy.infer(obs,noise=noise)['actions']);saved[f'seed{seed}_steps{steps}']=actions
            if steps!=10:
                baseline=saved[f'seed{seed}_steps10'];diff=np.abs(actions-baseline)
                comparison.append(dict(seed=seed,steps=steps,maximum_action_absolute_difference=float(diff.max()),
                    per_component_maximum_absolute_difference=diff.max(axis=0).tolist(),
                    gripper_sign_changes=int(np.count_nonzero(np.sign(actions[:,6])!=np.sign(baseline[:,6])))))
    report=dict(checkpoint=checkpoint,config='pi05_libero_all40_full',benchmark='synthetic input; no robot',
        timing_by_steps=results,same_noise_comparison=comparison,hardware_control=False,actions_executed=0,
        reduced_steps_task_quality_validated=False,default_service_steps=a.steps)
    with (a.run/'benchmark.json').open('x') as f:json.dump(report,f,indent=2)
    np.savez(a.run/'synthetic_step_comparison.npz',**saved)
    policy._sample_kwargs={'num_steps':a.steps};policy.infer(obs)
    async def handler(ws):
        packer=msgpack_numpy.Packer()
        await ws.send(packer.pack(dict(policy.metadata,num_steps=a.steps,checkpoint=checkpoint,transport='lossless-deflate')))
        async for payload in ws:
            try:
                request=msgpack_numpy.unpackb(payload)
                if set(request)=={'probe_echo'}:
                    blob=request['probe_echo']
                    reply=dict(echo_bytes=len(blob),sha256=hashlib.sha256(blob).hexdigest(),hardware_control=False)
                else:
                    before=time.perf_counter();reply=policy.infer(request)
                    reply['server_timing']=dict(infer_ms=(time.perf_counter()-before)*1000,num_steps=a.steps)
                await ws.send(packer.pack(reply))
            except Exception as exc:
                await ws.send(json.dumps(dict(error=repr(exc))));await ws.close();return
    async def run():
        async with serve(handler,'127.0.0.1',a.port,compression='deflate',max_size=8_000_000,ping_interval=None):
            print(json.dumps(dict(event='ready',port=a.port,num_steps=a.steps)),flush=True)
            await asyncio.Future()
    asyncio.run(run())


if __name__=='__main__':main()
