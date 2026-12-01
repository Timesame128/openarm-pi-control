"""AutoDL native-10-step masked-camera optimization with equivalence gate."""
import argparse
import asyncio
import hashlib
import json
from pathlib import Path
import time
import types

import numpy as np
from openpi.policies import policy_config
from openpi.training import config
from openpi.shared import nnx_utils
from openpi_client import msgpack_numpy
from websockets.asyncio.server import serve

from masked_camera_sampler import guard_absent_right,sample_keep_masked_tokens


def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--port',default=8001,type=int);a=p.parse_args()
    checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999'
    policy=policy_config.create_trained_policy(config.get_config('pi05_libero_all40_full'),checkpoint,sample_kwargs={'num_steps':10})
    if not policy._model.pi05:raise ValueError('PI05-only optimization')
    original_transform=policy._input_transform
    policy._input_transform=lambda value:guard_absent_right(original_transform(value))
    native=policy._sample_actions;fast=nnx_utils.module_jit(types.MethodType(sample_keep_masked_tokens,policy._model))
    def infer(obs,optimized,noise=None):
        policy._sample_actions=fast if optimized else native
        return policy.infer(obs,noise=noise)
    rng=np.random.default_rng(88)
    examples=[]
    for index in range(3):
        examples.append({'observation/image':rng.integers(0,256,(224,224,3),dtype=np.uint8),
             'observation/wrist_image':rng.integers(0,256,(224,224,3),dtype=np.uint8),
             'observation/state':np.array([.1*index,-.03*index,1.6,np.pi,.01*index,0.,.04,.04],np.float32),
             'prompt':'pick up the object'})
    differences=[];saved={}
    for index,obs in enumerate(examples):
        for seed in range(2):
            noise=np.random.default_rng(seed).normal(size=(policy._model.action_horizon,policy._model.action_dim)).astype(np.float32)
            before=time.perf_counter();baseline=np.asarray(infer(obs,False,noise)['actions'])
            print(json.dumps(dict(event='native_reference',scene=index,seed=seed,elapsed_s=time.perf_counter()-before)),flush=True)
            before=time.perf_counter();optimized=np.asarray(infer(obs,True,noise)['actions'])
            print(json.dumps(dict(event='optimized_comparison',scene=index,seed=seed,elapsed_s=time.perf_counter()-before)),flush=True)
            delta=np.abs(optimized-baseline)
            differences.append(dict(scene=index,seed=seed,max_absolute_action_difference=float(delta.max()),
                gripper_sign_changes=int(np.count_nonzero(np.sign(optimized[:,6])!=np.sign(baseline[:,6])))))
            saved[f'scene{index}_seed{seed}_native']=baseline;saved[f'scene{index}_seed{seed}_optimized']=optimized
    equivalent=all(x['max_absolute_action_difference']<=1e-5 and x['gripper_sign_changes']==0 for x in differences)
    report=dict(native_steps=10,optimized_steps=10,checkpoint=checkpoint,comparisons=differences,
                synthetic_equivalence_passed=equivalent,hardware_control=False,actions_executed=0)
    np.savez(a.run/'equivalence_actions.npz',**saved)
    with (a.run/'equivalence.json').open('x') as f:json.dump(report,f,indent=2)
    if not equivalent:raise ValueError('Masked-camera optimization failed strict equivalence; service not started')
    timing={}
    for optimized,label in ((False,'native'),(True,'two_cameras')):
        infer(examples[0],optimized)
        values=[]
        for i in range(12):
            before=time.perf_counter();infer(examples[0],optimized);values.append((time.perf_counter()-before)*1000)
        timing[label]=dict(times_ms=values,mean_ms=float(np.mean(values)),p95_ms=float(np.percentile(values,95)))
    with (a.run/'timing.json').open('x') as f:json.dump(timing,f,indent=2)
    infer(examples[0],True)
    async def handler(ws):
        packer=msgpack_numpy.Packer()
        await ws.send(packer.pack(dict(policy.metadata,num_steps=10,checkpoint=checkpoint,
            optimization='skip_masked_right_encoder_keep_token_shape',synthetic_equivalence_passed=True)))
        async for blob in ws:
            try:
                request=msgpack_numpy.unpackb(blob)
                if set(request)=={'probe_echo'}:
                    data=request['probe_echo'];reply=dict(echo_bytes=len(data),sha256=hashlib.sha256(data).hexdigest())
                else:
                    before=time.perf_counter();reply=infer(request,True)
                    reply['server_timing']=dict(infer_ms=(time.perf_counter()-before)*1000,num_steps=10)
                await ws.send(packer.pack(reply))
            except Exception as exc:await ws.send(json.dumps(dict(error=repr(exc))));await ws.close();return
    async def run():
        async with serve(handler,'127.0.0.1',a.port,compression='deflate',max_size=8_000_000,ping_interval=None):
            print(json.dumps(dict(event='ready',port=a.port,num_steps=10)),flush=True);await asyncio.Future()
    asyncio.run(run())


if __name__=='__main__':main()
