"""Recorded-payload network/compute timing only; never refreshes sensor timestamps."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from openpi_client import msgpack_numpy
from websockets.sync.client import connect


def main():
    p=argparse.ArgumentParser();p.add_argument('--endpoint',required=True);p.add_argument('--recording',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--compression',choices=['none','deflate'],default='none')
    p.add_argument('--echo',action='store_true');p.add_argument('--count',type=int,default=10);a=p.parse_args()
    with np.load(a.recording,allow_pickle=False) as z:
        payload={'observation/image':z['main_rgb'],'observation/wrist_image':z['wrist_rgb'],
                 'observation/state':z['model_state'],'prompt':'pick up the object'}
    packer=msgpack_numpy.Packer();binary=packer.pack(payload);rows=[]
    with connect(a.endpoint,compression=None if a.compression=='none' else 'deflate',proxy=None,ping_interval=None,max_size=8_000_000) as ws:
        metadata=msgpack_numpy.unpackb(ws.recv());pings=[]
        for i in range(8):
            before=time.perf_counter();pong=ws.ping()
            if not pong.wait(5):raise TimeoutError('No pong')
            pings.append((time.perf_counter()-before)*1000)
        for i in range(a.count):
            before=time.perf_counter();ws.send(packer.pack({'probe_echo':binary}) if a.echo else binary)
            reply=msgpack_numpy.unpackb(ws.recv(timeout=60));elapsed=(time.perf_counter()-before)*1000
            if a.echo:
                assert reply['sha256']==hashlib.sha256(binary).hexdigest();item=dict(roundtrip_ms=elapsed)
            else:
                actions=np.asarray(reply['actions']);assert actions.shape==(10,7) and np.isfinite(actions).all()
                item=dict(roundtrip_ms=elapsed,server_timing=reply.get('server_timing'))
            rows.append(item)
    result=dict(endpoint=a.endpoint,metadata=metadata,compression=a.compression,payload_bytes=len(binary),
        ping_ms=pings,responses=rows,source='saved observation transport benchmark; no live freshness assertion',
        hardware_control=False,execution_eligible=False,actions_executed=0)
    with a.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()
