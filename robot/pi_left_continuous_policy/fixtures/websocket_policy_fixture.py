"""本地 WebSocket 协议夹具；不加载模型、checkpoint、CUDA 或机器人。"""
import argparse
import json
from pathlib import Path
import time

import numpy as np
from openpi_client import msgpack_numpy
from websockets.sync.server import serve

p=argparse.ArgumentParser()
p.add_argument('--log',type=Path,required=True)
p.add_argument('--delay-ms',type=float,default=205.)
a=p.parse_args()
metadata=dict(checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',
              num_steps=10,provider='local_protocol_fixture_no_model_loaded')
log=a.log.open('x',encoding='utf-8')


def handle(connection):
    packer=msgpack_numpy.Packer()
    connection.send(packer.pack(metadata))
    for wire in connection:
        payload=msgpack_numpy.unpackb(wire)
        main=np.asarray(payload['observation/image'])
        wrist=np.asarray(payload['observation/wrist_image'])
        state=np.asarray(payload['observation/state'])
        if (main.shape!=(224,224,3) or wrist.shape!=(224,224,3)
                or main.dtype!=np.uint8 or wrist.dtype!=np.uint8 or state.shape!=(8,)):
            raise ValueError('Real client sent an incompatible payload')
        log.write(json.dumps(dict(main_shape=list(main.shape),wrist_shape=list(wrist.shape),
            state_marker=float(state[0]),prompt=payload['prompt'],
            provider='local_protocol_fixture_no_model_loaded'))+'\n')
        log.flush()
        time.sleep(a.delay_ms/1000.)
        actions=np.array([[float(state[0])+i*.01,-.2,.3,.4,-.5,.6,-1.] for i in range(10)])
        connection.send(packer.pack(dict(actions=actions,server_timing=dict(fixture_only=True))))


with serve(handle,'127.0.0.1',0,compression=None,max_size=2_000_000) as server:
    print(json.dumps(dict(port=server.socket.getsockname()[1],provider=metadata['provider'])),flush=True)
    server.serve_forever()
