"""Persistent policy transport. No robot control imports, no image export."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
from openpi_client import image_tools, msgpack_numpy
from websockets.sync.client import connect
from shared_frame import SharedFrame


def main():
    p=argparse.ArgumentParser();p.add_argument('--endpoint',required=True);p.add_argument('--run',type=Path,required=True)
    p.add_argument('--shared-frame',type=Path);p.add_argument('--compression',choices=['none','deflate'],default='deflate');a=p.parse_args()
    packer=msgpack_numpy.Packer()
    shared=None
    try:
        if a.shared_frame:
            if a.shared_frame.resolve().parent!=a.run.resolve():raise ValueError('Shared frame escaped run directory')
            shared=SharedFrame(a.shared_frame)
        with connect(a.endpoint,compression=None if a.compression=='none' else 'deflate',proxy=None,ping_interval=None,max_size=8_000_000,open_timeout=15) as c:
            metadata=msgpack_numpy.unpackb(c.recv(timeout=15))
            print(json.dumps(dict(event='ready',metadata=metadata)),flush=True)
            for line in sys.stdin:
                worker_read_ns=time.time_ns();request=json.loads(line);src=Path(request['input_path']).resolve()
                if a.run.resolve() not in src.parents:raise ValueError('Input escaped run directory')
                preprocessing_start=time.perf_counter()
                if shared:
                    payload=shared.payload(request['sequence'],request['observation_ns'],request['prompt'])
                else:
                    with np.load(src,allow_pickle=False) as z:
                        payload={'observation/image':image_tools.resize_with_pad(z['main_rgb'],224,224),
                                 'observation/wrist_image':image_tools.resize_with_pad(z['wrist_rgb'],224,224),
                                 'observation/state':z['model_state'],'prompt':request['prompt']}
                source_bytes=int(payload['observation/image'].nbytes+payload['observation/wrist_image'].nbytes)
                wire=packer.pack(payload);del payload
                preprocessing_ms=(time.perf_counter()-preprocessing_start)*1000
                before=time.time_ns();c.send(wire);reply=c.recv(timeout=90);after=time.time_ns()
                if isinstance(reply,str):raise RuntimeError(reply)
                response=msgpack_numpy.unpackb(reply);actions=np.asarray(response['actions'])
                if actions.shape!=(10,7) or not np.isfinite(actions).all():raise ValueError('Invalid action response')
                np.save(a.run/f"actions_{request['sequence']}.npy",actions,allow_pickle=False)
                age=(after-request['observation_ns'])/1e6
                print(json.dumps(dict(sequence=request['sequence'],shape=list(actions.shape),finite=True,
                    session=request.get('session'),generation=request.get('generation'),
                    roundtrip_ms=(after-before)/1e6,server_timing=response.get('server_timing'),
                    observation_ns=request['observation_ns'],received_ns=after,
                    worker_read_ns=worker_read_ns,before_send_ns=before,
                    source_age_before_send_ms=(before-request['observation_ns'])/1e6,
                    producer_to_worker_ms=(worker_read_ns-request.get('queued_ns',worker_read_ns))/1e6,
                    preprocessing_ms=preprocessing_ms,source_image_bytes=source_bytes,
                    transmitted_image_bytes=source_bytes,image_shape=[224,224,3],
                    model_metadata=metadata,requested_compression=a.compression,shared_frame=shared is not None,
                    observation_age_at_response_ms=age,passed_existing_200ms_freshness_gate=0<=age<=200,
                    hardware_control=False,execution_eligible=False,actions_executed=0)),flush=True)
    except Exception as exc:print(json.dumps(dict(error=repr(exc))),flush=True)
    finally:
        if shared:shared.close()


if __name__=='__main__':main()
