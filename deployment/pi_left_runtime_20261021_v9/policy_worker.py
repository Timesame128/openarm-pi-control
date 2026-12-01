"""Persistent policy transport. No robot control imports, no image export."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
from openpi_client import image_tools, msgpack_numpy
from websockets.sync.client import connect


def main():
    p=argparse.ArgumentParser();p.add_argument('--endpoint',required=True);p.add_argument('--run',type=Path,required=True);a=p.parse_args()
    packer=msgpack_numpy.Packer()
    try:
        with connect(a.endpoint,compression=None,proxy=None,ping_interval=None,max_size=8_000_000,open_timeout=15) as c:
            msgpack_numpy.unpackb(c.recv(timeout=15))
            print(json.dumps(dict(event='ready')),flush=True)
            for line in sys.stdin:
                request=json.loads(line);src=Path(request['input_path']).resolve()
                if a.run.resolve() not in src.parents:raise ValueError('Input escaped run directory')
                with np.load(src,allow_pickle=False) as z:
                    preprocessing_start=time.perf_counter()
                    # Same official PI05 ResizeImages(224,224) transform as the
                    # server. Already-224 images pass through there unchanged.
                    main=image_tools.resize_with_pad(z['main_rgb'],224,224)
                    wrist=image_tools.resize_with_pad(z['wrist_rgb'],224,224)
                    source_bytes=int(z['main_rgb'].nbytes+z['wrist_rgb'].nbytes)
                    payload={'observation/image':main,'observation/wrist_image':wrist,
                             'observation/state':z['model_state'],'prompt':request['prompt']}
                    preprocessing_ms=(time.perf_counter()-preprocessing_start)*1000
                before=time.time_ns();c.send(packer.pack(payload));reply=c.recv(timeout=90);after=time.time_ns()
                if isinstance(reply,str):raise RuntimeError(reply)
                response=msgpack_numpy.unpackb(reply);actions=np.asarray(response['actions'])
                if actions.shape!=(10,7) or not np.isfinite(actions).all():raise ValueError('Invalid action response')
                np.save(a.run/f"actions_{request['sequence']}.npy",actions,allow_pickle=False)
                age=(after-request['observation_ns'])/1e6
                print(json.dumps(dict(sequence=request['sequence'],shape=list(actions.shape),finite=True,
                    roundtrip_ms=(after-before)/1e6,server_timing=response.get('server_timing'),
                    observation_ns=request['observation_ns'],received_ns=after,
                    preprocessing_ms=preprocessing_ms,source_image_bytes=source_bytes,
                    transmitted_image_bytes=int(main.nbytes+wrist.nbytes),image_shape=list(main.shape),
                    observation_age_at_response_ms=age,passed_existing_200ms_freshness_gate=0<=age<=200,
                    hardware_control=False,execution_eligible=False,actions_executed=0)),flush=True)
    except Exception as exc:print(json.dumps(dict(error=repr(exc))),flush=True)


if __name__=='__main__':main()
