"""Exact saved pixels -> actual permessage-deflate codec, entirely offline."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256


def benchmark(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    site=root.parent/'pi_checkpoint_bridge_20261019/.venv/lib/python3.12/site-packages';sys.path.insert(0,str(site))
    from openpi_client import image_tools,msgpack_numpy
    from websockets.extensions.permessage_deflate import PerMessageDeflate
    from websockets.frames import Frame,OP_BINARY
    run=root/'runs/startup_epoch_hardware_20261029_v1';events=[json.loads(x) for x in (run/'pipeline/pipeline_events.jsonl').read_text().splitlines()]
    requests=[x['data']['request'] for x in events if x['kind']=='active_request'];wire=[];model_hashes=[]
    with forbid_hardware_io() as attempts:
        for req in requests:
            with np.load(req['input_path'],allow_pickle=False) as z:
                payload={'observation/image':image_tools.resize_with_pad(z['main_rgb'],224,224),'observation/wrist_image':image_tools.resize_with_pad(z['wrist_rgb'],224,224),'observation/state':z['model_state'],'prompt':req['prompt']}
            binary=msgpack_numpy.Packer().pack(payload);wire.append(binary);model_hashes.append(hashlib.sha256(binary).hexdigest())
        profiles=[]
        for takeover in (False,True):
            make=lambda:PerMessageDeflate(not takeover,not takeover,12,12,{'memLevel':5})
            enc,dec=make(),make();sizes=[];encode=[];decode=[]
            for binary in wire:
                t=time.perf_counter_ns();frame=enc.encode(Frame(OP_BINARY,binary));encode.append((time.perf_counter_ns()-t)/1e6)
                t=time.perf_counter_ns();restored=dec.decode(frame,max_size=8_000_000);decode.append((time.perf_counter_ns()-t)/1e6)
                assert bytes(restored.data)==binary;sizes.append(len(frame.data))
                a,b=map(msgpack_numpy.unpackb,(binary,bytes(restored.data)))
                for key in ('observation/image','observation/wrist_image','observation/state'):np.testing.assert_array_equal(a[key],b[key])
                assert a['prompt']==b['prompt']
            profiles.append(dict(context_takeover=takeover,raw_payload_bytes=sum(map(len,wire)),compressed_payload_bytes=sum(sizes),ratio=sum(sizes)/sum(map(len,wire)),encode_mean_ms=float(np.mean(encode)),encode_p95_ms=float(np.percentile(encode,95)),decode_mean_ms=float(np.mean(decode)),decode_p95_ms=float(np.percentile(decode,95)),all_bytes_and_model_pixels_identical=True))
        observations=list((run/'pipeline/observations').glob('observation_*.json'))
        all_npz=sum((f.parent/json.loads(f.read_text())['input_file']).stat().st_size for f in observations)
        requested_npz=sum(Path(q['input_path']).stat().st_size for q in requests)
        result=dict(offline_payload_check_passed=True,requested_snapshots=len(requests),original_published_snapshots=len(observations),original_saved_npz_bytes=all_npz,npz_bytes_for_same18_request_times=requested_npz,
            demand_capture_work_comparison_only_not_a_new_camera_run=True,codec_profiles=profiles,
            source_request_hashes=model_hashes,window_bits=12,mem_level=5,measured_new_network_RTT_ms=None,
            latency_improvement_not_physically_verified=True,can_opened=False,camera_opened=False,new_inference_requests=0,hardware_io_attempts=attempts,
            source_sha256=sha256(__file__),input_events_sha256=sha256(run/'pipeline/pipeline_events.jsonl'))
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);benchmark(p.parse_args().output)
