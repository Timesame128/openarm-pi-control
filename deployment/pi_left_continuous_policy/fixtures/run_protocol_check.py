"""用真实冻结客户端做 P0.2 本地协议验收；全程合成输入，不调用真实模型。"""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import select
import subprocess
import sys
import threading
import time
import uuid

import numpy as np

PACKAGE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(PACKAGE))
from observations import publish_snapshot
from shadow_pipeline import stream_observations

manifest=json.loads((PACKAGE/'baseline_manifest.json').read_text())
root=Path(manifest['robot_root'])
base=PACKAGE/'runs'/('p0_2_protocol_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6])
base.mkdir(parents=True,exist_ok=False)
incoming=base/'observations';incoming.mkdir()
stderr=(base/'fixture_server.stderr.log').open('x',encoding='utf-8')
server=None
stop=threading.Event()
producer=None
producer_errors=[]
result=None
provider='local_protocol_fixture_no_model_loaded'
try:
    server=subprocess.Popen([str(root/'pi_checkpoint_bridge_20261019/.venv/bin/python'),'-u',
        str(PACKAGE/'fixtures/websocket_policy_fixture.py'),'--log',str(base/'fixture_requests.jsonl')],
        stdout=subprocess.PIPE,stderr=stderr,text=True,encoding='utf-8')
    if not select.select([server.stdout],[],[],10.)[0]:
        raise TimeoutError('Local protocol fixture did not start within 10 seconds')
    first=json.loads(server.stdout.readline())
    port=first['port']
    def produce():
        try:
            frame=np.zeros((48,64,3),np.uint8)
            sequence=1
            while not stop.is_set():
                now=time.time_ns()
                publish_snapshot(incoming,session='p0_2_protocol_fixture',sequence=sequence,
                    generation=sequence,prompt='synthetic protocol test; do not actuate',
                    main_frame=(now-2_000_000,frame),wrist_frame=(now-1_000_000,frame),
                    state_timestamp_ns=now,model_state=np.r_[.123,np.zeros(7)],
                    raw_motor_rad=np.zeros(8),created_ns=time.time_ns(),
                    source_mode='synthetic_protocol_fixture')
                sequence+=1;stop.wait(.04)
        except Exception as exc:producer_errors.append(repr(exc))
    producer=threading.Thread(target=produce)
    producer.start()
    result=stream_observations(manifest=PACKAGE/'baseline_manifest.json',
        observations=incoming,session='p0_2_protocol_fixture',endpoint=f'ws://127.0.0.1:{port}',
        output=base/'shadow',duration_s=12,max_requests=3,diagnostic_max_age_ns=600_000_000)
finally:
    stop.set()
    if producer:producer.join(timeout=2)
    if server is not None:
        server.terminate()
        try:server.wait(timeout=2)
        except subprocess.TimeoutExpired:
            server.kill();server.wait(timeout=2)
        server.stdout.close()
    stderr.close()

events=[json.loads(line) for line in (base/'shadow/ingress_trace.jsonl').read_text().splitlines()]
requests=[json.loads(line) for line in (base/'fixture_requests.jsonl').read_text().splitlines()]
rows=[e for e in events if e['kind']=='action_shadow']
admissions=[e for e in events if e['kind']=='response_admission']
wait_ticks=[]
for request in [e for e in events if e['kind']=='request_registered']:
    receipt=next(e for e in admissions if e['sequence']==request['sequence'])
    wait_ticks.append(sum(request['queued_ns']<e['tick_ns']<receipt['received_ns']
                          for e in events if e['kind'] in ('action_shadow','hold')))
identity_preserved=all(e['session']=='p0_2_protocol_fixture' and
                       e['source_mode']=='synthetic_protocol_fixture' for e in rows)
passed=bool(result['passed'] and not producer_errors and len(requests)==3 and
            len(admissions)==3 and rows and any(e['row']>0 for e in rows) and
            identity_preserved and all(n>=2 for n in wait_ticks) and
            all(abs(r['state_marker']-.123)<1e-6 for r in requests) and
            not result['worker_alive_after_close'])
code_files=['main.py','buffer_binding.py','observations.py','ingress.py','async_worker.py',
            'shadow_pipeline.py','camera_source.py','test_ingress.py','test_camera_source.py',
            'fixtures/websocket_policy_fixture.py','fixtures/run_protocol_check.py']
report=dict(passed=passed,provider=provider,real_checkpoint_loaded=False,
    real_checkpoint_inference_requests=0,live_camera_capture=False,
    local_protocol_fixture_requests=len(requests),admitted_chunks=result['admitted_chunks'],
    source_generation_preserved=identity_preserved,shadow_action_rows=len(rows),
    ticks_while_each_request_in_flight=wait_ticks,
    worker_alive_after_close=result['worker_alive_after_close'],
    source_sha256={f:hashlib.sha256((PACKAGE/f).read_bytes()).hexdigest() for f in code_files},
    producer_errors=producer_errors,hardware_control=False,actions_executed=0,can_opened=False,
    output=str(base),underlying_shadow_summary=str(base/'shadow/summary.json'))
with (base/'protocol_result.json').open('x',encoding='utf-8') as f:json.dump(report,f,indent=2)
print(json.dumps(report),flush=True)
raise SystemExit(0 if passed else 1)
