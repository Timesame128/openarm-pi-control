"""P0.4b 仅假设备的离线运行层验收；无实机执行分支。"""
import datetime
import io
import json
from pathlib import Path
import unittest

from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from execution_records import sha


def audit_fake_dispatch(path,modules,nominal):
    """从最终事件字节独立复算；不重新编码，更不发送任何数据。"""
    import openarm_can as oa
    import numpy as np
    events=[json.loads(x) for x in Path(path).read_text().splitlines()]
    prepared={e['data']['command_id']:e for e in events if e['kind']=='dispatch_prepared'}
    outcomes=[e for e in events if e['kind']=='dispatch_result']
    if len(outcomes)!=len(prepared):raise ValueError('Missing or duplicate fake dispatch receipt')
    seen=set();count=0;maximum=0.;peaks=np.zeros(8)
    for outcome in outcomes:
        data=outcome['data'];key=data['command_id'];before=prepared[key];source=before['data']
        if key in seen or outcome['parents']!=[before['event_id']]:raise ValueError('Fake receipt source mismatch')
        seen.add(key)
        if not data['passed'] or data['fake_frames_accepted']!=8 or data['actual_can_frames']!=0:
            raise ValueError('Nominal fake vector receipt incomplete')
        duration=data['finished_monotonic_ns']-source['control_monotonic_started_ns']
        if not 0<=duration<=100_000_000:raise ValueError('Recorded monotonic dispatch deadline violated')
        state=source['feedback'];encoded=source['encoded']
        for i,packet in enumerate(source['packets']):
            b=bytes.fromhex(packet['payload_hex']);lim=oa.Motor.get_limit_param(modules['execution_core'].TYPES[i])
            q=((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax
            v=((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax
            kp=(((b[3]&15)<<8)|b[4])*500/4095
            kd=((b[5]<<4)|(b[6]>>4))*5/4095
            ff=(((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax
            value=kp*(q-state['qpos_rad'][i])+kd*(v-state['qvel_rad_s'][i])+ff
            maximum=max(maximum,abs(value-packet['nominal_nm']));peaks[i]=max(peaks[i],abs(value))
            if encoded is None:
                if kp or kd:raise ValueError('Preload has nonzero decoded gain')
            elif abs(value)>encoded['command_budget_nm'][i]+1e-9:raise ValueError('Independent SDK budget violation')
            count+=1
    if maximum>1e-9 or count!=nominal['fake_frames']+nominal['preload_fake_frames']:
        raise ValueError('Fake frame/independent nominal audit mismatch')
    return dict(passed=True,complete_fake_vectors=len(outcomes),sdk_packets_independently_decoded=count,
        maximum_nominal_decode_difference_nm=maximum,peak_decoded_nominal_nm=peaks.tolist(),
        actual_can_frames=0,simulated_receipts_are_not_hardware_receipts=True)


def verify_runtime(output,manifest):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    report=dict(schema='pi05_p0_4b_offline_runtime_v1',passed=False,
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        output=str(output),actual_can_opened=False,actual_can_frames=0,hardware_control=False,
        autodl_used=False,new_inference_requests=0,physical_cold_start_qualified=False,
        physical_stop_or_return_qualified=False,actual_can_transport_integrated=False,error=None)
    try:
        with forbid_hardware_io() as attempts:
            stream=io.StringIO()
            suite=unittest.defaultTestLoader.loadTestsFromNames(
                ['test_runtime_lifecycle','test_persistent_gripper','test_controller','test_baseline'])
            tests=unittest.TextTestRunner(stream=stream,verbosity=2).run(suite)
            (output/'tests.log').write_text(stream.getvalue(),encoding='utf-8')
            report.update(tests_run=tests.testsRun,tests_passed=tests.testsRun-len(tests.errors)-len(tests.failures),
                          tests_log=str(output/'tests.log'))
            if not tests.wasSuccessful():raise ValueError('Runtime/regression tests failed; inspect preserved tests.log')
            from runtime_fixture import load_bundle,run_nominal
            bundle=load_bundle(manifest)
            nominal=run_nominal(output/'nominal',bundle)
            report['nominal']=nominal
            report['journal']=verify_journal(output/'nominal/runtime_events.jsonl')
            report['dispatch_audit']=audit_fake_dispatch(output/'nominal/runtime_events.jsonl',bundle['modules'],nominal)
            report['frozen_source_plan_sha256']=bundle['modules']['plan']['plan_sha256']
            report['hardware_io_attempts']=attempts
            report['passed']=bool(nominal['phase']=='STOPPED' and nominal['disabled_confirmed'] and
                nominal['return_completed'] and nominal['fault'] is None and nominal['record_error'] is None and not attempts)
    except Exception as exc:report['error']=repr(exc)
    package=Path(__file__).parent
    names=['runtime_services.py','runtime_fake.py','runtime_owner.py','runtime_core.py',
           'runtime_references.py','runtime_fixture.py','verify_runtime.py','test_runtime_lifecycle.py',
           'encode_only.py','persistent_gripper.py','main.py']
    report['source_sha256']={n:sha(package/n) for n in names}
    with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(report,f,ensure_ascii=False,indent=2,allow_nan=False)
    return report
