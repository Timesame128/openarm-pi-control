"""离线验收脚本：测试、历史回放与独立字节审计；不是硬件执行入口。

用 Ubuntu 原 CPU Python 运行。所有结果写入全新目录，旧证据不覆盖。
"""
import datetime
import hashlib
import io
import json
from pathlib import Path
import unittest
import uuid

import numpy as np


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify():
    p=Path(__file__).resolve().parent
    output=p/'runs'/('p0_5_final_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6])
    output.mkdir(parents=True,exist_ok=False)
    report=dict(schema='pi05_p0_5_offline_completion_v1',passed=False,
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),output=str(output),
        can_opened=False,frames_transmitted=0,hardware_control=False,autodl_used=False,
        new_inference_requests=0,physical_tracking_qualified=False,contact_qualified=False,
        cold_start_qualified=False,live_owner_watchdog_integrated=False,error=None)
    try:
        stream=io.StringIO()
        tests=unittest.defaultTestLoader.loadTestsFromNames(
            ['test_persistent_gripper','test_controller','test_baseline'])
        result=unittest.TextTestRunner(stream=stream,verbosity=2).run(tests)
        (output/'tests.log').write_text(stream.getvalue())
        report.update(tests_run=result.testsRun,tests_passed=result.testsRun-len(result.errors)-len(result.failures),
                      tests_log=str(output/'tests.log'))
        if not result.wasSuccessful():raise ValueError('Offline test suite failed; inspect preserved tests.log')
        import test_persistent_gripper
        report['synthetic_fixture']=test_persistent_gripper.PersistentCases.full_stroke_fixture_metrics
        from controller_replay import replay_controller
        third=json.loads((p/'evidence/step_03_final.json').read_text())
        metadata=json.loads(Path(third['replay_summary']).read_text())
        historical=output/'historical_replay'
        summary=replay_controller(manifest=p/'baseline_manifest.json',
            ingress_trace=metadata['ingress_trace'],feedback_log=metadata['feedback_log'],
            geometry=metadata['geometry'],
            calibration=p.parent/'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json',
            output=historical,persistent_gripper=True)
        report['historical_summary']=str(historical/'summary.json')
        if not summary['passed']:raise ValueError('Counterfactual historical encoding failed: '+str(summary['error']))
        new=[json.loads(x) for x in (historical/'encoded_vectors.jsonl').read_text().splitlines()]
        fourth=json.loads((p/'evidence/step_04_offline_final.json').read_text())
        old=[json.loads(x) for x in Path(fourth['encoded_trace']).read_text().splitlines()]
        if len(new)!=len(old):raise ValueError('Historical audit lengths differ')
        unchanged=sum(a['timestamp_ns']==b['timestamp_ns'] and
            [x['payload_hex'] for x in a['packets'][:7]]==[x['payload_hex'] for x in b['packets'][:7]]
            for a,b in zip(new,old))
        if unchanged!=len(new):raise ValueError('Gripper changed an arm command')
        # 从已有反馈文件只取同一可用时刻的行。不会把新参考写回旧测量值。
        stamps={r['timestamp_ns'] for r in new};feedback={}
        with Path(metadata['feedback_log']).open() as f:
            for line in f:
                row=json.loads(line)
                if row['timestamp_ns'] in stamps:feedback[row['timestamp_ns']]=row['feedback']
                if row['timestamp_ns']>new[-1]['timestamp_ns']:break
        import openarm_can as oa
        from execution_core import TYPES
        maximum=0.;count=0
        for row in new:
            state=feedback[row['timestamp_ns']]
            for i,packet in enumerate(row['packets']):
                b=bytes.fromhex(packet['payload_hex']);limit=oa.Motor.get_limit_param(TYPES[i])
                # MIT 布局独立解码，不调用冻结 guard.decode 或其审计字段计算。
                q=((b[0]<<8)|b[1])*2*limit.pMax/65535-limit.pMax
                v=((b[2]<<4)|(b[3]>>4))*2*limit.vMax/4095-limit.vMax
                kp=(((b[3]&15)<<8)|b[4])*500/4095
                kd=((b[5]<<4)|(b[6]>>4))*5/4095
                ff=(((b[6]&15)<<8)|b[7])*2*limit.tMax/4095-limit.tMax
                nominal=kp*(q-state['qpos_rad'][i])+kd*(v-state['qvel_rad_s'][i])+ff
                maximum=max(maximum,abs(nominal-packet['nominal_nm']))
                if abs(nominal)>row['command_budget_nm'][i]+1e-9:raise ValueError('Independent budget violation')
                if abs(q-packet['decoded_position_rad'])>1e-10:raise ValueError('Independent position mismatch')
                count+=1
        if maximum>1e-9:raise ValueError('Independent nominal torque mismatch')
        grip=new[-1]['persistent_gripper']
        report.update(passed=True,offline_persistent_gripper_connected=True,
            controller_vectors=len(new),independent_sdk_packets=count,
            independent_nominal_decode_max_error_nm=maximum,unchanged_seven_arm_vectors=unchanged,
            historical_gripper=grip,historical_gripper_endpoint_complete=grip['endpoint_complete'],
            historical_peak_motor8_nominal_nm=summary['peak_decoded_nominal_nm'][7],
            hardware_io_attempts=summary['hardware_io_attempts'],
            historical_input_trace_sha256=summary['input_trace_sha256'],
            historical_feedback_sha256=summary['feedback_log_sha256'],
            source_plan_sha256=summary['source_plan_sha256'],
            tests_scope='18 persistent gripper +16 controller +7 baseline, all offline',
            scope='Empty-endpoint intent state and encode-only integration, not new hardware execution or grasp',
            contact_branch='Explicit contact mode rejected; separate supervisor and qualification still required',
            next_step='P0.6 offline unified records; then P0.4b/c and P1 before P2; keep AutoDL off')
    except Exception as exc:report['error']=repr(exc)
    report['source_sha256']={n:digest(p/n) for n in ['persistent_gripper.py','encode_only.py',
        'control_clock.py','controller_replay.py','main.py','test_persistent_gripper.py','verify_p0_5.py']}
    with (output/'completion.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report,allow_nan=False))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(verify())
