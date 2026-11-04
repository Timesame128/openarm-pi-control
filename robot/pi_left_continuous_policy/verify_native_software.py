"""P0.4b.2 软件验收；真实SDK配合I/O替身，禁止打开真实CAN。"""
import datetime
import io
import json
from pathlib import Path
import unittest

from encode_only import forbid_hardware_io
from execution_records import sha


def verify_native_software(*,manifest,output):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    report=dict(schema='pi05_p0_4b2_native_software_v1',passed=False,output=str(output),
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        actual_can_opened=False,control_frames_transmitted=0,hardware_control=False,
        live_enable_or_watchdog_tested=False,autodl_used=False,error=None)
    try:
        with forbid_hardware_io() as attempts:
            stream=io.StringIO();suite=unittest.defaultTestLoader.loadTestsFromNames([
                'test_native_can','test_runtime_lifecycle','test_persistent_gripper','test_controller','test_baseline'])
            result=unittest.TextTestRunner(stream=stream,verbosity=2).run(suite)
            (output/'tests.log').write_text(stream.getvalue(),encoding='utf-8')
            report.update(tests_run=result.testsRun,tests_passed=result.testsRun-len(result.errors)-len(result.failures))
            if not result.wasSuccessful():raise ValueError('Native adapter/regression test failure; tests.log preserved')
            from native_can import native_modules,restore_mit_params,packet_bytes
            modules=native_modules(manifest);root=modules['root'];package=Path(manifest).parent
            import openarm_can as oa
            motors=[oa.Motor(t,i+1,i+17) for i,t in enumerate(modules['execution_core'].TYPES)]
            corpora=[package/'runs/p0_4b_verified_20261028_v3/nominal/runtime_events.jsonl',
                     package/'runs/p0_5_final_20261027T151713Z_da3c73/historical_replay/encoded_vectors.jsonl']
            count=0;origins=[]
            for path in corpora:
                before=count
                with path.open() as f:
                    for line in f:
                        r=json.loads(line)
                        if 'packets' in r:packets=r['packets']
                        elif r.get('kind')=='dispatch_prepared':packets=r['data']['packets']
                        else:continue
                        for packet,motor in zip(packets,motors):
                            param=restore_mit_params(packet,motor,oa)
                            rebuilt=oa.CanPacketEncoder.create_mit_control_command(motor,param)
                            if packet_bytes(rebuilt)!=(packet['can_id'],bytes.fromhex(packet['payload_hex'])):
                                raise ValueError('SDK packet corpus mismatch')
                            count+=1
                origins.append(dict(path=str(path),sha256=sha(path),packets=count-before))
            if count!=9112 or attempts:raise ValueError('Unexpected corpus count or hardware constructor attempt')
            report.update(passed=True,packet_corpus_roundtrip_count=count,packet_corpus_difference_bytes=0,
                corpus_sources=origins,hardware_io_attempts=attempts,
                frozen_source_plan_sha256=modules['plan']['plan_sha256'],
                sdk_binary_sha256=sha(oa.openarm_can.__file__),
                native_adapter_bound_to_runtime_owner=True,
                real_readonly_preflight_still_required=True)
    except Exception as exc:report['error']=repr(exc)
    report['source_sha256']={n:sha(Path(__file__).parent/n) for n in ['native_can.py','native_watchdog.py',
        'can_preflight.py','runtime_owner.py','test_native_can.py','verify_native_software.py','main.py']}
    with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(report,f,ensure_ascii=False,indent=2,allow_nan=False)
    return report
