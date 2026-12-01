"""Focused task configuration tests and the existing fake active runtime."""
import io,json,unittest
from unittest.mock import patch
from pathlib import Path
from encode_only import forbid_hardware_io
from active_runtime import run_active_runtime,load_preparation
from audit_active_runtime import audit
from verify_runtime import audit_fake_dispatch
from execution_journal import verify_journal


def input_fault_fixture(preparation,output):
    import active_runtime
    p,bundle=load_preparation(preparation);original=active_runtime.AsyncWorker
    def worker(command,path):return original(list(command)+['--fail-after','3'],path)
    with patch.object(active_runtime,'AsyncWorker',worker):
        r=run_active_runtime(preparation=preparation,output=output)
    owner=r['owner'];path=Path(output)/'runtime_events.jsonl'
    assert r['input_error'] and not r['error'] and not owner['fault']
    assert owner['return_completed'] and owner['disabled_confirmed'] and r['actual_can_frames']==0
    events=[json.loads(s) for s in path.read_text().splitlines()]
    returning=[e['data'] for e in events if e['kind']=='dispatch_prepared' and e['data']['phase'] in ('BRAKING','RETURNING','RETURN_HOLD')]
    assert returning and all(d['sample']['source_kind']=='hold' for d in returning)
    packets=audit_fake_dispatch(path,bundle['modules'],owner)
    return dict(passed=True,input_error=r['input_error'],returned=True,disabled=True,
        owner_journal=verify_journal(path),packets=packets,return_vectors=len(returning),actual_can_frames=0)


def verify_task_runtime(preparation,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,hardware_control=False,actual_can_frames=0,error=None)
    with forbid_hardware_io() as attempts:
        try:
            p,_=load_preparation(preparation)
            if p.get('execution_kind')!='task':raise ValueError('Task verification requires task preparation')
            names=['test_task_configuration.TaskCases']
            stream=io.StringIO();tests=unittest.TextTestRunner(stream=stream,verbosity=2).run(unittest.defaultTestLoader.loadTestsFromNames(names))
            (output/'tests.log').write_text(stream.getvalue())
            result.update(tests_run=tests.testsRun,failures=len(tests.failures),errors=len(tests.errors))
            if not tests.wasSuccessful():raise ValueError('Task configuration integration tests failed')
            r=run_active_runtime(preparation=preparation,output=output/'active_fixture')
            result['active_fixture']=r
            a=audit(preparation,output/'active_fixture',output/'audit')
            result['independent_audit']=a
            if r['passed'] and a['passed']:
                result['input_fault_fixture']=input_fault_fixture(preparation,output/'input_fault_fixture')
            result['passed']=bool(r['passed'] and a['passed'] and result.get('input_fault_fixture',{}).get('passed'))
        except Exception as exc:result['error']=repr(exc)
        result['hardware_io_attempts']=attempts
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    return result
