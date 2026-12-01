"""P1c software qualification: real wall clock, fake cameras/plant/model only."""
import io,json,unittest
from pathlib import Path
from encode_only import forbid_hardware_io
from active_runtime import run_active_runtime


def verify_active_runtime(preparation,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,hardware_control=False,actual_can_frames=0,error=None)
    with forbid_hardware_io() as attempts:
        try:
            log=io.StringIO();suite=unittest.defaultTestLoader.loadTestsFromNames(['test_cartesian_reference','test_p1_reference','test_active_policy','test_scoped_runtime','test_runtime_lifecycle',
                'test_persistent_gripper','test_controller','test_native_can','test_ingress','test_camera_source','test_baseline'])
            tests=unittest.TextTestRunner(stream=log,verbosity=2).run(suite);(output/'tests.log').write_text(log.getvalue())
            result.update(tests_run=tests.testsRun,failures=len(tests.failures),errors=len(tests.errors))
            if not tests.wasSuccessful():raise ValueError('Active pipeline regression failed')
            result['active_fixture']=run_active_runtime(preparation=preparation,output=output/'active_fixture')
            result['passed']=result['active_fixture']['passed']
        except Exception as exc:result['error']=repr(exc)
        result['hardware_io_attempts']=attempts
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False));return result
