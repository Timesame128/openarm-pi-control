"""One full repaired fake lifecycle, no rerun of the historical test suite."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json
from pathlib import Path
from encode_only import forbid_hardware_io
from active_runtime import run_active_runtime
from audit_active_runtime import audit
from observations import sha256


def verify(preparation,output):
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    with forbid_hardware_io() as attempts:
        result=run_active_runtime(preparation=preparation,output=out/'fake_runtime',authorization=None)
        checked=audit(preparation,out/'fake_runtime',out/'independent_audit')
        report=dict(passed=bool(result['passed'] and checked['passed']),
            scope='repaired whole lifecycle with synthetic images/model/response only',
            fake_runtime_passed=result['passed'],independent_audit_passed=checked['passed'],
            runtime_error=result['error'],owner_fault=result['owner']['fault'],
            returned=result['owner']['return_completed'],fake_disabled=result['owner']['disabled_confirmed'],
            frames_transmitted_to_hardware=result['actual_can_frames'],
            synthetic_responses=result['pipeline']['responses'],
            synthetic_decoded_packets=checked.get('independent_decoded_packets'),
            real_hardware_motion_verified=False,new_inference_requests=0,
            camera_opened=False,can_opened=False,hardware_io_attempts=attempts,
            runtime_summary_sha256=sha256(out/'fake_runtime/summary.json'),
            audit_summary_sha256=sha256(out/'independent_audit/summary.json'),source_sha256=sha256(__file__))
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--preparation',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();verify(a.preparation,a.output)
