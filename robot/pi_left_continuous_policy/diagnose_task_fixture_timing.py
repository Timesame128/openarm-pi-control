"""Profile fake-device task step cost using saved task preparation."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json,gc,time
from pathlib import Path
from unittest.mock import patch
from encode_only import forbid_hardware_io
from active_runtime import run_active_runtime
from runtime_owner import RuntimeOwner
from audit_active_runtime import audit


def main():
    p=argparse.ArgumentParser();p.add_argument('--preparation',required=True);p.add_argument('--output',required=True);p.add_argument('--disable-gc',action='store_true')
    a=p.parse_args();out=Path(a.output);out.mkdir(exist_ok=False);original=RuntimeOwner.step
    timings=[];gc_pauses=[];gc_start=[None];phase=['setup']
    def on_gc(action,info):
        if action=='start':gc_start[0]=time.monotonic_ns()
        elif gc_start[0] is not None:gc_pauses.append(dict(phase=phase[0],generation=info['generation'],duration_ms=(time.monotonic_ns()-gc_start[0])/1e6))
    def step(owner,*args,**kw):
        phase[0]=owner.phase
        try:return original(owner,*args,**kw)
        finally:
            timings.append(dict(phase=owner.phase,fault=owner.fault,age_s=(owner.clock.wall_ns()-owner.core.start_ns)/1e9 if owner.core else None))
    was_enabled=gc.isenabled();gc.collect();gc.callbacks.append(on_gc)
    if a.disable_gc:gc.disable()
    try:
        with forbid_hardware_io() as attempts,patch.object(RuntimeOwner,'step',step):
            r=run_active_runtime(preparation=a.preparation,output=out/'active_fixture')
            v=audit(a.preparation,out/'active_fixture',out/'audit')
            result=dict(passed=r['passed'] and v['passed'],runtime_error=r['error'],input_error=r['input_error'],
                audit_error=v.get('error'),returned=r['owner']['return_completed'],disabled=r['owner']['disabled_confirmed'],
                responses=r.get('pipeline',{}).get('responses'),hardware_io_attempts=attempts,gc_disabled=a.disable_gc,gc_pauses=gc_pauses)
    finally:
        gc.callbacks.remove(on_gc)
        if was_enabled:gc.enable()
    (out/'step_phases.json').write_text(json.dumps(timings));(out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':main()
