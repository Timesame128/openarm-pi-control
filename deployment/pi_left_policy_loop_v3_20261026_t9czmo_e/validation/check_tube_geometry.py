"""Compare the new tube lower bounds against dense exact scene samples."""
import argparse,json,sys
from pathlib import Path
import numpy as np


def check(root,runtime,output):
    sys.path[:0]=[str(runtime),str(root),str(root/'pi_left_offline_adapter_20261021_v2')]
    from deployment_geometry import geometry,reviewed_path
    from endpoint_tube import certificate,FIELDS
    p=json.loads((runtime/'preparation/plan.json').read_text());g=geometry(root,p['source_plan_run']);anchor=np.asarray(p['staged_targets'][-1])
    rng=np.random.default_rng(42);cases=[]
    for index in range(6):
        goal=anchor.copy();goal[:7]+=rng.uniform(-.0003,.0003,7);goal[7]=p['gripper_execution']['closed_rad'] if index%2==0 else p['gripper_execution']['open_rad']
        path,limits=reviewed_path([anchor,goal],90.,gripper_execution=p['gripper_execution'])
        proof=certificate(g,path,p['endpoint_tube'],p['gripper_execution'],limits)
        if proof is None:raise ValueError('Small geometry fixture unexpectedly outside tube')
        minima={k:float('inf') for k in FIELDS}
        for q in path['positions'][np.unique(np.linspace(0,len(path['positions'])-1,101,dtype=int))]:
            report=g.collision(g.calibration.arm_q(q),q[7],limits)
            if not report['passed']:raise ValueError('Dense sample collision inside certified tube')
            values=dict(self_distance_m=report['self_minimum_distance_m'],pedestal_distance_m=report['pedestal_minimum_distance_m'],table_height_m=report['table_minimum_height_m'],right_reserved_distance_m=report['right_reserved_halfspace_clearance_m'])
            for k in FIELDS:minima[k]=min(minima[k],values[k])
        if not all(proof['continuous_lower_bounds_m'][k]<=minima[k]+1e-10 for k in FIELDS):raise ValueError('Tube bound was not conservative')
        cases.append(dict(passed=True,lower_bounds=proof['continuous_lower_bounds_m'],sampled_minima=minima))
    result=dict(passed=True,hardware_control=False,can_opened=False,model_inference=False,cases=cases)
    output.mkdir(exist_ok=False);(output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    print(json.dumps(check(a.root,a.runtime,a.output)),flush=True)
