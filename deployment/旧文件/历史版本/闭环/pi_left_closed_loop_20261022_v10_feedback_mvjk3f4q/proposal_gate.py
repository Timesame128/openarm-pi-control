"""CPU proposal consumer. No hardware APIs; never authorizes motor output.

Retains original sensor timestamps through transport, IK and collision planning.
Even a numerically valid proposal stays blocked until multi-axis commissioning.
"""
import hashlib
import json
from pathlib import Path
import time

import numpy as np


def source_fingerprint(plan_run):
    run=Path(plan_run)
    return {name:hashlib.sha256((run/name).read_bytes()).hexdigest()
            for name in ('selected_initialization.json','combined_scene.xml')}


def decision_barriers(receipt,now_ns,offline_passed,physical_validated=False):
    from offline_adapter import check_freshness
    timing=check_freshness(receipt['observation_ns'],receipt['received_ns'],now_ns)
    barriers=[]
    if not timing['passed']:barriers.append(timing['reason'])
    if not offline_passed:barriers.append('whole_chunk_not_qualified')
    if not physical_validated:barriers.append('multi_joint_hardware_not_qualified')
    # This consumer has no executable hardware dispatch by design.
    barriers.append('shadow_only_no_hardware_dispatch')
    return dict(freshness=timing,barriers=barriers,execution_eligible=False,
                hardware_control=False,actions_executed=0)


class ProposalConsumer:
    def __init__(self,root,plan_run):
        from scene import make_geometry
        self.geometry=make_geometry(root,Path(plan_run)/'geometry',Path(plan_run)/'assembly')
        from fast_scene import FastSceneGeometry
        self.geometry=FastSceneGeometry(self.geometry)
        from fast_kinematics import KinematicModel
        self.geometry.model=KinematicModel(self.geometry.model)
        from offline_adapter import Limits
        self.limits=Limits(arm_speed_rad_s=np.deg2rad(.25),arm_acceleration_rad_s2=np.deg2rad(.25))
        self.source=source_fingerprint(plan_run)
        for name in ('fast_kinematics.py','fast_planning.py','fast_scene.py','proposal_gate.py'):
            self.source['planner_'+name]=hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()

    def consume(self,run,receipt):
        from offline_adapter import check_freshness
        from fast_planning import plan_chunk
        sequence=receipt['sequence'];directory=Path(run)
        entry_ns=time.time_ns()
        entry=check_freshness(receipt['observation_ns'],receipt['received_ns'],entry_ns)
        result=dict(sequence=sequence,source_sha256=self.source,entry_freshness=entry,
                    offline_checks_passed=False,rejection_reason=None,physical_validation_complete=False)
        if entry['passed']:
            with np.load(directory/f'request_{sequence}.npz',allow_pickle=False) as z:raw=z['raw_motor_rad']
            actions=np.load(directory/f'actions_{sequence}.npy',allow_pickle=False)
            plan=plan_chunk(self.geometry,raw,actions,self.limits,action_scale=1.)
            result.update(offline_checks_passed=plan['offline_checks_passed'],rejection_reason=plan['rejection_reason'])
            # Original arrays/waypoints remain on Ubuntu, not in aggregate logs.
            output=directory/f'proposal_{sequence}.json'
            with output.open('x') as stream:json.dump(plan,stream,allow_nan=False)
        else:result['rejection_reason']=entry['reason']
        done_ns=time.time_ns()
        result.update(planning_ms=(done_ns-entry_ns)/1e6,
                      **decision_barriers(receipt,done_ns,result['offline_checks_passed']))
        return result
