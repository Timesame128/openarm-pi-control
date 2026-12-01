"""Synthetic CPU integration fixtures, explicitly not live observation or motion."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from proposal_gate import ProposalConsumer


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path)
    p.add_argument('--plan-run',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    consumer=ProposalConsumer(a.root,a.plan_run);g=consumer.geometry
    with np.load(a.plan_run/'initialization_trajectory.npz',allow_pickle=False) as z:path=z['positions']
    rng=np.random.default_rng(55);lever=g.maximum_point_lever_arm();worst_ratio=0.
    for _ in range(40):
        index=int(rng.integers(0,len(path)-1));raw1=path[index].copy();raw2=path[index+1].copy()
        # Exercise the shared physical gripper motor and both finger chains too.
        raw1[7]=rng.uniform(g.gripper.closed+.01,g.gripper.open-.01)
        raw2[7]=np.clip(raw1[7]+rng.uniform(-.005,.005),g.gripper.closed,g.gripper.open)
        g.set_q(g.calibration.arm_q(raw1),raw1[7]);before=[g._vertices(i).copy() for i,_ in g.geoms]
        g.set_q(g.calibration.arm_q(raw2),raw2[7]);after=[g._vertices(i).copy() for i,_ in g.geoms]
        measured=max(float(np.linalg.norm(y-x,axis=1).max()) for x,y in zip(before,after))
        bound=lever*float(np.abs(raw2-raw1).sum())
        if measured>bound+1e-9:raise ValueError('Geometry point-motion bound regression')
        if bound:worst_ratio=max(worst_ratio,measured/bound)
    # A zero LIBERO action at the candidate exercises the complete, accepted IK
    # branch. Its timestamp is a test fixture, never a replay of real sensors.
    np.savez(a.output/'request_1.npz',raw_motor_rad=path[-1])
    np.save(a.output/'actions_1.npy',np.zeros((10,7)),allow_pickle=False)
    stamp=time.time_ns();receipt=dict(sequence=1,observation_ns=stamp,received_ns=stamp)
    result=consumer.consume(a.output,receipt)
    if not result['offline_checks_passed'] or result['execution_eligible']:
        raise ValueError('Synthetic valid planning must pass geometry but stay blocked')
    report=dict(passed=True,source='synthetic CPU fixtures, not camera data or hardware feedback',
                point_motion_samples=40,largest_measured_to_bound_ratio=worst_ratio,
                candidate_zero_action_proposal=result,hardware_control=False,actions_executed=0)
    with (a.output/'summary.json').open('x') as f:json.dump(report,f,indent=2)
    print(json.dumps(report),flush=True)


if __name__=='__main__':main()
