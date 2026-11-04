"""Recheck saved scene and feedback on CPU. No robot access or frame generation."""
import argparse
import json
from pathlib import Path

import numpy as np

from scene import continuous_margin_certificate,make_geometry


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path)
    p.add_argument('--plan-run',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    g=make_geometry(a.root,a.plan_run/'geometry',a.plan_run/'assembly')
    from offline_adapter import Limits
    plan=json.loads((a.plan_run/'selected_initialization.json').read_text())
    with np.load(a.plan_run/'initialization_trajectory.npz',allow_pickle=False) as z:positions=z['positions']
    certificate=continuous_margin_certificate(positions,plan['minimum_clearances'],Limits(),
        g.maximum_point_lever_arm(),g.right_margin_m,g.registration_z_padding_m)
    start,goal=positions[0],positions[-1]
    review=dict(continuous_reference_collision=certificate,hardware_control=False,actions_executed=0,
        execution_eligible=False,physical_validation_complete=False,plan_run=str(a.plan_run),
        scene= g.geometry_report(g.calibration.arm_q(start),start[7],Limits()),
        candidate=plan['candidate'],pilot_attempts=[])
    for version in ('v4','v5'):
        directory=a.root/f'pi_left_runtime_20261021_{version}'/'pilot_hardware_20261021'
        summary=json.loads((directory/'summary.json').read_text())
        rows=[json.loads(s) for s in (directory/'feedback_and_commands.jsonl').read_text().splitlines()]
        q=np.array([r['feedback']['qpos_rad'] for r in rows]);tau=np.array([r['feedback']['qtorque_nm'] for r in rows])
        review['pilot_attempts'].append(dict(version=version,summary=summary,cycles=len(rows),
            maximum_feedback_torque_abs_nm=np.max(np.abs(tau),axis=0).tolist(),
            maximum_absolute_command_tracking_error_deg=np.rad2deg(np.max(np.abs(q-np.array([r['desired'] for r in rows])),axis=0)).tolist(),
            observed_arm_position_span_deg=np.rad2deg(np.ptp(q[:,:7],axis=0)).tolist(),
            physical_torque_between_samples_certified=False))
    for name,value in [('review.json',review),('render_input.json',dict(
        geometry=str(a.plan_run/'geometry/geometry.urdf'),assembly=str(a.plan_run/'assembly/assembly.urdf'),
        task_from_base=g.task_from_base.tolist(),start_model_q=g.calibration.arm_q(start).tolist(),
        goal_model_q=g.calibration.arm_q(goal).tolist(),gripper_rad=float(start[7]),
        body_from_left=g.body_from_left.tolist(),right_boundary_left_y=g.right_boundary_left_y))]:
        with (a.output/name).open('x') as f:json.dump(value,f,indent=2,allow_nan=False)
    print(json.dumps(review),flush=True)
    return 0 if certificate['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
