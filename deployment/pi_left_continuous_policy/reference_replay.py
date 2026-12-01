"""P0.3 用当时已可用的真实反馈作反事实参考回放；无模型推理或电机 API。"""
from bisect import bisect_right
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from cartesian_reference import ContinuousReference, Registration, ReferenceConfig


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def replay_reference(*, manifest, ingress_trace, feedback_log, geometry, calibration, output):
    m=json.loads(Path(manifest).read_text())
    root=Path(m['robot_root'])
    sys.path.insert(0,str(root/'pi_left_adapter_20261019'))
    from adapter import LeftArmModel, libero_delta_target
    profile=json.loads(Path(calibration).read_text())
    registration=Registration(profile['policy_from_arm_base_matrix'],
        profile['openarm_tcp_to_policy_eef_matrix'],profile['motor_sign'],profile['motor_offset_rad'])
    model=LeftArmModel(Path(geometry).read_text())
    events=[json.loads(line) for line in Path(ingress_trace).read_text().splitlines()]
    ticks=[e for e in events if e['kind'] in ('hold','action_shadow')]
    if not ticks:raise ValueError('Missing buffer tick stream')
    if any(b['tick_ns']<=a['tick_ns'] for a,b in zip(ticks,ticks[1:])):
        raise ValueError('Buffer clock went backwards or repeated')
    rows=[]
    with Path(feedback_log).open() as f:
        previous=-1
        for line in f:
            row=json.loads(line);available=row['timestamp_ns']
            if available<previous:raise ValueError('Archived availability clock went backwards')
            previous=available
            if available>ticks[-1]['tick_ns']:break
            if available>=ticks[0]['tick_ns']-200_000_000:rows.append(row)
    available_times=[r['timestamp_ns'] for r in rows]
    if not rows:raise ValueError('No archived feedback available for these ticks')
    def feedback_at(t):
        index=bisect_right(available_times,t)-1
        if index<0:raise ValueError('No feedback existed at the requested time')
        return rows[index]
    first=feedback_at(ticks[0]['tick_ns'])['feedback']
    plan=json.loads((root/m['accepted_control']['plan']).read_text())
    engine=ContinuousReference(model,registration,first['qpos_rad'],session=ticks[0]['session'],
        joint2_reference_origin=plan['joint2_reference_anchor_raw'])
    # 用原 URDF FK 的数值差分独立核对 raw 角度 Jacobian（包含符号映射）。
    raw=np.array(first['qpos_rad'][:7]);q=registration.model_q(raw)
    _,analytic=model.fk_jacobian(q);analytic=analytic*registration.sign[None,:]
    numerical=np.zeros((6,7));epsilon=1e-7
    for j in range(7):
        plus=raw.copy();minus=raw.copy();plus[j]+=epsilon;minus[j]-=epsilon
        a=model.fk(registration.model_q(plus));b=model.fk(registration.model_q(minus))
        numerical[:3,j]=(a[:3,3]-b[:3,3])/(2*epsilon)
        numerical[3:,j]=Rotation.from_matrix(a[:3,:3]@b[:3,:3].T).as_rotvec()/(2*epsilon)
    jacobian_error=float(np.max(np.abs(analytic-numerical)))
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    summary=dict(passed=False,scope='counterfactual_kinematic_reference_replay_not_new_closed_loop',
        feedback_source='original hardware log, chosen by record availability <= tick',
        feedback_log=str(feedback_log),ingress_trace=str(ingress_trace),geometry=str(geometry),
        geometry_sha256=digest(geometry),calibration_sha256=digest(calibration),
        input_trace_sha256=digest(ingress_trace),feedback_log_sha256=digest(feedback_log),
        profile=engine.profile(),joint2_reference_anchor_raw=plan['joint2_reference_anchor_raw'],
        reference_steps=0,policy_rows=0,limited_policy_rows=0,max_feedback_age_ms=0.,
        max_reference_speed_deg_s=0.,max_reference_acceleration_deg_s2=0.,
        native_target_mapping_max_abs_error=0.,raw_jacobian_max_abs_error=jacobian_error,
        error=None,hardware_control=False,execution_eligible=False,actions_executed=0,
        new_inference_requests=0,can_opened=False,collision_or_load_qualified=False,
        real_tracking_qualified=False,gripper_actuator_integrated=False,
        frame_provenance='Existing nominal registration; no new external TCP/hand-eye accuracy claim')
    policy_results=[]
    try:
        if jacobian_error>1e-6:raise ValueError('Raw kinematic Jacobian disagrees with finite difference')
        with (output/'reference_trace.jsonl').open('x') as f:
            for event in ticks:
                row=feedback_at(event['tick_ns']);feedback=row['feedback']
                result=engine.step(event,feedback,event['tick_ns'])
                result['feedback_available_ns']=row['timestamp_ns']
                if event['kind']=='action_shadow':
                    pose=model.fk(registration.model_q(np.array(feedback['qpos_rad'][:7])))
                    current=registration.world_from_base@pose@registration.tcp_to_eef
                    expected=libero_delta_target(current,event['original_action'],attenuation=1.)
                    error=float(np.max(np.abs(expected-np.array(result['world_eef_target']))))
                    summary['native_target_mapping_max_abs_error']=max(summary['native_target_mapping_max_abs_error'],error)
                    if error>1e-10:raise ValueError('Native target differs from audited LIBERO delta convention')
                    policy_results.append(result)
                    summary['policy_rows']+=1
                    summary['limited_policy_rows']+=int(result['reference_limited'])
                f.write(json.dumps(result,allow_nan=False)+'\n')
                summary['reference_steps']+=1
                summary['max_feedback_age_ms']=max(summary['max_feedback_age_ms'],result['feedback_age_ns']/1e6)
                summary['max_reference_speed_deg_s']=max(summary['max_reference_speed_deg_s'],
                    float(np.rad2deg(np.max(np.abs(result['reference_velocity_raw'])))))
                summary['max_reference_acceleration_deg_s2']=max(summary['max_reference_acceleration_deg_s2'],
                    float(np.rad2deg(np.max(np.abs(result['reference_acceleration_raw'])))))
        if policy_results:
            summary['native_target_position_residual_range_m']=[min(r['reference_target_position_residual_m'] for r in policy_results),max(r['reference_target_position_residual_m'] for r in policy_results)]
            summary['native_target_rotation_residual_range_rad']=[min(r['reference_target_rotation_residual_rad'] for r in policy_results),max(r['reference_target_rotation_residual_rad'] for r in policy_results)]
        summary['passed']=summary['reference_steps']==len(ticks) and summary['policy_rows']>0
    except Exception as exc:summary['error']=repr(exc)
    with (output/'summary.json').open('x') as f:json.dump(summary,f,indent=2,allow_nan=False)
    return summary
