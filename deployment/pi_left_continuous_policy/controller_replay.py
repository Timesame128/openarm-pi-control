"""P0.4 因果调度→冻结控制组件→真实SDK字节；仅反事实编码，不发CAN。"""
from bisect import bisect_right
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

from cartesian_reference import ContinuousReference,Registration
from control_clock import reserve_policy_headroom,schedule_reference,sample_reference,warm_reference_seed
from encode_only import forbid_hardware_io,frozen_components,EncodeOnlyOwner


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def replay_controller(*, manifest, ingress_trace, feedback_log, geometry, calibration, output,
                      persistent_gripper=False):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    summary=dict(passed=False,scope='causal_counterfactual_warm_handoff_sdk_encode_only',
        frames_transmitted=0,can_opened=False,hardware_control=False,execution_eligible=False,
        new_inference_requests=0,autodl_used=False,controller_vectors=0,
        selected_arm_motor_ids=list(range(1,8)),motor8_control_integrated=bool(persistent_gripper),
        cold_start_or_current_pose_qualified=False,physical_tracking_qualified=False,
        collision_qualified=False,physical_dynamics_validated=False,error=None)
    try:
        with forbid_hardware_io() as io_attempts:
            modules=frozen_components(manifest);root=modules['root'];plan=modules['plan']
            sys.path.insert(0,str(root/'pi_left_adapter_20261019'))
            from adapter import LeftArmModel
            profile=json.loads(Path(calibration).read_text())
            registration=Registration(profile['policy_from_arm_base_matrix'],profile['openarm_tcp_to_policy_eef_matrix'],
                                       profile['motor_sign'],profile['motor_offset_rad'])
            model=LeftArmModel(Path(geometry).read_text())
            g=SimpleNamespace(calibration=SimpleNamespace(arm_q=lambda raw:registration.model_q(np.asarray(raw)[:7])))
            dynamics=modules['deployment_geometry'].Dynamics(root,g)
            events=[json.loads(line) for line in Path(ingress_trace).read_text().splitlines()]
            ticks=[e for e in events if e['kind'] in ('hold','action_shadow')]
            if not ticks:raise ValueError('No buffered reference events')
            rows=[];previous=-1
            with Path(feedback_log).open() as f:
                for line in f:
                    row=json.loads(line);t=row['timestamp_ns']
                    if t<previous:raise ValueError('Archived controller clock went backwards')
                    previous=t
                    if t>ticks[-1]['tick_ns']+100_000_000:break
                    if t>=ticks[0]['tick_ns']-200_000_000:rows.append(row)
            available=[r['timestamp_ns'] for r in rows]
            def available_row(now):
                index=bisect_right(available,now)-1
                if index<0:raise ValueError('Feedback not yet available')
                return rows[index]
            seed_row=available_row(ticks[0]['tick_ns']);seed=seed_row['feedback']
            # warm接续必须继承正在保持的参考。实测位置包含承载/摩擦误差，
            # 不能替代旧目标，再同时原样继承旧wire，否则等于偷偷改了参考锚点。
            reference=ContinuousReference(model,registration,warm_reference_seed(seed_row),session=ticks[0]['session'],
                joint2_reference_origin=plan['joint2_reference_anchor_raw'])
            summary.update(reference_seed='historical_held_reference_not_instantaneous_measurement',
                initial_reference_raw=seed_row['desired'],initial_measured_raw=seed['qpos_rad'])
            segments=[];suppressed=[]
            for event in ticks:
                duration=round(reference.config.nominal_period_s*1e9)
                effective,reason=reserve_policy_headroom(event,duration,600_000_000)
                proposal=reference.step(effective,available_row(event['tick_ns'])['feedback'],event['tick_ns'])
                if reason:suppressed.append(dict(sequence=event['sequence'],row=event['row'],reason=reason))
                segments.append(schedule_reference(proposal,event['tick_ns'],reason))
            with (output/'causal_segments.jsonl').open('x') as f:
                for segment in segments:f.write(json.dumps(segment,allow_nan=False)+'\n')
            publications=[s['published_ns'] for s in segments]
            control_rows=[r for r in rows if publications[0]<=r['timestamp_ns']<=segments[-1]['end_ns']]
            if not control_rows:raise ValueError('No historical controller samples')
            owner=None;previous_codes=None;maximum_step=np.zeros(8);changed=np.zeros(8,int)
            peaks=np.zeros(8);first_match=None;peak_age=0.;max_cycle=0.;quantum=None
            with (output/'encoded_vectors.jsonl').open('x') as f:
                for row in control_rows:
                    now=row['timestamp_ns'];index=bisect_right(publications,now)-1
                    sample=sample_reference(segments[index],now)
                    if owner is None:
                        owner=EncodeOnlyOwner(modules,model,row,sample['q'],dynamics,
                                              persistent_gripper=persistent_gripper)
                    encoded=owner.encode(sample,row)
                    codes=np.array([p['position_code'] for p in encoded['packets']])
                    if previous_codes is not None:
                        delta=np.abs(codes-previous_codes)
                        maximum_step=np.maximum(maximum_step,delta)
                        changed+=delta>0
                    else:
                        original=np.array(row['nominal_nm'][:7])
                        actual=np.array([p['nominal_nm'] for p in encoded['packets'][:7]])
                        first_match=float(np.max(np.abs(original-actual)))
                    previous_codes=codes
                    nominal=np.abs([p['nominal_nm'] for p in encoded['packets']]);peaks=np.maximum(peaks,nominal)
                    peak_age=max(peak_age,(now-row['feedback']['timestamp_ns'])/1e6)
                    if summary['controller_vectors']:
                        max_cycle=max(max_cycle,(now-last_time)/1e6)
                    last_time=now
                    f.write(json.dumps(encoded,allow_nan=False)+'\n')
                    summary['controller_vectors']+=1
            quantum=[2*modules['execution_core'].oa.Motor.get_limit_param(t).pMax/65535 for t in modules['execution_core'].TYPES]
            summary.update(passed=owner is not None and not io_attempts and first_match<=1e-9,
                reference_segments=len(segments),input_policy_rows=sum(e['kind']=='action_shadow' for e in ticks),
                suppressed_policy_rows=suppressed,forward_segment_policy_headroom_ns=50_000_000,
                clock_rule='reference published at t; interpolate only t to t+50ms; never use future publication',
                actuator_profile=plan['actuator_profile'],command_budget_nm=owner.guard.budget.tolist(),
                feedback_stop_nm=owner.guard.feedback_stop.tolist(),
                original_model_load_ceiling_nm=modules['execution_core'].BUDGET.tolist(),
                peak_decoded_nominal_nm=peaks.tolist(),first_arm_vector_nominal_difference_from_archive_nm=first_match,
                maximum_feedback_age_at_encode_ms=peak_age,maximum_historical_control_interval_ms=max_cycle,
                sdk_position_quantum_rad=quantum,maximum_adjacent_position_code_step=maximum_step.astype(int).tolist(),
                changed_position_codes_per_axis=changed.tolist(),sdk_clipped_candidates=owner.guard.limited,
                hardware_io_attempts=io_attempts,
                frozen_control_source=str(modules['source']),source_plan_sha256=plan['plan_sha256'],
                input_trace_sha256=digest(ingress_trace),feedback_log_sha256=digest(feedback_log),
                geometry_sha256=digest(geometry),calibration_sha256=digest(calibration),
                inertial_model_sha256=digest(root/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml'),
                initialization_scope='warm archived wire/ff support; direction caches not reconstructed; no cold enable')
            if owner.gripper:
                summary.update(gripper_at_end=dict(owner.gripper.last),
                    gripper_reference_semantics='bounded local endpoint transaction; repeated rows do not renew',
                    historical_endpoint_motion_qualified=False,contact_qualified=False)
    except Exception as exc:
        summary['error']=repr(exc)
        if 'owner' in locals() and owner is not None and owner.gripper is not None:
            summary['gripper_at_stop']=dict(owner.gripper.last)
            summary['counterfactual_feedback_does_not_follow_new_reference']=True
    with (output/'summary.json').open('x') as f:json.dump(summary,f,indent=2,allow_nan=False)
    return summary
