"""Original bounded chunk pipeline with analytic IK, retaining all validators."""
from dataclasses import asdict
import numpy as np
from offline_adapter import (Limits,finite,target_poses,no_execution,quintic_path,validate_path)
from fast_kinematics import solve_ik


def plan_chunk(g,raw,actions,limits=Limits(),action_scale=1.):
    limits.validate()
    raw,actions=finite(raw,(8,)),finite(actions,(10,7))
    q0=g.calibration.arm_q(raw);g.model.check_q(q0);g.gripper.check_position(float(raw[7]))
    targets=target_poses(g,raw,actions,action_scale)
    lower,upper=np.maximum(g.model.lower,q0-limits.arm_envelope_rad),np.minimum(g.model.upper,q0+limits.arm_envelope_rad)
    q,grip,knots,steps=q0.copy(),float(raw[7]),[raw.copy()],[]
    accepted=True
    for i,(target,action) in enumerate(zip(targets,actions)):
        certificate=g.reach_certificate(target)
        if not accepted:
            steps.append(dict(index=i,accepted=False,reason='previous_step_rejected_chunk_invalid',reach=certificate));continue
        if certificate['outside_distance_m']>limits.position_tolerance_m:
            accepted=False;steps.append(dict(index=i,accepted=False,reason='outside_certified_outer_reach',reach=certificate));continue
        solved=solve_ik(g,target,q,lower,upper,limits)
        if not solved['reached']:
            accepted=False;steps.append(dict(index=i,accepted=False,reason='no_ik_solution_within_anchor_envelope',reach=certificate,solution=solved));continue
        q=np.array(solved['q'])
        grip=g.gripper.next_target(grip,float(action[6]),dt_s=limits.period_s,observation_age_s=0)['motor_rad']
        try:g.calibration.state(g.model,np.r_[g.calibration.raw_q(q),grip])
        except ValueError:
            accepted=False;steps.append(dict(index=i,accepted=False,reason='observation_rotation_chart_invalid',solution=solved));continue
        knots.append(np.r_[g.calibration.raw_q(q),grip])
        steps.append(dict(index=i,accepted=True,reason=None,reach=certificate,solution=solved))
    out=dict(schema='openarm_left_offline_chunk_v1',**no_execution(),action_scale=action_scale,
        action_semantics='LIBERO OSC deltas; positive gripper closes; no second unnormalization',
        clipped_arm_components=int(np.count_nonzero(np.abs(actions[:,:6])>1)),
        replay_assumption='perfect pose tracking at each policy step, no intervening scene change',
        original_policy_period_s=limits.period_s,limits=asdict(limits),steps=steps,all_targets_reached=accepted,
        offline_checks_passed=False,trajectory=None,rejection_reason=None,
        pending_runtime=['fresh observation and feedback','live tracking and gravity compensation',
                         'complete scene collision model','supervised multi-joint hardware validation'])
    if not accepted:
        out['rejection_reason']=next(s['reason'] for s in steps if not s['accepted']);return out
    speed=np.r_[np.repeat(limits.arm_speed_rad_s,7),limits.gripper_speed_rad_s]
    acc=np.r_[np.repeat(limits.arm_acceleration_rad_s2,7),limits.gripper_acceleration_rad_s2]
    try:path=quintic_path(knots,speed,acc,limits)
    except ValueError as error:out['rejection_reason']=str(error);return out
    out['validation']=validate_path(g,path,raw,limits);out['offline_checks_passed']=out['validation']['passed']
    if not out['offline_checks_passed']:out['rejection_reason']='retimed_path_validation_failed';return out
    out['trajectory']=dict(schema='offline_joint_trajectory_preview_v1',**no_execution(),joint_names=g.joint_names,
        units='rad',interpolation='piecewise_quintic',original_policy_duration_s=len(actions)*limits.period_s,
        retimed_duration_s=path['duration_s'],policy_timing_preserved=False,segments=path['segments'],
        points=[dict(time_from_start_s=float(t),positions=p.tolist(),velocities=v.tolist(),accelerations=a.tolist())
                for t,p,v,a in zip(path['times_s'],path['positions'],path['velocities'],path['accelerations'])])
    return out

