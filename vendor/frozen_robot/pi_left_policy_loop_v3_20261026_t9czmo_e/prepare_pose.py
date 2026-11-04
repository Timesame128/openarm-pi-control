"""Search and validate a bent-elbow initialization on CPU; no hardware imports."""
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

from scene import make_geometry
from load_limits import static_load_report,ARM_BUDGET_NM


def save(path,obj):path.write_text(json.dumps(obj,indent=2,allow_nan=False),encoding='utf-8')


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--run',type=Path,required=True)
    a=p.parse_args();root,run=a.root,a.run
    g=make_geometry(root,run/'geometry',run/'assembly')
    from offline_adapter import Limits,quintic_path
    snapshots=[json.loads(x) for x in (run/'left_snapshot.jsonl').read_text().splitlines() if x.startswith('{')]
    if len(snapshots)<3 or any(s['motor_status_codes']!=[0]*8 for s in snapshots):raise ValueError('Need three disabled left-arm snapshots')
    raw=np.asarray(snapshots[-1]['qpos_rad']);q0=g.calibration.arm_q(raw)
    if np.max(np.ptp([s['qpos_rad'] for s in snapshots],axis=0))>.003:raise ValueError('Unstable starting pose')
    limits=Limits();initial=g.geometry_report(q0,raw[7],limits)
    save(run/'scene_registration.json',initial)
    gravity=mujoco.MjModel.from_xml_path(str(root/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml'))
    gd=mujoco.MjData(gravity)
    ids=[mujoco.mj_name2id(gravity,mujoco.mjtObj.mjOBJ_JOINT,n) for n in g.joint_names[:7]]
    qa=[gravity.jnt_qposadr[i] for i in ids];da=[gravity.jnt_dofadr[i] for i in ids]
    fingers=[gravity.jnt_qposadr[mujoco.mj_name2id(gravity,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_finger_joint{i}')] for i in (1,2)]
    def gg(q):
        gd.qpos[:]=0;gd.qpos[qa]=q;gd.qpos[fingers]=raw[7];mujoco.mj_forward(gravity,gd)
        return gd.qfrc_bias[da].copy()
    candidates=[]
    # Height/reach are initialization preferences, not collision tolerances.
    # Favor the best folding achievable with the unchanged actuator budgets.
    goal_requirements=dict(tcp_minimum_table_height_m=.10,minimum_outer_reach_reserve_m=.015,
        smallest_jacobian_singular_value=.025,full_static_load_budget_reserve_fraction=.15,
        note='Every future policy target still requires independent reach/IK validation')
    for shoulder in (float(np.rad2deg(q0[0])),0.,5.,10.,15.,20.,25.,30.,35.):
      for elbow in (20.,25.,30.,35.,40.,45.,50.,55.):
       for roll in (float(np.rad2deg(q0[1])),0.,5.,8.):
        wrist=shoulder-elbow
        q=q0.copy();q[[0,1,3,5]]=np.deg2rad([shoulder,roll,elbow,wrist])
        if np.any(q<g.model.lower+.02) or np.any(q>g.model.upper-.02):continue
        pose=g.task_from_base@g.model.fk(q);pos=pose[:3,3]
        if not (.05<=pos[0]<=.22 and .035<=pos[1]<=.25 and goal_requirements['tcp_minimum_table_height_m']<=pos[2]<=.30):continue
        state,info=g.calibration.state(g.model,np.r_[g.calibration.raw_q(q),raw[7]])
        collision=g.collision(q,raw[7],limits)
        if not collision['passed']:continue
        _,jac=g.model.fk_jacobian(q);sigma=float(np.linalg.svd(jac,compute_uv=False)[-1])
        reserve=g.outer_radius-np.linalg.norm(g.model.fk(q)[:3,3]-g.reach_anchor)
        if sigma<goal_requirements['smallest_jacobian_singular_value'] or reserve<goal_requirements['minimum_outer_reach_reserve_m']:continue
        grav=gg(q);ff=.65*grav
        static=static_load_report(grav)
        if not static['passed']:continue
        delta=np.rad2deg(np.abs(q-q0));score=float(delta.sum()+1.5*delta.max()+80*abs(pos[0]-.12)+60*abs(pos[1]-.12)-500*min(reserve,.05))
        candidates.append(dict(q=q.tolist(),q_deg=np.rad2deg(q).tolist(),task_tcp_m=pos.tolist(),
            smallest_jacobian_singular_value=sigma,position_outer_reach_reserve_m=float(reserve),
            gravity_nm=grav.tolist(),feedforward_65pct_nm=ff.tolist(),full_static_load=static,collision=collision,score=score))
    # Once load and clearance constraints hold, prefer more reach reserve over
    # a few degrees less travel. Keep minimal travel as the tie breaker.
    candidates.sort(key=lambda c:(-round(c['position_outer_reach_reserve_m'],6),c['score']))
    save(run/'candidate_poses.json',candidates)
    if not candidates:raise ValueError('No candidate passed current scene and budgets')
    selected=None
    failures=[]
    for candidate in candidates[:12]:
        q=np.array(candidate['q']);target=np.r_[g.calibration.raw_q(q),raw[7]]
        # Staged <=3-degree reference increments. Full path is still offline.
        max_delta=float(np.max(abs(target[:7]-raw[:7])))
        pilot=raw+(target-raw)*min(1.,np.deg2rad(.5)/max_delta)
        remaining=max(1,int(math.ceil(np.max(abs(target[:7]-pilot[:7]))/np.deg2rad(3))))
        knots=np.vstack([raw,np.linspace(pilot,target,remaining+1)])
        stages=len(knots)-1
        plimits=replace(limits,arm_speed_rad_s=np.deg2rad(.25),arm_acceleration_rad_s2=np.deg2rad(.25),
                        arm_envelope_rad=float(np.max(abs(q-q0)))+.01,max_duration_s=900.)
        speed=np.r_[np.repeat(plimits.arm_speed_rad_s,7),.025];acc=np.r_[np.repeat(plimits.arm_acceleration_rad_s2,7),.05]
        path=quintic_path(knots,speed,acc,plimits)
        minimum=dict(self_distance_m=.2,pedestal_distance_m=.2,table_height_m=1e9,right_reserved_distance_m=1e9)
        max_ff=np.zeros(7);max_static=np.zeros(7);failure=None
        for index,row in enumerate(path['positions']):
            model_q=g.calibration.arm_q(row);check=g.collision(model_q,row[7],plimits)
            if not check['passed']:failure=dict(sample=index,reason='scene_collision',details=check);break
            minimum['self_distance_m']=min(minimum['self_distance_m'],check['self_minimum_distance_m'])
            minimum['pedestal_distance_m']=min(minimum['pedestal_distance_m'],check['pedestal_minimum_distance_m'])
            minimum['table_height_m']=min(minimum['table_height_m'],check['table_minimum_height_m'])
            minimum['right_reserved_distance_m']=min(minimum['right_reserved_distance_m'],check['right_reserved_halfspace_clearance_m'])
            static=static_load_report(gg(model_q));ff=np.abs(static['feedforward_65pct_nm']);max_ff=np.maximum(max_ff,ff)
            max_static=np.maximum(max_static,np.abs(static['required_static_nm']))
            if not static['passed']:failure=dict(sample=index,reason='full_static_load_budget',details=static);break
        if failure is not None:
            failures.append(dict(candidate=candidate['q_deg'],failure=failure));continue
        np.savez_compressed(run/'initialization_trajectory.npz',times_s=path['times_s'],positions=path['positions'],
                            velocities=path['velocities'],accelerations=path['accelerations'])
        selected=dict(candidate=candidate,stage_count=stages,staged_raw_motor_targets=knots.tolist(),
            duration_s=path['duration_s'],sample_count=len(path['times_s']),minimum_clearances=minimum,
            max_feedforward_65pct_nm=max_ff.tolist(),analytic_peak_speed_rad_s=path['analytic_peak_velocity_rad_s'].tolist(),
            max_full_static_load_abs_nm=max_static.tolist(),static_load_budget=ARM_BUDGET_NM.tolist(),
            goal_requirements=goal_requirements,
            analytic_peak_acceleration_rad_s2=path['analytic_peak_acceleration_rad_s2'].tolist(),segments=path['segments'],
            hardware_control=False,execution_eligible=False,actions_executed=0,
            physical_validation_complete=False,pending=['bounded hardware executor validation','operator review of concrete movement and clearance'],
            right_arm_read=False,right_arm_enable_state_changed=False)
        break
    save(run/'transition_failures.json',failures)
    if selected is None:raise ValueError('Candidate transitions failed scene or gravity checks')
    save(run/'selected_initialization.json',selected)
    (run/'combined_scene.xml').write_text(g.mjcf,encoding='utf-8')
    summary=dict(passed=True,candidates=len(candidates),task_tcp_m=selected['candidate']['task_tcp_m'],
        candidate_joint_deg=selected['candidate']['q_deg'],stage_count=selected['stage_count'],
        duration_s=selected['duration_s'],sample_count=selected['sample_count'],minimum_clearances=selected['minimum_clearances'],
        smallest_jacobian_singular_value=selected['candidate']['smallest_jacobian_singular_value'],
        max_full_static_load_abs_nm=selected['max_full_static_load_abs_nm'],goal_requirements=goal_requirements,
        reach_reserve_m=selected['candidate']['position_outer_reach_reserve_m'],scene_registration=initial,
        hardware_control=False,execution_eligible=False,physical_validation_complete=False,right_arm_read=False,actions_executed=0)
    save(run/'pose_summary.json',summary);print(json.dumps(summary),flush=True)


if __name__=='__main__':main()
