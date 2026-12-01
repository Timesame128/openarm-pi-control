"""P1 CPU-only trajectory/load/collision review. Never constructs a device or calls a policy.

Recorded feedback remains recorded. Ideal-following cases are explicitly synthetic,
and the inverse-dynamics packet calculation is not a physical controller qualification.
"""
from bisect import bisect_right
from collections import Counter
from dataclasses import asdict
import datetime
import importlib.util
import json
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from cartesian_reference import Registration,DEG
from control_clock import sample_reference
from encode_only import forbid_hardware_io,frozen_components
from observations import sha256
from p1_reference import CausalReferenceCandidate,ShadowJawReference,profile
from runtime_services import record_value


def write(path,data):
    with Path(path).open('x',encoding='utf-8') as f:json.dump(record_value(data),f,ensure_ascii=False,indent=2,allow_nan=False)


def geometry_bundle(modules,scene):
    root=modules['root'];scene=Path(scene)
    g=modules['deployment_geometry'].geometry(root,scene,official_finger_geometry=True)
    source=root/'pi_left_bottle_task_v2_20261027_cj31od5n/task_scene.py'
    spec=importlib.util.spec_from_file_location('p1_existing_task_scene',source)
    task=importlib.util.module_from_spec(spec);spec.loader.exec_module(task)
    # Keep the original world placement. Never move the platform with a fallen arm.
    g=task.add_task_scene(g,json.loads((scene/'task_scene.json').read_text()))
    dynamics=modules['deployment_geometry'].Dynamics(root,g)
    cfg=json.loads((root/'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json').read_text())
    registration=Registration(cfg['policy_from_arm_base_matrix'],cfg['openarm_tcp_to_policy_eef_matrix'],cfg['motor_sign'],cfg['motor_offset_rad'])
    return g,dynamics,registration,source


def geom_radii(g):
    """Per-geom, per-ancestor hinge lever bounds; compiled mesh recentering included."""
    result=[]
    joint_map={int(g.qadr[i]):min(i,7) for i in range(9)}
    for geom,_ in g.geoms:
        mesh=int(g.m.geom_dataid[geom]);a=int(g.m.mesh_vertadr[mesh]);n=int(g.m.mesh_vertnum[mesh])
        radius=float(np.linalg.norm(g.m.mesh_vert[a:a+n],axis=1).max())+float(np.linalg.norm(g.m.geom_pos[geom]))
        body=int(g.m.geom_bodyid[geom]);bounds=np.zeros(8)
        while body:
            for joint in range(g.m.body_jntadr[body],g.m.body_jntadr[body]+g.m.body_jntnum[body]):
                if g.m.jnt_type[joint]!=mujoco.mjtJoint.mjJNT_HINGE:raise ValueError('Only hinge chains are supported')
                index=joint_map[int(g.m.jnt_qposadr[joint])]
                pivot=float(np.linalg.norm(g.m.jnt_pos[joint]))
                bounds[index]=max(bounds[index],radius+pivot);radius+=2*pivot
            radius+=float(np.linalg.norm(g.m.body_pos[body]));body=int(g.m.body_parentid[body])
        result.append(bounds)
    return np.asarray(result)


def robot_clearance_constraints(g,radii):
    """Nominal robot gaps and the same joint-box lever coefficients."""
    indices={geom:i for i,(geom,_) in enumerate(g.geoms)};constraints=[]
    for a,b,_,_ in g.pairs:
        ra=radii[indices[a]].copy();rb=radii[indices[b]].copy()
        common=(ra>0)&(rb>0);ra[common]=0.;rb[common]=0.
        gap=float(mujoco.mj_geomDistance(g.m,g.d,a,b,.2,None))
        constraints.append(('self_distance_m',gap,ra+rb))
    for i,(geom,link) in enumerate(g.geoms):
        if link=='openarm_left_base_link':continue
        gap=float(g._vertices(geom)[:,1].min())-g.right_boundary_left_y
        constraints.append(('right_reserved_distance_m',gap,radii[i].copy()))
    return constraints


def tube_clearance(g,radii,delta):
    """Distance lower bounds for a joint box around the CURRENT g.set_q pose.

    Shared ancestor rotations are rigid common transforms and cancel for self
    distance. Static/plane checks retain all ancestors. This is model geometry,
    not a bound on unknown real tracking or on motion after motor disable.
    """
    delta=np.asarray(delta)
    bounds=dict(self_distance_m=.2,pedestal_distance_m=.2,table_height_m=10.,right_reserved_distance_m=10.)
    for key,gap,coeff in robot_clearance_constraints(g,radii):
        bounds[key]=min(bounds[key],gap-float(coeff@delta))
    obstacles=list(g.pedestals)+[g.task_bottle_geom]
    for i,(geom,link) in enumerate(g.geoms):
        motion=float(radii[i]@delta);vertices=g._vertices(geom)
        world=vertices@g.task_from_base[:3,:3].T+g.task_from_base[:3,3]
        bounds['table_height_m']=min(bounds['table_height_m'],float(world[:,2].min())-motion)
        if link=='openarm_left_base_link':continue
        for obstacle in obstacles:
            gap=float(mujoco.mj_geomDistance(g.m,g.d,geom,obstacle,.2,None))
            bounds['pedestal_distance_m']=min(bounds['pedestal_distance_m'],gap-motion)
    return bounds


REQUIRED=dict(self_distance_m=.002,pedestal_distance_m=.002,table_height_m=.034,right_reserved_distance_m=.020)


def passed_clearance(bounds):return all(bounds[k]>=v for k,v in REQUIRED.items())


def arm_at(segment,t):
    sample=sample_reference(segment,round(t));return np.asarray(sample['q']),np.asarray(sample['velocity']),np.asarray(segment['reference']['reference_acceleration_raw'])


def jaw_at(t,segment):
    dt=(t-segment['published_ns'])/1e9
    if not 0<=dt<=.100000001:raise ValueError('Jaw reference interval exceeded')
    return segment['q0']+segment['v0']*dt+.5*segment['acceleration']*dt**2,segment['v0']+segment['acceleration']*dt,segment['acceleration']


def sample_path(segments):
    points=[]
    for i,s in enumerate(segments):
        end=segments[i+1]['published_ns'] if i+1<len(segments) else s['end_ns']
        duration=(end-s['published_ns'])/1e9
        # Include every arm turning point so each saved subinterval is monotone.
        times=list(np.linspace(0.,duration,max(2,int(np.ceil(duration/.01))+1)))
        v=np.asarray(s['reference']['reference_velocity_start_raw']);a=np.asarray(s['reference']['reference_acceleration_raw'])
        times+=list((-v[np.abs(a)>1e-14]/a[np.abs(a)>1e-14]).tolist())
        jaw=s['jaw_reference']
        if abs(jaw['acceleration'])>1e-14:times.append(-jaw['v0']/jaw['acceleration'])
        times=sorted(set(x for x in times if 0<=x<=duration))
        for dt in times:
            t=s['published_ns']+round(dt*1e9);q,v,a=arm_at(s,t);jaw,jv,ja=jaw_at(t,s['jaw_reference'])
            points.append(dict(t=t,q=np.r_[q,jaw],v=np.r_[v,jv],a=np.r_[a,ja]))
    # Explicit hypothetical controlled brake after the final published curve.
    last=points[-1];q=last['q'];v=last['v'];acc=np.r_[segments[-1]['p1_acceleration_rad_s2'],.05]
    stop=np.abs(v)/acc
    times=sorted(set(np.r_[np.linspace(0.,max(.01,float(stop.max())),max(2,int(np.ceil(stop.max()/.01))+1)),stop]))
    for dt in times:
        used=np.minimum(dt,stop);qa=q+v*used-.5*np.sign(v)*acc*used**2
        va=np.sign(v)*np.maximum(0.,np.abs(v)-acc*dt)
        aa=np.where(dt<stop,-np.sign(v)*acc,0.)
        t=last['t']+round(dt*1e9)
        points.append(dict(t=t,q=qa,v=va,a=aa,synthetic_controlled_brake=True))
    return points


def load_at(dynamics,point):
    gravity=dynamics.gravity(point['q'])[:7].copy();m=dynamics.m;d=dynamics.d
    d.qvel[dynamics.va]=np.r_[point['v'][:7],point['v'][7],point['v'][7]]
    mujoco.mj_forward(m,d);dense=np.zeros((m.nv,m.nv))
    mujoco.mj_fullM(m,d,dense)
    acceleration=np.zeros(m.nv);acceleration[dynamics.va]=np.r_[point['a'][:7],point['a'][7],point['a'][7]]
    return gravity,(dense@acceleration+d.qfrc_bias-d.qfrc_passive)[dynamics.va[:7]]


def historical_residual(modules,dynamics,raw):
    path=modules['root']/'pi_left_policy_reconnect_20261027_i_58dtph/mission_20261027T013014Z_b4d3b4/feedback_and_commands.jsonl'
    residual=[];tracked=[];previous=None;eligible=0;near=0
    with path.open() as f:
        for line in f:
            row=json.loads(line);desired=np.asarray(row['desired'])
            if previous is not None:
                dt=(row['timestamp_ns']-previous['timestamp_ns'])/1e9
                hold=dt>0 and np.max(np.abs(desired[:7]-np.asarray(previous['desired'])[:7])/dt)<.05*DEG
                state=row['feedback']
                if row['age_s']>=8 and hold and state['motor_status_codes']==[1]*8:
                    eligible+=1
                    if np.max(np.abs(np.asarray(state['qpos_rad'])[:7]-raw[:7]))<=5*DEG:near+=1
                    if eligible%20==0:
                        q=np.asarray(state['qpos_rad']);residual.append(np.asarray(state['qtorque_nm'])[:7]-dynamics.gravity(q)[:7])
                        tracked.append(np.abs(desired[:7]-q[:7]))
            previous=row
    if not residual:raise ValueError('No historical static-support samples')
    a=np.abs(residual)
    return dict(path=str(path),sha256=sha256(path),eligible_samples=eligible,subsampled=len(a),within_current_5deg_box_samples=near,
        maximum_abs_torque_residual_nm=np.max(a,axis=0).tolist(),p95_abs_torque_residual_nm=np.percentile(a,95,axis=0).tolist(),
        maximum_tracking_error_deg=np.rad2deg(np.max(tracked,axis=0)).tolist(),
        scope='Observed residual mixes friction/model/torque-scale error; not a validated bound at the new pose')


def trajectory_checks(g,dynamics,radii,points,modules,cfg,residual):
    nominal={k:10. for k in REQUIRED};swept={k:10. for k in REQUIRED};tube={k:10. for k in REQUIRED};brake={k:10. for k in REQUIRED}
    guard_tube={k:10. for k in REQUIRED};guard_brake={k:10. for k in REQUIRED}
    epsilon=np.r_[np.repeat(.4*DEG,7),.01];epsilon[1]=min(epsilon[1],.005)
    # Also check the wider EXISTING tracking stops, not just a tighter proposed
    # tube that the live dispatcher does not yet enforce.
    guard_epsilon=np.r_[np.repeat(.75*DEG,7),.03];guard_epsilon[1]=.005
    acceleration=np.r_[cfg.acceleration_rad_s2,.05];speed=np.r_[cfg.speed_rad_s,.025]
    peak_static=np.zeros(7);peak_load=np.zeros(7);payload_per_kg=np.zeros(7);peak_sdk=np.zeros(8)
    max_interval_motion=0.;max_wire_rate_excess=np.zeros(8);wires=[];times=[];durations=[];packet_records=[]
    core=modules['execution_core'];budget=np.asarray(modules['plan']['command_budget_nm']);model_ceiling=core.BUDGET[:7]
    for i,point in enumerate(points):
        started=time.perf_counter();q=point['q'];g.set_q(q[:7],q[7])
        raw_bounds=tube_clearance(g,radii,np.zeros(8))
        # Monotone subinterval cover by its endpoint; all polynomial turning points were inserted.
        step=np.abs(q-points[i-1]['q']) if i else np.zeros(8)
        reaction_v=np.minimum(speed,np.abs(point['v'])+acceleration*.1)
        stopping=reaction_v*.1+reaction_v**2/(2*acceleration)
        for target,delta in [(nominal,np.zeros(8)),(swept,step),(tube,step+epsilon),(brake,step+epsilon+stopping),
                             (guard_tube,step+guard_epsilon),(guard_brake,step+guard_epsilon+stopping)]:
            current=raw_bounds if not np.any(delta) else tube_clearance(g,radii,delta)
            for k in REQUIRED:target[k]=min(target[k],current[k])
        max_interval_motion=max(max_interval_motion,float(np.max(radii@step)))
        gravity,load=load_at(dynamics,point);peak_static=np.maximum(peak_static,np.abs(gravity));peak_load=np.maximum(peak_load,np.abs(load))
        _,jac=g.model.fk_jacobian(q[:7]);payload_per_kg=np.maximum(payload_per_kg,9.81*np.abs(jac[2]))
        # Ideal inverse-dynamics support encoding only. This is not RuntimeActuationCore tracking.
        ff=np.r_[.65*gravity,0.];ff[1]=0.;kp=core.KP.copy();kd=core.KD.copy()
        wanted=np.r_[load,0.];wire=q+(wanted+kd*point['v']-ff)/kp;wire[7]=q[7]
        encoded=[]
        for j,motor_type in enumerate(core.TYPES):
            motor=core.oa.Motor(motor_type,j+1,j+17)
            item=core.decode(motor,core.oa.MITParam(kp[j],kd[j],wire[j],0.,ff[j]),q[j],point['v'][j])
            encoded.append(item)
        peak_sdk=np.maximum(peak_sdk,np.abs([x['nominal'] for x in encoded]));wires.append([x['q'] for x in encoded]);times.append(point['t'])
        packet_records.append(dict(timestamp_ns=point['t'],synthetic_feedback=True,actual_sent=False,
            packets=[dict(motor_id=j+1,can_id=int(e['packet'].send_can_id),payload_hex=bytes(e['packet'].data).hex(),nominal_nm=e['nominal']) for j,e in enumerate(encoded)]))
        durations.append((time.perf_counter()-started)*1000)
    wires=np.asarray(wires);seconds=(np.asarray(times)-times[0])/1e9
    quantum=25/65535
    for t,w in zip(seconds,wires):
        j=np.searchsorted(seconds,t,side='right');old=wires[:j];elapsed=t-seconds[:j]
        max_wire_rate_excess=np.maximum(max_wire_rate_excess,np.max(np.abs(old-w)-np.r_[np.repeat(.25*DEG,7),.025]*elapsed[:,None]-2*quantum,axis=0))
    model_ok=bool(np.all(peak_load<=model_ceiling) and peak_load[1]<=.85*budget[1])
    sensitivity=peak_load+np.asarray(residual['maximum_abs_torque_residual_nm'])
    additional=budget[:7]*.85-peak_load
    mass=np.min(np.divide(additional,payload_per_kg,out=np.full(7,np.inf),where=payload_per_kg>1e-8))
    return dict(geometry=dict(nominal_lower_bounds_m=nominal,swept_lower_bounds_m=swept,
        tracking_tube_lower_bounds_m=tube,reference_brake_tube_lower_bounds_m=brake,required_m=REQUIRED,
        existing_guard_tracking_tube_lower_bounds_m=guard_tube,existing_guard_brake_tube_lower_bounds_m=guard_brake,
        nominal_passed=passed_clearance(nominal),swept_passed=passed_clearance(swept),
        tracking_tube_passed=passed_clearance(tube),reference_brake_tube_passed=passed_clearance(brake),
        existing_guard_tracking_tube_passed=passed_clearance(guard_tube),existing_guard_brake_tube_passed=passed_clearance(guard_brake),
        proposed_tracking_bounds_rad=epsilon.tolist(),brake_reaction_s=.1,
        existing_guard_tracking_bounds_rad=guard_epsilon.tolist(),
        physical_tracking_and_deceleration_validated=False,maximum_point_motion_per_subinterval_m=max_interval_motion),
        load=dict(model_passed=model_ok,peak_static_nm=peak_static.tolist(),peak_inverse_dynamics_nm=peak_load.tolist(),
            unchanged_model_ceiling_nm=model_ceiling.tolist(),command_budget_nm=budget.tolist(),
            reserve15pct_margin_nm=additional.tolist(),historical_residual_sensitivity_peak_nm=sensitivity.tolist(),
            sensitivity_within15pct_reserve=bool(np.all(sensitivity<=budget[:7]*.85)),
            added_100g_peak_bound_nm=(peak_load+.1*payload_per_kg).tolist(),model_only_extra_payload_bound_kg=float(max(0.,mass)),
            payload_bound_is_not_lifting_or_grasp_authorization=True),
        encoding=dict(hypothetical_packets=len(packet_records)*8,peak_decoded_nominal_nm=peak_sdk.tolist(),
            budget_passed=bool(np.all(peak_sdk<=budget+1e-9)),legacy_wire_slew_passed=bool(np.max(max_wire_rate_excess)<=1e-10),
            legacy_wire_slew_excess_rad=max_wire_rate_excess.tolist(),source='ideal_inverse_dynamics_support_not_actual_controller_response'),
        cpu=dict(samples=len(points),mean_sample_review_ms=float(np.mean(durations)),maximum_sample_review_ms=max(durations),
            scope='offline Python geometry/load/SDK timing, not a real-time scheduling guarantee')),packet_records


def review_p1(*,manifest,recording,scene,output):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    result=dict(schema='pi05_p1_offline_review_v1',passed=False,checks_completed=False,p1_hardware_qualification_passed=False,
        hardware_control=False,can_opened=False,frames_transmitted=0,new_inference_requests=0,error=None)
    try:
        with forbid_hardware_io() as attempts:
            modules=frozen_components(manifest);g,dynamics,registration,task_source=geometry_bundle(modules,scene)
            sources=output/'sources';sources.mkdir()
            for name in ['p1_review.py','p1_reference.py','cartesian_reference.py','control_clock.py','encode_only.py','main.py','audit_p1.py','test_p1_reference.py','test_p1_geometry.py']:
                (sources/name).write_bytes((Path(__file__).parent/name).read_bytes())
            # Freeze the exact compiled geometry/inertia as evidence as well as
            # their source assets. These new artifacts stay in this run only.
            for name,model in [('geometry_model.mjb',g.m),('inertial_model.mjb',dynamics.m)]:
                mujoco.mj_saveModel(model,str(output/name),None)
            model_assets={Path(x.decode()) for model in (g.m,dynamics.m) for x in bytes(model.paths).split(b'\0') if x}
            if any(not asset.is_absolute() or not asset.is_file() for asset in model_assets):raise ValueError('Unresolved compiled model asset')
            recording=Path(recording);source=json.loads((recording/'summary.json').read_text());assert source['passed']
            events=[json.loads(l) for l in (recording/'pipeline/buffer/ingress_trace.jsonl').read_text().splitlines()]
            ticks=[e for e in events if e['kind'] in ('hold','action_shadow')]
            rows=[json.loads(l) for l in (recording/'owner/readonly_events.jsonl').read_text().splitlines()]
            available=[r['event_time_ns'] for r in rows]
            def state_at(now):
                index=bisect_right(available,now)-1
                if index<0:raise ValueError('No feedback was available at the recorded tick')
                return rows[index]['data']['feedback']
            raw=np.asarray(state_at(ticks[0]['tick_ns'])['qpos_rad']);plan=modules['plan'];home=np.asarray(plan['home_raw'])
            residual=historical_residual(modules,dynamics,raw);radii=geom_radii(g)
            times=np.array([e['tick_ns'] for e in ticks]);old_dt=np.r_[50_000_000,np.diff(times)]
            gaps=np.maximum(0,np.diff(times)-old_dt[:-1])
            padding=np.r_[np.repeat(1.55*DEG,7),.012];reviewed=np.vstack([plan['staged_targets'],plan.get('initial_return_route',[plan['home_raw']])])
            old_low=reviewed.min(axis=0)-padding;old_high=reviewed.max(axis=0)+padding
            result.update(recording=str(recording),initial_raw=raw.tolist(),initial_deg=np.rad2deg(raw).tolist(),
                legacy_startup=dict(home_difference_deg=np.rad2deg(raw-home).tolist(),matches_home=bool(np.max(np.abs(raw-home))<=.003),
                    outside_old_stage_axes=[i+1 for i in range(7) if raw[i]<old_low[i]-.003 or raw[i]>old_high[i]+.003]),
                legacy_clock=dict(uncovered_intervals=int(np.count_nonzero(gaps)),maximum_uncovered_ms=float(gaps.max()/1e6),
                    rule='Previous elapsed interval reused as future coverage can leave gaps'),
                initial_model_gravity_nm=dynamics.gravity(raw).tolist(),historical_support_residual=residual,
                scene_assumptions=dict(task_config=json.loads((Path(scene)/'task_scene.json').read_text()),right_arm_condition=g.right_condition,
                    right_arm_read=False,loose_cables_or_new_objects_modeled=False,world_placement_reused_not_rebased=True),cases=[])
            result['recorded_gripper_intents']=dict(Counter('close' if e['original_action'][6]>0 else 'open' if e['original_action'][6]<0 else 'hold' for e in ticks if e['kind']=='action_shadow'))
            result['jaw_reference_scope']='Empty-jaw kinematic sign/reversal proposal only; original generation0 preserved, not admitted to live PersistentGripper'
            for feedback_mode in ('recorded_disabled','ideal_following'):
                for speed in (.25,1.,3.):
                    cfg=profile(speed);case=dict(name=f'{feedback_mode}_{speed:g}deg_s',feedback_mode=feedback_mode,
                        reference_speed_deg_s=speed,passed=False,error=None,config=asdict(cfg),actual_motion_replayed=False)
                    directory=output/case['name'];directory.mkdir();segments=[];costs=[]
                    planner=CausalReferenceCandidate(g.model,registration,raw,ticks[0]['session'],plan['joint2_reference_anchor_raw'],cfg)
                    jaw=ShadowJawReference(raw[7],plan['gripper_execution']['closed_rad'],plan['gripper_execution']['open_rad'])
                    try:
                        for event in ticks:
                            feedback=dict(state_at(event['tick_ns']))
                            if feedback_mode=='ideal_following':
                                q=raw[:7] if planner.segment is None else sample_reference(planner.segment,event['tick_ns'])['q']
                                feedback.update(timestamp_ns=event['tick_ns'],axis_timestamp_ns=[event['tick_ns']]*8,
                                    qpos_rad=np.r_[q,raw[7]].tolist(),provenance='synthetic_ideal_following_model',
                                    original_hardware_source_timestamp_ns=state_at(event['tick_ns'])['timestamp_ns'],synthetic=True)
                            before=time.perf_counter();segment=planner.publish(event,feedback);costs.append((time.perf_counter()-before)*1000)
                            segment['p1_acceleration_rad_s2']=list(cfg.acceleration_rad_s2);segment['jaw_reference']=jaw.publish(event);segments.append(segment)
                        path=sample_path(segments)
                        checks,packets=trajectory_checks(g,dynamics,radii,path,modules,cfg,residual)
                        poses=[g.model.fk(x['q'][:7]) for x in path];first=poses[0]
                        case.update(passed=True,reference_segments=len(segments),suppressed_rows=[dict(sequence=s['reference']['sequence'],row=s['reference']['row']) for s in segments if s['source_suppression_reason']],
                            checks=checks,maximum_reference_excursion_deg=np.rad2deg(np.max(np.abs(np.array([x['q'][:7] for x in path])-raw[:7]),axis=0)).tolist(),
                            maximum_tcp_excursion_m=max(float(np.linalg.norm(p[:3,3]-first[:3,3])) for p in poses),
                            maximum_tcp_rotation_excursion_rad=max(float(np.linalg.norm(Rotation.from_matrix(p[:3,:3]@first[:3,:3].T).as_rotvec())) for p in poses),
                            planner_mean_ms=float(np.mean(costs)),planner_maximum_ms=max(costs),
                            final_reference_raw=path[-1]['q'].tolist(),policy_rows=sum(e['kind']=='action_shadow' for e in ticks),
                            median_task_twist_projection=float(np.median([s['reference']['task_twist_projection_fraction'] for s in segments if s['reference']['task_twist_projection_fraction'] is not None])))
                        with (directory/'encoded_packets.jsonl').open('x') as f:
                            for packet in packets:f.write(json.dumps(record_value(packet),allow_nan=False)+'\n')
                        with (directory/'path.jsonl').open('x') as f:
                            for point in path:f.write(json.dumps(record_value(point),allow_nan=False)+'\n')
                    except Exception as exc:case.update(error=repr(exc),reference_segments=len(segments),
                        rejected_event={k:event.get(k) for k in ('tick_ns','kind','sequence','row','generation','observation_ns')},
                        last_reference_raw=planner.engine.reference.tolist(),last_velocity_raw=planner.engine.velocity.tolist())
                    with (directory/'segments.jsonl').open('x') as f:
                        for segment in segments:f.write(json.dumps(record_value(segment),allow_nan=False)+'\n')
                    write(directory/'summary.json',case);result['cases'].append(case)
            result.update(passed=True,checks_completed=True,pass_field_scope='review_process_completed_not_hardware_release',hardware_io_attempts=attempts,source_plan_sha256=plan['plan_sha256'],
                inputs_sha256={str(path):sha256(path) for path in sorted(set([Path(manifest),recording/'summary.json',recording/'pipeline/buffer/ingress_trace.jsonl',recording/'owner/readonly_events.jsonl',task_source,
                    modules['root']/'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json',
                    modules['root']/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml']+list(model_assets)+[f for f in Path(scene).rglob('*') if f.is_file()]))},
                compiled_model_sha256={n:sha256(output/n) for n in ['geometry_model.mjb','inertial_model.mjb']},
                source_sha256={n:sha256(Path(__file__).parent/n) for n in ['p1_review.py','p1_reference.py','cartesian_reference.py','control_clock.py','encode_only.py','main.py']},
                physical_limitations=['Current pose differs from frozen runtime home and stage corridor','Candidate reference rates are not the old .25deg/s SDK wire profile',
                    'Historical torque residual is not a certified new-pose friction/model-error bound','Braking tube assumes reference tracking and minimum deceleration; disable/drop motion unqualified',
                    'Read-only generation0 inputs are not live enabled-generation actuation authorization','Object contact supervision remains separately unqualified'])
    except Exception as exc:result['error']=repr(exc)
    write(output/'summary.json',result);return result
