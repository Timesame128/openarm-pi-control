"""New CPU optimization validation only; no sensor queries, timestamp refresh or CAN."""
import argparse,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path)
    p.add_argument('--plan-run',required=True,type=Path);p.add_argument('--recording-run',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);a=p.parse_args();a.output.mkdir(exist_ok=False)
    from scene import make_geometry
    g=make_geometry(a.root,a.plan_run/'geometry',a.plan_run/'assembly')
    from offline_adapter import Limits,solve_ik as baseline_ik,plan_chunk as baseline_plan
    from fast_kinematics import KinematicModel,residual_and_jacobian,solve_ik
    from fast_planning import plan_chunk
    from fast_scene import FastSceneGeometry
    limits=Limits(arm_speed_rad_s=np.deg2rad(.25),arm_acceleration_rad_s2=np.deg2rad(.25))
    original=g.model;fast=KinematicModel(original);rng=np.random.default_rng(403)
    fast_scene=FastSceneGeometry(g);fast_scene.model=fast
    exact_calls=[]
    for _ in range(100):
        q=rng.uniform(original.lower+1e-5,original.upper-1e-5)
        grip=float(rng.uniform(g.gripper.closed,g.gripper.open))
        before=g.collision(q,grip,limits);after=fast_scene.collision(q,grip,limits)
        assert before['passed']==after['passed']
        for name in ('self_minimum_distance_m','table_minimum_height_m','pedestal_minimum_distance_m','right_reserved_halfspace_clearance_m'):
            assert abs(before[name]-after[name])<1e-12,(name,before[name],after[name])
        for name in ('self_margin_violations','pedestal_violations'):
            assert before[name]==after[name],name
        exact_calls.append(fast_scene.last_exact_distance_calls)
    errors=dict(fk_matrix=0.,geometric_jacobian=0.,mujoco_position_m=0.,mujoco_rotation_rad=0.,residual_jacobian=0.)
    for i in range(200):
        q=rng.uniform(original.lower+1e-5,original.upper-1e-5)
        pose,j=original.fk_jacobian(q);actual,ja=fast.fk_jacobian(q)
        errors['fk_matrix']=max(errors['fk_matrix'],float(np.max(np.abs(pose-actual))))
        errors['geometric_jacobian']=max(errors['geometric_jacobian'],float(np.max(np.abs(j-ja))))
        assert np.allclose(pose,fast.fk(q),atol=1e-12,rtol=0)
        assert np.allclose(j,ja,atol=1e-12,rtol=0)
        if i<40:
            g.model=fast;e=g.independent_fk_error(q,float(rng.uniform(g.gripper.closed,g.gripper.open)))
            errors['mujoco_position_m']=max(errors['mujoco_position_m'],e['position_m'])
            errors['mujoco_rotation_rad']=max(errors['mujoco_rotation_rad'],e['rotation_rad'])
            assert e['position_m']<1e-9 and e['rotation_rad']<1e-9
        if i<30:
            for angle in (1e-7,.3,3.0):
                target=actual.copy();axis=rng.normal(size=3);axis/=np.linalg.norm(axis)
                target[:3,:3]=Rotation.from_rotvec(axis*angle).as_matrix()@actual[:3,:3]
                target[:3,3]+=rng.uniform(-.01,.01,3)
                _,derivative=residual_and_jacobian(fast,target,q,q)
                numerical=np.empty_like(derivative);step=1e-6
                for k in range(7):
                    delta=np.zeros(7);delta[k]=step
                    numerical[:,k]=(residual_and_jacobian(fast,target,q+delta,q)[0]-residual_and_jacobian(fast,target,q-delta,q)[0])/(2*step)
                error=float(np.max(np.abs(derivative-numerical)))
                errors['residual_jacobian']=max(errors['residual_jacobian'],error)
                assert error<2e-7,(angle,error)
    with np.load(a.plan_run/'initialization_trajectory.npz',allow_pickle=False) as z:raw=z['positions'][-1].copy()
    q0=g.calibration.arm_q(raw);lower=np.maximum(original.lower,q0-limits.arm_envelope_rad);upper=np.minimum(original.upper,q0+limits.arm_envelope_rad)
    ik_rows=[]
    for _ in range(12):
        desired=q0+rng.uniform(-.003,.003,7);target=original.fk(desired)
        g.model=original;before=baseline_ik(g,target,q0,lower,upper,limits)
        g.model=fast;after=solve_ik(g,target,q0,lower,upper,limits)
        assert before['reached'] and after['reached']
        assert np.all(np.asarray(after['q'])>=lower) and np.all(np.asarray(after['q'])<=upper)
        ik_rows.append({'original_position_error_m':before['position_error_m'],'analytic_position_error_m':after['position_error_m'],'analytic_rotation_error_rad':after['rotation_error_rad']})
    recording=next(f for f in sorted(a.recording_run.glob('request_*.npz')) if (a.recording_run/(f.stem.replace('request_','actions_')+'.npy')).exists())
    with np.load(recording,allow_pickle=False) as z:saved_raw=z['raw_motor_rad'].copy()
    saved=np.load(a.recording_run/(recording.stem.replace('request_','actions_')+'.npy'),allow_pickle=False)
    small=np.zeros((10,7));small[:,0]=.0005;small[:,6]=1
    cases=[('synthetic_zero',raw,np.zeros((10,7))),('synthetic_small_translation_and_gripper',raw,small),('saved_checkpoint_chunk',saved_raw,saved)]
    rows=[]
    for label,state,actions in cases:
        durations={'original':[],'analytic':[]};results={}
        for iteration in range(11):
            for name,model,planner,geometry in [('original',original,baseline_plan,g),('analytic',fast,plan_chunk,fast_scene)]:
                geometry.model=model;start=time.perf_counter();result=planner(geometry,state,actions,limits);elapsed=(time.perf_counter()-start)*1000
                if iteration:durations[name].append(elapsed)
                results[name]=result
                assert result['actions_executed']==0 and not result['execution_eligible']
                if result['offline_checks_passed']:
                    assert all(result['validation']['checks'].values())
                    assert result['validation']['max_independent_fk_position_error_m']<1e-8
        assert results['original']['offline_checks_passed']==results['analytic']['offline_checks_passed']
        assert results['original']['rejection_reason']==results['analytic']['rejection_reason']
        if label!='saved_checkpoint_chunk':assert results['analytic']['offline_checks_passed']
        rows.append(dict(case=label,offline_checks_passed=results['analytic']['offline_checks_passed'],rejection_reason=results['analytic']['rejection_reason'],
            timing={name:dict(samples=len(v),median_ms=float(np.median(v)),p95_ms=float(np.percentile(v,95)),maximum_ms=max(v)) for name,v in durations.items()}))
    from proposal_gate import decision_barriers
    stale=decision_barriers(dict(observation_ns=1_000_000_000,received_ns=1_250_000_000),1_300_000_000,True)
    assert not stale['freshness']['passed'] and not stale['execution_eligible']
    assert 'shadow_only_no_hardware_dispatch' in stale['barriers']
    from proposal_gate import ProposalConsumer
    consumer=ProposalConsumer(a.root,a.plan_run)
    fixture=a.output/'synthetic_consumer';fixture.mkdir()
    np.savez(fixture/'request_1.npz',raw_motor_rad=raw)
    np.save(fixture/'actions_1.npy',np.zeros((10,7)),allow_pickle=False)
    stamp=time.time_ns();consumed=consumer.consume(fixture,dict(sequence=1,observation_ns=stamp,received_ns=stamp))
    assert consumed['offline_checks_passed'] and not consumed['execution_eligible']
    assert consumed['freshness']['passed']
    report=dict(passed=True,kinematic_samples=200,independent_mujoco_samples=40,residual_jacobian_samples=90,reachable_ik_comparisons=12,
        collision_equivalence_samples=100,exact_distance_calls=dict(original_per_sample=len(g.pairs)+(len(g.geoms)-1)*len(g.pedestals),optimized_median=float(np.median(exact_calls)),optimized_maximum=max(exact_calls)),
        numerical_errors=errors,ik_summary=ik_rows,planning_comparisons=rows,stale_timestamp_gate=stale,synthetic_consumer=consumed,hardware_control=False,actions_executed=0,
        note='Saved/synthetic CPU fixtures only; timings exclude network and fresh camera acquisition')
    (a.output/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
if __name__=='__main__':main()

