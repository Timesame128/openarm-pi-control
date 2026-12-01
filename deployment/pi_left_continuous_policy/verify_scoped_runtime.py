"""P1b offline integration of the actual controller; fake transport ONLY."""
import datetime
import io
import json
from pathlib import Path
import time
import unittest

import numpy as np
from policy_limits import POLICY_MAX_AGE_NS

from encode_only import forbid_hardware_io,frozen_components
from observations import sha256
from p1_review import geometry_bundle
from runtime_core import RuntimeActuationCore
from runtime_fake import FakeBus,FakeLeftDevice
from runtime_model_guard import RuntimeModelGuard
from runtime_owner import RuntimeOwner
from runtime_scope import RuntimeScope,proposed_scope,canonical
from runtime_services import FakeClock,RealClock,BoundedRecorder,record_value
from scoped_references import ScopedNativeProvider,ScopedReturn
from verify_runtime import audit_fake_dispatch
from execution_journal import verify_journal


class QuasistaticResponse:
    """Synthetic control fixture, NOT an identified plant or startup proof.

    The initial pose is prescribed for8seconds to exercise the gain/ff ramp.
    Afterwards an implicit, damped STATIC equilibrium responds to the decoded
    packets with the real gravity model. Inertia/friction/free-fall are absent.
    Therefore physical startup, tracking and stopping remain UNQUALIFIED.
    """
    def __init__(self,modules,dynamics,scope,now):
        self.modules=modules;self.dynamics=dynamics;self.q=scope.start.copy();self.v=np.zeros(8)
        self.start_ns=now;self.last_ns=now;self.torque=dynamics.gravity(self.q);self.held_pose_cycles=0
    def feedback(self):
        return dict(qpos_rad=self.q.tolist(),qvel_rad_s=self.v.tolist(),qtorque_nm=self.torque.tolist(),
            provenance='synthetic_prescribed_start_then_damped_quasistatic_nonzero_gravity_not_physical',
            synthetic=True,physical_startup_support_assumed_in_fixture=True)
    def accept(self,packets,now):
        dt=(now-self.last_ns)/1e9;self.last_ns=now
        if not 0<dt<=.1:raise ValueError('Synthetic response clock violated')
        if now-self.start_ns<8_000_000_000:
            self.held_pose_cycles+=1;return self.q.copy()
        core=self.modules['execution_core'];fields=[]
        for i,p in enumerate(packets):
            b=bytes.fromhex(p['payload_hex']);lim=core.oa.Motor.get_limit_param(core.TYPES[i])
            fields.append([((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax,
                ((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax,
                (((b[3]&15)<<8)|b[4])*500/4095,((b[5]<<4)|(b[6]>>4))*5/4095,
                (((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax])
        position,velocity,kp,kd,ff=np.asarray(fields).T;old=self.q.copy();new=old.copy()
        for _ in range(12):
            gravity=self.dynamics.gravity(new);denominator=kp+kd/dt
            new=np.divide(kp*position+kd*(velocity+old/dt)+ff-gravity,denominator,out=old.copy(),where=denominator>1e-9)
        self.q=new;self.v=(new-old)/dt;self.torque=self.dynamics.gravity(new)
        return self.q.copy()


def load_scoped_bundle(manifest,p1_review):
    p1_review=Path(p1_review);previous=json.loads((p1_review/'summary.json').read_text())
    if not previous['checks_completed']:raise ValueError('P1 model review incomplete')
    for path,digest in previous['inputs_sha256'].items():
        if sha256(path)!=digest:raise ValueError('P1 input/asset drift: '+path)
    modules=frozen_components(manifest);scene=Path(previous['recording']).parents[2]/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene'
    g,dynamics,registration,_=geometry_bundle(modules,scene)
    seed=Path(previous['recording'])/'owner/readonly_events.jsonl'
    value=proposed_scope(modules,previous['initial_raw'],seed_sha256=sha256(seed),scene_sha256=canonical(previous['inputs_sha256']))
    scope=RuntimeScope(value,modules);g.model.check_q(scope.start[:7])
    guard=RuntimeModelGuard(modules,g,dynamics,scope,previous['historical_support_residual']['maximum_abs_torque_residual_nm'])
    return dict(modules=modules,g=g,dynamics=dynamics,registration=registration,scope=scope,guard=guard,previous=previous)


class WallScenario:
    """Fresh SYNTHETIC scenario, with fixed derived source times, no catch-up."""
    def __init__(self,ticks,session):
        self.ticks=ticks;self.session=session;self.anchor=None;self.index=0;self.entries=[]
    @property
    def finished(self):return self.index==len(self.ticks)
    def __call__(self,now,state):
        if self.anchor is None:self.anchor=now
        event=self.ticks[self.index];origin=self.ticks[0]['tick_ns']
        if now<self.anchor+event['tick_ns']-origin:
            return dict(kind='hold',tick_ns=now,session=self.session,hardware_control=False,execution_eligible=False)
        self.index+=1
        synthetic=dict(event,tick_ns=now,session=self.session,generation=state['generation'],source_mode='separate_synthetic_wall_clock_fixture')
        for name in ('observation_ns','received_ns'):
            if type(event.get(name)) is int:synthetic[name]=self.anchor+event[name]-origin
        synthetic['original_recorded_source']={k:event.get(k) for k in ('session','tick_ns','generation','sequence','row','observation_ns','received_ns')}
        if synthetic['kind']=='action_shadow' and now-synthetic['observation_ns']>POLICY_MAX_AGE_NS:
            synthetic['kind']='hold';synthetic['synthetic_hold_reason']='fixed_derived_source_expired_no_retimestamp'
        self.entries.append(synthetic);return synthetic


def run_scoped_fixture(bundle,output,*,wall_clock=False):
    output=Path(output);output.mkdir(exist_ok=False);scope=bundle['scope'];modules=bundle['modules'];clock=RealClock() if wall_clock else FakeClock()
    bus=FakeBus(scope.start);response=QuasistaticResponse(modules,bundle['dynamics'],scope,clock.wall_ns())
    device=FakeLeftDevice(bus,clock,response_model=response);recorder=BoundedRecorder(output/'runtime_events.jsonl')
    def factory(row):return RuntimeActuationCore(modules,bundle['g'].model,row,bundle['dynamics'],runtime_scope=scope,model_guard=bundle['guard'])
    def review(state):
        sample=dict(q=scope.start[:7],velocity=np.zeros(7),scope_sha256=scope.sha256)
        bundle['guard'].review(sample,dict(feedback=state),scope.start)
        return dict(passed=bool(np.max(np.abs(np.asarray(state['qpos_rad'])-scope.start))<=.003),scope='fake_only')
    owner=RuntimeOwner(device=device,clock=clock,lease_path=output/'owner.lock',recorder=recorder,core_factory=factory,preflight_review=review)
    provider=None;timeline={};error=None;cycle_wall_ms=[];active_cycle_ms=[];derivations=[]
    def step(*args,**kwargs):
        began=time.perf_counter()
        try:return owner.step(*args,**kwargs)
        finally:
            duration=(time.perf_counter()-began)*1000;cycle_wall_ms.append(duration)
            if not owner.closed:active_cycle_ms.append(duration)
    def wait_tick():
        if wall_clock:
            delay=(owner.last_tick+50_500_000-clock.monotonic_ns())/1e9
            if delay>0:time.sleep(delay)
        else:clock.advance(50_000_000)
    try:
        owner.start();response.start_ns=owner.core.start_ns;response.last_ns=owner.core.start_ns
        timeline['startup_began_ns']=owner.core.start_ns
        for _ in range(241):
            wait_tick();step();time.sleep(.001)
            if owner.phase=='READY':break
        if owner.phase!='READY':raise ValueError('Scoped fixture startup incomplete')
        timeline['startup_finished_ns']=clock.wall_ns()
        recording=Path(bundle['previous']['recording'])
        original=[json.loads(x) for x in (recording/'pipeline/buffer/ingress_trace.jsonl').read_text().splitlines()]
        ticks=[x for x in original if x['kind'] in ('hold','action_shadow')]
        if wall_clock:
            scenario=WallScenario(ticks,owner.session)
            provider=ScopedNativeProvider(modules,bundle['g'].model,bundle['registration'],scope,owner.session,event_factory=scenario)
            while not scenario.finished:
                wait_tick();step(provider)
            timeline['policy_fixture_began_ns']=scenario.anchor;derivations=scenario.entries
        else:
            provider=ScopedNativeProvider(modules,bundle['g'].model,bundle['registration'],scope,owner.session)
            anchor=clock.wall_ns()+50_000_000;origin=ticks[0]['tick_ns'];timeline['policy_fixture_began_ns']=anchor
            for event in ticks:
                now=anchor+event['tick_ns']-origin;clock.advance(now-clock.wall_ns())
                # Separate synthetic scenario, not retimestamped hardware input.
                # Original generation0 and times remain in the derivation.
                synthetic=dict(event,tick_ns=now,session=owner.session,generation=owner.generation,
                    source_mode='synthetic_fixture_copied_action_values_not_live_replay')
                for name in ('observation_ns','received_ns'):
                    if type(event.get(name)) is int:synthetic[name]=anchor+event[name]-origin
                synthetic['original_recorded_source']={k:event.get(k) for k in ('session','tick_ns','generation','sequence','row','observation_ns','received_ns')}
                derivations.append(synthetic);provider.offer(synthetic);step(provider);time.sleep(.001)
        timeline['policy_fixture_finished_ns']=clock.wall_ns();owner.request_return()
        timeline['return_began_ns']=clock.wall_ns()+50_000_000
        def return_factory(seed,state,now):return ScopedReturn(scope,seed,state,now)
        for _ in range(401):
            wait_tick();step(provider,return_factory=return_factory);time.sleep(.001)
            if owner.closed:break
        if not owner.closed:raise ValueError('Scoped fixture return deadline exceeded')
        timeline['return_finished_ns']=clock.wall_ns()
    except Exception as exc:error=repr(exc)
    finally:
        if not owner.closed:owner.stop()
    with (output/'synthetic_source_derivation.jsonl').open('x') as f:
        for e in derivations:f.write(json.dumps(record_value(e))+'\n')
    result=owner.summary();result.update(error=error,timeline=timeline,scope_sha256=scope.sha256,
        feedback_model='prescribed_8s_start_then_damped_quasistatic_gravity_not_identified_physical_plant',
        startup_pose_prescribed_cycles=response.held_pose_cycles,physical_startup_or_load_holding_qualified=False,
        model_guard_cycles=bundle['guard'].cycles,minimum_future_brake_bounds_m=bundle['guard'].minimum,
        peak_nominal_model_load_nm=bundle['guard'].peak_load.tolist(),maximum_model_review_cpu_ms=bundle['guard'].maximum_cpu_ms,
        gripper=owner.core.gripper.last if owner.core else None,
        controller_wire_speed_rad_s=owner.core.guard.speed.tolist() if owner.core else None)
    def timing(values):return dict(count=len(values),p50=float(np.median(values)) if values else None,p99=float(np.percentile(values,99)) if values else None,maximum=max(values) if values else None)
    result['fixture_cycle_wall_ms']=dict(**timing(cycle_wall_ms),includes_terminal_stop_cleanup=True,is_not_actual_CAN_realtime_qualification=True)
    result['active_cycle_wall_ms']=dict(**timing(active_cycle_ms),excludes_terminal_stop_cleanup=True)
    result['clock_mode']='real_wall_monotonic_fake_device' if wall_clock else 'logical_clock_fake_device'
    if owner.core:
        result['peak_encoded_nominal_nm']=owner.core.guard.peak_nominal.tolist();result['limiter_events']=owner.core.guard.limited
    with (output/'summary.json').open('x') as f:json.dump(record_value(result),f,indent=2,allow_nan=False)
    return result


def verify_scoped_runtime(manifest,p1_review,output):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    result=dict(schema='pi05_p1b_scoped_controller_v1',passed=False,offline_integration_completed=False,
        hardware_control=False,actual_can_opened=False,actual_can_frames=0,new_inference_requests=0,
        physical_startup_qualified=False,p1_hardware_qualification_passed=False,p2_ready=False,error=None)
    sources=output/'sources';sources.mkdir()
    for name in ['runtime_scope.py','runtime_model_guard.py','scoped_references.py','verify_scoped_runtime.py','test_scoped_runtime.py',
        'runtime_core.py','runtime_owner.py','runtime_fake.py','encode_only.py','persistent_gripper.py','control_clock.py','cartesian_reference.py','p1_reference.py','p1_review.py','main.py']:
        (sources/name).write_bytes((Path(__file__).parent/name).read_bytes())
    try:
        with forbid_hardware_io() as attempts:
            log=io.StringIO();suite=unittest.defaultTestLoader.loadTestsFromNames(['test_scoped_runtime','test_runtime_lifecycle','test_persistent_gripper','test_controller','test_native_can','test_baseline'])
            tests=unittest.TextTestRunner(stream=log,verbosity=2).run(suite);(output/'tests.log').write_text(log.getvalue())
            result.update(tests_run=tests.testsRun,test_failures=len(tests.failures),test_errors=len(tests.errors))
            if not tests.wasSuccessful():raise ValueError('Scoped controller regression failed')
            bundle=load_scoped_bundle(manifest,p1_review)
            (output/'scope.json').write_text(json.dumps(bundle['scope'].value,indent=2))
            (output/'runtime_plan.json').write_text(json.dumps(bundle['scope'].bind_plan(bundle['modules']['plan']),indent=2))
            nominal=run_scoped_fixture(bundle,output/'nominal');result['nominal']=nominal
            result['journal']=verify_journal(output/'nominal/runtime_events.jsonl')
            if nominal['fault'] is not None or nominal['error'] is not None:raise ValueError('Preserved nominal integration failure: '+str(nominal['error'] or nominal['fault']))
            result['dispatch_audit']=audit_fake_dispatch(output/'nominal/runtime_events.jsonl',bundle['modules'],nominal)
            wall_bundle=load_scoped_bundle(manifest,p1_review)
            wall=run_scoped_fixture(wall_bundle,output/'wall_clock',wall_clock=True);result['wall_clock']=wall
            if wall['fault'] is not None or wall['error'] is not None:raise ValueError('Preserved wall-clock failure: '+str(wall['error'] or wall['fault']))
            result['wall_clock_journal']=verify_journal(output/'wall_clock/runtime_events.jsonl')
            result['wall_clock_dispatch_audit']=audit_fake_dispatch(output/'wall_clock/runtime_events.jsonl',wall_bundle['modules'],wall)
            result.update(passed=bool(nominal['phase']=='STOPPED' and nominal['return_completed'] and nominal['disabled_confirmed'] and not attempts),
                offline_integration_completed=True,hardware_io_attempts=attempts,
                physical_limitations=['Startup pose is prescribed by the fixture, so cold-start gravity/friction stability is not tested',
                    'Quasistatic packet response omits inertia and measured friction; no physical tracking/stop claim',
                    'Synthetic scenario copies recorded action values but has a separate clock/session/generation',
                    'Real CAN control cadence, independent stop and operator observation remain required beforeP2'])
    except Exception as exc:result['error']=repr(exc)
    names=['runtime_scope.py','runtime_model_guard.py','scoped_references.py','verify_scoped_runtime.py','test_scoped_runtime.py',
        'runtime_core.py','runtime_owner.py','runtime_fake.py','encode_only.py','persistent_gripper.py','main.py']
    result['source_sha256']={n:sha256(Path(__file__).parent/n) for n in names}
    with (output/'summary.json').open('x') as f:json.dump(record_value(result),f,indent=2,allow_nan=False)
    return result
