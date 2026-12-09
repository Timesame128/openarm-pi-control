"""P1c bounded active observation execution. Native requires a reviewed permit."""
from openarm_control.paths import PACKAGE_ROOT
import copy
import datetime
import json
from pathlib import Path
import time

import numpy as np

from openarm_control.policy.active_policy import ActivePolicyPipeline
from openarm_control.sensing.active_keyboard import ActiveKeyboardPipeline
from openarm_control.sensing.active_keyboard_profile import validate_action_source
from openarm_control.policy.async_worker import AsyncWorker
from openarm_control.runtime.episode_contract import CONTRACT,bind_episode
from openarm_control.runtime.review_inputs import review_directory
from openarm_control.sensing.observations import sha256
from openarm_control.servo.runtime_core import RuntimeActuationCore
from openarm_control.simulation.runtime_fake import FakeBus,FakeLeftDevice
from openarm_control.runtime.runtime_owner import RuntimeOwner
from openarm_control.runtime.runtime_scope import RuntimeScope,proposed_scope,canonical
from openarm_control.runtime.runtime_services import BoundedRecorder,RealClock,record_value,runtime_signal_handlers,runtime_memory_phase
from openarm_control.motion.scoped_references import ScopedNativeProvider,ScopedReturn
from openarm_control.recording.motion_evidence import directed_motion
from openarm_control.policy.limits import POLICY_MAX_AGE_NS
from openarm_control.runtime.task_configuration import validate_task,task_episode,proposed_task_scope,load_runtime_scope,task_policy_frame

PROGRAM_FILES = [
    '__init__.py',
    '__main__.py',
    'cli.py',
    'compat/__init__.py',
    'compat/dora_collection.py',
    'hardware/__init__.py',
    'hardware/can_preflight.py',
    'hardware/feedback_receive.py',
    'hardware/native_can.py',
    'hardware/native_watchdog.py',
    'motion/__init__.py',
    'motion/cartesian_reference.py',
    'motion/control_clock.py',
    'motion/field_model.py',
    'motion/geometry.py',
    'motion/reference.py',
    'motion/runtime_model_guard.py',
    'motion/scoped_references.py',
    'paths.py',
    'policy/__init__.py',
    'policy/active_policy.py',
    'policy/async_worker.py',
    'policy/buffer_binding.py',
    'policy/fresh_buffer.py',
    'policy/ingress.py',
    'policy/limits.py',
    'policy/prediction_timing.py',
    'policy/shadow_pipeline.py',
    'recording/__init__.py',
    'recording/demonstrations.py',
    'recording/execution_journal.py',
    'recording/execution_records.py',
    'recording/motion_evidence.py',
    'recording/render_recorded_pi_pose.py',
    'recording/video_recording.py',
    'runtime/__init__.py',
    'runtime/active_runtime.py',
    'runtime/bundle.py',
    'runtime/review_inputs.py',
    'runtime/episode_contract.py',
    'runtime/grasp_task.py',
    'runtime/runtime_owner.py',
    'runtime/runtime_scope.py',
    'runtime/runtime_services.py',
    'runtime/task_configuration.py',
    'runtime/task_scene_input.py',
    'sensing/__init__.py',
    'sensing/active_keyboard.py',
    'sensing/active_keyboard_input.py',
    'sensing/active_keyboard_profile.py',
    'sensing/keyboard_input.py',
    'sensing/camera_source.py',
    'sensing/observations.py',
    'servo/__init__.py',
    'servo/continuous_support.py',
    'servo/encode_only.py',
    'servo/persistent_gripper.py',
    'servo/runtime_core.py',
    'simulation/__init__.py',
    'simulation/active_stdio_fixture.py',
    'simulation/runtime_fake.py',
    'simulation/runtime_fixture.py',
    'simulation/runtime_references.py',
    'validation/__init__.py',
    'validation/baseline.py',
    'validation/field_diagnostics.py',
]

# Visual task description only. Operator distances remain environment notes;
# they must not become a policy target or a scripted arm approach. Changing
# this source invalidates old prepared-program hashes: retain those snapshots
# as historical qualification evidence and bind a new preparation before any
# later authorized hardware run.
# The current main view contains a second red-cap bottle without the red body
# label. Keep the original labelled target identifiable without coordinates.
PROMPT='Grasp the upright empty water bottle with the red cap and red body label.'


def prepare_active_runtime(manifest,p1_review,pose_state,output,*,task_configuration=None,scene_context=None,keyboard_profile=None):
    if keyboard_profile is not None:
        raise ValueError('Keyboard teleoperation is retired. Use teaching/vr.sh.')
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    from openarm_control.runtime.bundle import load_scoped_bundle
    from openarm_control.motion.runtime_model_guard import RuntimeModelGuard
    p1_review=review_directory(p1_review)
    bundle=load_scoped_bundle(manifest,p1_review);pose=json.loads(Path(pose_state).read_text())
    if not pose['passed'] or pose['control_frames_transmitted']!=0 or pose['final']['motor_status_codes']!=[0]*8:raise ValueError('Require a real disabled query-only pose binding')
    task=validate_task(json.loads(Path(task_configuration).read_text())) if task_configuration is not None else None
    action_source=dict(kind='policy')
    if task is not None:bundle['registration']=task_policy_frame(task,bundle['registration'])
    scene_sha=bundle['scope'].value['scene_sha256']
    if scene_context is not None:
        if task is None:raise ValueError('Task scene requires task configuration')
        from openarm_control.runtime.task_scene_input import apply_task_scene
        scene_sha=apply_task_scene(bundle,scene_context)
    if task is None:
        scope_value=proposed_scope(bundle['modules'],pose['final']['qpos_rad'],seed_sha256=sha256(pose_state),
            scene_sha256=bundle['scope'].value['scene_sha256'],reference_speed_deg_s=.25,return_settle_deadline_s=10.,following_governor=True,continuous_support=True)
    else:
        scope_value=proposed_task_scope(bundle['modules'],bundle['g'].model,bundle['registration'],pose['final']['qpos_rad'],
            seed_sha256=sha256(pose_state),scene_sha256=scene_sha)
    scope=load_runtime_scope(scope_value,bundle['modules'])
    if task is not None:
        for point in task.get('initial_arm_waypoints_raw',[]):
            point=np.asarray(point,float);bundle['g'].model.check_q(bundle['registration'].model_q(point))
            if np.any(point<scope.lower) or np.any(point>scope.upper):raise ValueError('Working pose outside registered task operating range')
    contract=CONTRACT if task is None else task_episode(task,bundle['modules']['plan']['gripper_execution'])
    guard=RuntimeModelGuard(bundle['modules'],bundle['g'],bundle['dynamics'],scope,bundle['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
    sample=dict(q=scope.start[:7],velocity=np.zeros(7),scope_sha256=scope.sha256)
    model=guard.review(sample,dict(feedback=pose['final']),scope.start)
    plan=bind_episode(scope.bind_plan(bundle['modules']['plan']),contract)
    value=dict(schema='pi05_p1c_preparation_v1',passed=True,manifest=str(Path(manifest).resolve()),p1_review=str(Path(p1_review).resolve()),
        pose_state=str(Path(pose_state).resolve()),pose_sha256=sha256(pose_state),scope=scope.value,plan=plan,
        startup_model_review=model,contract=contract,prompt=PROMPT if task is None else task['prompt'],policy_max_age_ns=POLICY_MAX_AGE_NS,
        source_sha256={n:sha256(PACKAGE_ROOT/n) for n in PROGRAM_FILES},hardware_authorized=False,action_source=action_source)
    if task is not None:value.update(schema='pi05_task_preparation_v1',task_configuration=task,execution_kind='task')
    external=[bundle['modules']['root']/s for s in ['ros2_multicam_20261019/camera_io.py','pi_left_libero_contract_20261020/registered_calibration.py','pi_left_adapter_20261019/adapter.py']]
    if task is not None and task['gripper_mode'] in ('supported_bottle','pick_bottle'):
        external.append(bundle['modules']['root']/'pi_left_bottle_supported_v3_20261027_w5jsjod2/contact_control.py')
        external.append(bundle['modules']['root']/'pi_left_libero_contract_20261020/gripper_mapping.py')
    value['external_source_sha256']={str(f):sha256(f) for f in external}
    if scene_context is not None:
        f=Path(scene_context).resolve();value['task_scene_context']=str(f);value['external_source_sha256'][str(f)]=sha256(f)
    sources=output/'sources';sources.mkdir()
    for name in PROGRAM_FILES:
        target=sources/name;target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes((PACKAGE_ROOT/name).read_bytes())
    value['preparation_sha256']=canonical(value)
    (output/'preparation.json').write_text(json.dumps(record_value(value),indent=2,ensure_ascii=False));return value


def load_preparation(path):
    p=json.loads(Path(path).read_text());claimed=p.pop('preparation_sha256')
    if canonical(p)!=claimed:raise ValueError('Preparation identity changed')
    p['preparation_sha256']=claimed
    source=validate_action_source(p)
    if source['kind']=='keyboard' and set(p['source_sha256'])!=set(PROGRAM_FILES):
        raise ValueError('Keyboard preparation must bind every current program source')
    for name,digest in p['source_sha256'].items():
        try:current=sha256(PACKAGE_ROOT/name)
        except FileNotFoundError as exc:
            raise ValueError('Prepared program changed: '+name) from exc
        if current!=digest:raise ValueError('Prepared program changed: '+name)
    for path,digest in p['external_source_sha256'].items():
        if sha256(path)!=digest:raise ValueError('Prepared external source changed: '+path)
    if sha256(p['pose_state'])!=p['pose_sha256']:raise ValueError('Pose binding changed')
    from openarm_control.runtime.bundle import load_scoped_bundle
    from openarm_control.motion.runtime_model_guard import RuntimeModelGuard
    bundle=load_scoped_bundle(p['manifest'],p['p1_review'])
    if p.get('task_scene_context'):
        from openarm_control.runtime.task_scene_input import apply_task_scene
        scene_sha=apply_task_scene(bundle,p['task_scene_context'])
        if scene_sha!=p['scope']['scene_sha256']:raise ValueError('Task scene binding changed')
    if p.get('execution_kind')=='task':
        task=validate_task(p['task_configuration'])
        bundle['registration']=task_policy_frame(task,bundle['registration'])
        expected_contract=task_episode(task,bundle['modules']['plan']['gripper_execution'])
        if source['kind']=='keyboard':expected_contract=dict(expected_contract,action_source=source)
        if expected_contract!=p['contract'] or p['prompt']!=task['prompt']:raise ValueError('Task configuration changed')
        expected=proposed_task_scope(bundle['modules'],bundle['g'].model,bundle['registration'],p['scope']['start_raw'],
            seed_sha256=p['scope']['seed_sha256'],scene_sha256=p['scope']['scene_sha256'])
        if expected!=p['scope']:raise ValueError('Task robot profile differs from registered model')
    elif p['contract']!=CONTRACT:raise ValueError('Commissioning contract changed')
    bundle['scope']=load_runtime_scope(p['scope'],bundle['modules'])
    bundle['guard']=RuntimeModelGuard(bundle['modules'],bundle['g'],bundle['dynamics'],bundle['scope'],bundle['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
    if bind_episode(bundle['scope'].bind_plan(bundle['modules']['plan']),p['contract'])!=p['plan']:raise ValueError('Runtime plan changed')
    return p,bundle


class SyntheticCamera:
    def __init__(self):self.closed=False;self.frames=0
    def read(self):
        self.frames+=1;return time.time_ns()-1_000_000,np.zeros((480,640,3),np.uint8),(640,480)
    def close(self):self.closed=True
    def summary(self):return dict(synthetic=True,frames=self.frames,closed=self.closed)


def pick_observation_encoder(task,model):
    from registered_calibration import RegisteredCalibration
    calibration=RegisteredCalibration();height=task.get('policy_surface_height_m',0.)
    def encode(raw):
        state,_=calibration.state(model,raw);state[2]-=height;return state
    return encode


def next_control_deadline(owner):
    # Provider setup/snapshot may occur AFTER the cycle begins. Schedule after
    # the last actual reference/buffer sample too; never shorten its 50ms
    # interval or rewrite timestamps to fit the nominal cycle start.
    anchor=owner.last_tick
    if owner.last_sample is not None:
        anchor=max(anchor,owner._monotonic_for_wall(owner.last_sample['sampled_ns']))
    return anchor+50_500_000


def wait_for_control_deadline(owner,target,*,sleep=None):
    sleep=time.sleep if sleep is None else sleep
    if owner.native:
        lead=owner.device.idle_feedback_lead_ns()
        if lead:
            before_refresh=(target-lead-owner.clock.monotonic_ns())/1e9
            if before_refresh>0:sleep(before_refresh)
            if owner.clock.monotonic_ns()<target:
                owner.device.refresh_feedback_in_idle(owner.epoch,target)
    remaining=(target-owner.clock.monotonic_ns())/1e9
    if remaining>0:sleep(remaining)


def active_provider_for_step(owner,pipeline,provider,started):
    """Latch keyboard finish before owner.step, including before its first row.

    With no accepted provider segment the owner's existing startup hold is
    the return seed. Never ask an unsampled provider to peek a missing curve.
    """
    hook=getattr(pipeline,'before_step',None)
    if hook is not None:hook()
    if not started or (hook is not None and owner.pending_return and owner.provider is None):return None
    return provider


def disabled_startup_snapshot(owner):
    """Renew measured feedback only at an explicit disabled setup boundary."""
    if (owner.phase != 'PREFLIGHT' or owner.generation != 0
            or owner.enable_may_have_occurred or owner.frames):
        raise ValueError('Startup feedback renewal requires a pre-enable owner')
    if owner.native:
        owner.device.begin_disabled_handshake(owner.epoch)
    return owner._snapshot()


def start_active_owner(owner, pipeline, *, keyboard):
    # Tk imports/window creation must finish before attach establishes a live
    # feedback cache. This runs inside the runner's existing cleanup boundary.
    if keyboard:
        pipeline.prepare_input()
    return owner.start()


@runtime_memory_phase
def run_active_runtime(*,preparation,output,authorization=None,endpoint='ws://127.0.0.1:18901',expected_kind=None,record_main_video=False):
    p,bundle=load_preparation(preparation);native=authorization is not None;contract=p['contract']
    action_source=validate_action_source(p);keyboard=action_source['kind']=='keyboard'
    if native and keyboard:
        raise ValueError('Keyboard teleoperation is retired. Use teaching/vr.sh.')
    if expected_kind is not None and p.get('execution_kind','commissioning')!=expected_kind:raise ValueError('Wrong execution configuration kind')
    output=Path(output);output.mkdir(parents=True,exist_ok=False);scope=bundle['scope'];modules=bundle['modules'];clock=RealClock()
    result=dict(schema='pi05_p1c_active_runtime_v1',passed=False,hardware_control=native,actual_can_frames=0,error=None,
        policy_max_age_ns=POLICY_MAX_AGE_NS,
        right_arm_read=False,right_arm_commanded=False,preparation_sha256=p['preparation_sha256'],plan_sha256=p['plan']['plan_sha256'])
    owner=None;pipeline=None;provider=None;input_error=None;policy_start=None;policy_states=[];encoded_rows=[]
    grasp=None;grasp_channel=None
    if native:
        from openarm_control.hardware.native_can import NativeLeftDevice,NativePermit,native_modules
        a=json.loads(Path(authorization).read_text())
        if a.get('preparation_sha256')!=p['preparation_sha256']:raise PermissionError('Authorization does not bind this prepared program')
        permit=NativePermit(p['plan']['plan_sha256'],authorization=a,scene_sha256=scope.value['scene_sha256']);scope.require_native_binding(a,permit.scene_sha256)
        device=NativeLeftDevice(native_modules(p['manifest']),permit);lease=modules['root']/'left_arm_commissioning/can1-control.lock'
        response=None
    else:
        from openarm_control.runtime.bundle import QuasistaticResponse
        response=QuasistaticResponse(modules,bundle['dynamics'],scope,clock.wall_ns())
        device=FakeLeftDevice(FakeBus(scope.start),clock,response_model=response);lease=output/'fake_owner.lock'
    recorder=BoundedRecorder(output/'runtime_events.jsonl')
    def factory(row):return RuntimeActuationCore(modules,bundle['g'].model,row,bundle['dynamics'],runtime_scope=scope,model_guard=bundle['guard'],episode_contract=contract,source_identity=pipeline.row_source.identity if keyboard else None)
    def review(state):
        if np.max(np.abs(np.asarray(state['qpos_rad'])-scope.start))>.003:raise ValueError('Current disabled pose differs from the reviewed start')
        bundle['guard'].review(dict(q=scope.start[:7],velocity=np.zeros(7),scope_sha256=scope.sha256),dict(feedback=state),scope.start)
        first_refresh=True
        def refresh_preflight():
            nonlocal first_refresh
            if native and first_refresh:device.begin_disabled_handshake(owner.epoch)
            first_refresh=False
            return owner._snapshot()
        if keyboard:
            pipeline.prepare(owner._snapshot,
                             refresh_after_setup=lambda: disabled_startup_snapshot(owner))
        else:
            pipeline.prepare(refresh_preflight)
        return dict(passed=True,scope='reviewed_native_start' if native else 'fake_only',
            plan_sha256=p['plan']['plan_sha256'],scene_sha256=scope.value['scene_sha256'])
    owner=RuntimeOwner(device=device,clock=clock,lease_path=lease,recorder=recorder,core_factory=factory,preflight_review=review)
    synthetic={}
    if not native and not keyboard:
        def worker():
            command=[str(modules['root']/'.venv/bin/python'),'-u',str(PACKAGE_ROOT/'simulation/active_stdio_fixture.py'),'--run',str(output/'pipeline')]
            if p.get('execution_kind')=='task':command+=['--pattern','task_forward']
            return AsyncWorker(command,output/'pipeline/mock_worker.stderr.log')
        synthetic=dict(stream_factory=lambda:{'main':SyntheticCamera(),'left_wrist':SyntheticCamera()},encoder=lambda raw:np.r_[.123,np.zeros(7)],worker_factory=worker,synthetic=True)
    # Geometry is already bound by P1 inputs; use its exact URDF for state mapping.
    geometry=modules['root']/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/geometry/geometry.urdf'
    requests_deferred=bool(p.get('task_configuration',{}).get('initial_arm_waypoints_raw'))
    if keyboard:
        synthetic=dict(stream_factory=lambda:{'main':SyntheticCamera(),'left_wrist':SyntheticCamera()},
            encoder=lambda raw:np.r_[.123,np.zeros(7)],synthetic=True)
        pipeline=ActiveKeyboardPipeline(modules=modules,owner=owner,geometry=geometry,output=output/'pipeline',
            prompt=p['prompt'],profile=action_source['profile'],task_configuration=p['task_configuration'],
            record_main_video=record_main_video,**synthetic)
    else:
        pipeline=ActivePolicyPipeline(modules=modules,owner=owner,geometry=geometry,output=output/'pipeline',prompt=p['prompt'],endpoint=endpoint,max_requests=contract['maximum_requests'],defer_requests=requests_deferred,record_main_video=record_main_video,**synthetic)
    # Construct the IK/reference object while disabled. Activation after READY
    # only releases already parked input threads, before waiting for a tick.
    geometry_governor=None
    if p.get('execution_kind')=='task':
        def geometry_governor(proposal,state):
            return bundle['guard'].velocity_envelope(proposal,state,gripper_reference=owner.core.gripper.reference)
    provider=ScopedNativeProvider(modules,bundle['g'].model,bundle['registration'],scope,owner.session,
        event_factory=pipeline.row_source,geometry_governor=geometry_governor,episode_contract=contract,
        source_identity=pipeline.row_source.identity if keyboard else None)
    if p.get('execution_kind')=='task':
        from openarm_control.runtime.grasp_task import GraspChannel
        grasp_channel=GraspChannel(output)
    if contract['intent_mode'] in ('supported_bottle','pick_bottle'):
        from openarm_control.runtime.grasp_task import GraspTask,PickBottleTask,GraspChannel,contact_mapping
        mapping=contact_mapping(modules)
        if grasp_channel is None:grasp_channel=GraspChannel(output)
        if contract['intent_mode']=='pick_bottle':
            task=p['task_configuration'];height=task.get('policy_surface_height_m',0.)
            if height:pipeline.source.encoder=pick_observation_encoder(task,bundle['g'].model)
            grasp=PickBottleTask(modules,mapping,grasp_channel,bundle['g'].model,bundle['registration'],pipeline.source,
                initial_arm_waypoints=task.get('initial_arm_waypoints_raw'))
            provider.arm_hold_requested=True
        else:grasp=GraspTask(modules,mapping,grasp_channel)
    try:
        with runtime_signal_handlers(owner):
            start_active_owner(owner, pipeline, keyboard=keyboard)
            if response is not None:response.start_ns=owner.core.start_ns;response.last_ns=owner.core.start_ns
            while not owner.closed:
                if owner.phase=='READY' and policy_start is None:
                    pipeline.start();policy_start=clock.wall_ns()
                target=next_control_deadline(owner);wait_for_control_deadline(owner,target)
                if owner.geometry_stop is None and clock.wall_ns()-owner.core.start_ns>contract['maximum_total_s']*1e9:
                    raise ValueError('Configured total runtime exhausted')
                if pipeline.fault() and owner.phase=='RAMPING':raise RuntimeError(pipeline.fault())
                if owner.geometry_stop is not None:
                    pipeline.suspend()
                    if grasp_channel is not None:
                        grasp_channel.publish(dict(phase=owner.phase,session=owner.session,error=owner.fault,
                            geometry_hold_active=True,policy_resume_allowed=False,
                            release_requires_external_support=True))
                        release=grasp_channel.geometry_hold_release
                        if (owner.phase=='GEOMETRY_HOLD' and isinstance(release,dict) and release.get('session')==owner.session
                                and release.get('externally_supported') is True):
                            owner.release_geometry_hold(session=owner.session,externally_supported=True)
                            break
                if owner.phase in ('READY','RUNNING') and policy_start is not None:
                    input_error=input_error or pipeline.fault()
                    if grasp is not None:
                        # No arm return can begin until a supported contact has
                        # ramped its force down and the jaw has reopened.
                        if owner.last_sample is not None and grasp.tick(owner,provider,clock.wall_ns(),policy_start,contract['maximum_policy_s'],input_error):
                            pipeline.suspend();owner.request_return()
                        if requests_deferred and grasp.phase=='APPROACH':
                            pipeline.request_gate.set();requests_deferred=False
                        provider.renewal_enabled=grasp.phase=='APPROACH'
                    elif input_error or clock.wall_ns()-policy_start>=contract['maximum_policy_s']*1e9:
                        pipeline.suspend();owner.request_return()
                def return_factory(seed,state,now):return ScopedReturn(scope,seed,state,now)
                selected_provider=active_provider_for_step(owner,pipeline,provider,policy_start is not None)
                encoded=owner.step(selected_provider,return_factory=return_factory)
                if owner.phase=='RUNNING' and encoded is not None:
                    policy_states.append(copy.deepcopy(owner.last_feedback));encoded_rows.append(encoded)
            result['owner']=owner.summary()
            result['error']=owner.fault
    except Exception as exc:result['error']=repr(exc)
    finally:
        pipeline.suspend()
        if not owner.closed:owner.stop()
        result['owner']=owner.summary()
        try:result['pipeline']=pipeline.close()
        except Exception as exc:result['pipeline_close_error']=repr(exc)
        if grasp_channel is not None:
            if owner.geometry_stop is not None:
                grasp_channel.publish(dict(phase=owner.phase,session=owner.session,error=owner.fault,
                    geometry_hold_active=not owner.closed,disabled_confirmed=owner.disabled_confirmed,
                    policy_resume_allowed=False,release_requires_external_support=True))
            try:grasp_channel.close()
            except Exception as exc:result['grasp_channel_close_error']=repr(exc)
        if native:
            result['actual_can_frames']=device.actual_frames
            result['native_audit']=dict(counts=dict(device.audit.counts),unexpected=device.audit.unexpected,errors=device.audit.can_errors) if device.audit else None
            result['native_feedback_metrics']=getattr(device,'final_feedback_metrics',None)
            result['native_bus_before_close']=getattr(device,'final_bus_status',None)
    q=np.asarray([s['qpos_rad'] for s in policy_states]);references=np.asarray([e['sampled_reference_raw'] for e in encoded_rows])
    ranges=np.ptp(q,axis=0) if len(q) else np.zeros(8);tracking=np.max(np.abs(q-references),axis=0) if len(q) else np.ones(8)
    motion=directed_motion(q,references,[e['reference_source_kind'] for e in encoded_rows])
    result.update(active_feedback_samples=len(q),policy_range_rad=ranges.tolist(),maximum_tracking_error_rad=tracking.tolist(),
        measurable_arm_motion=bool(np.any(ranges[[0,2,3,4,5,6]]>=2*25/65535-1e-10)),input_error=input_error,
        motion_effectiveness=motion,
        scene_contact_authorized=grasp is not None,operator_observation_pending=native,
        grasp_flow=grasp.summary() if grasp is not None else None,
        execution_kind=p.get('execution_kind','commissioning'),episode_contract=contract,action_source=action_source,
        timestamps_and_generations_are_not_promoted_from_readonly=True)
    o=result['owner'];pipe=result.get('pipeline',{})
    input_passed=(pipe.get('input_events',0)>0 and pipe.get('action_samples',0)>2 if keyboard else
        pipe.get('responses',0)>=2 and pipe.get('accepted',0)>=2 and len(pipeline.row_source.rows)>2 and any(r>0 for _,r in pipeline.row_source.rows))
    if keyboard:
        result['keyboard_execution']=dict(input_events=pipe.get('input_events',0),action_samples=pipe.get('action_samples',0),
            dispatched_action_samples=sum(e['reference_source_kind']=='action_shadow' for e in encoded_rows),
            gripper_mode='hold_current',manual_grasp_implemented=False,model_workers_started=pipe.get('model_workers_started'))
    result['passed']=bool(result['error'] is None and not input_error and not o['fault'] and o['disabled_confirmed'] and o['return_completed'] and
        input_passed and not pipe.get('close_errors') and not result.get('pipeline_close_error') and not result.get('grasp_channel_close_error'))
    result['hardware_qualification_pending_operator']=bool(native and result['passed'] and motion['passed'] and np.all(tracking[:7]<=np.deg2rad(.25)))
    if native:
        result['software_and_return_passed']=result['passed']
        result['passed']=bool(result['passed'] and grasp.summary()['completed']) if grasp is not None else result['hardware_qualification_pending_operator']
    (output/'summary.json').write_text(json.dumps(record_value(result),indent=2,allow_nan=False));return result
