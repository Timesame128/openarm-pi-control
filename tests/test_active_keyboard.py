"""Offline keyboard integration. Synthetic observations and fake CAN only.

The real owner and scoped provider dispatch into FakeLeftDevice; the core's
source validator is reused with a deliberately non-hardware packet encoder.
These fixtures are not preparation evidence or native authorizations.
"""
import copy
import io
import json
from pathlib import Path
import queue
import socket
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation
from openarm_control.sensing.active_keyboard import ActiveKeyboardRows, ActiveKeyboardPipeline
from openarm_control.sensing.active_keyboard_input import LocalKeyboardInput, TkKeyboardInput
from openarm_control.sensing.active_keyboard_profile import (validate_keyboard_profile,
    prepared_action_source, validate_action_source, keyboard_bindings, validate_keyboard_event)
from openarm_control.sensing.observations import Observation
from openarm_control.runtime.runtime_scope import canonical
from openarm_control.runtime.task_configuration import task_episode
from openarm_control.runtime.episode_contract import validate_episode, bind_episode
from openarm_control.runtime.runtime_services import FakeClock, BoundedRecorder
from openarm_control.runtime.runtime_owner import RuntimeOwner
from openarm_control.runtime.active_runtime import active_provider_for_step, load_preparation
from openarm_control.motion.scoped_references import ScopedNativeProvider, ScopedReturn
from openarm_control.motion.cartesian_reference import Registration, native_targets
from openarm_control.servo.runtime_core import RuntimeActuationCore
from openarm_control.simulation.runtime_fake import FakeBus, FakeLeftDevice

MS=1_000_000
TASK=dict(schema='pi05_task_configuration_v1',name='offline fixture',prompt='Synthetic fixture only',
    maximum_policy_s=6.,maximum_requests=24,maximum_total_s=60.,gripper_mode='hold_current',finish_behavior='return_to_start')
PROFILE=dict(schema='active_keyboard_profile_v1',input_location='robot_host_local_tk',
    translation_m=.01,yaw_deg=1.,deadman_key=' ',input_timeout_ns=120*MS,
    gripper_mode='hold_current',finish_behavior='return_to_start',input_semantics='held_key_target_offset')
SOURCE=prepared_action_source(PROFILE,TASK)
CONTRACT=dict(task_episode(TASK,{}),action_source=SOURCE)

class Model:
    lower=np.repeat(-3.,7);upper=np.repeat(3.,7)
    def check_q(self,q):return np.asarray(q)
    def fk(self,q):
        t=np.eye(4);t[:3,3]=q[:3];t[:3,:3]=Rotation.from_rotvec(q[3:6]).as_matrix();return t
    def fk_jacobian(self,q):return self.fk(q),np.c_[np.eye(6),np.zeros(6)]

class MemoryRecorder:
    def __init__(self):self.events=[];self.closed=False
    def emit(self,kind,stamp,data):self.events.append((kind,stamp,copy.deepcopy(data)))
    def health(self):pass
    def close(self):self.closed=True

class RowsFixture:
    def __init__(self):
        self.clock=FakeClock(2_000*MS);self.input=LocalKeyboardInput(PROFILE,clock_ns=self.clock.wall_ns)
        self.queue=queue.Queue(maxsize=1);self.recorder=MemoryRecorder();self.session='synthetic_keyboard_fixture';self.sequence=0
        self.rows=ActiveKeyboardRows(self.session,PROFILE,self.input,self.queue,self.recorder,synthetic=True)
        self.rows.bind_ready(self.state('READY'),self.clock.wall_ns())
    def state(self,phase='RUNNING'):
        n=self.clock.wall_ns()
        return dict(session=self.session,generation=1,phase=phase,motor_status_codes=[1]*8,
            interface='can1',owner='openarm_left_runtime',timestamp_ns=n-MS,axis_timestamp_ns=[n-MS]*8,
            qpos_rad=[0.]*7+[.5],qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8)
    def observation(self,sequence=None,stamp=None,received=None,**changes):
        self.sequence=self.sequence+1 if sequence is None else sequence
        sequence=self.sequence
        n=self.clock.wall_ns();stamp=n-MS if stamp is None else stamp
        value=dict(session=self.session,sequence=sequence,generation=1,observation_ns=stamp,
            created_ns=stamp,input_path=Path('synthetic-not-a-real-file'),payload_sha256='0'*64,
            prompt='Synthetic fixture only',source_mode='synthetic_protocol_fixture');value.update(changes)
        self.queue.put_nowait((Observation(**value),n if received is None else received))
    def sample(self,advance=50*MS):
        self.clock.advance(advance);return self.rows(self.clock.wall_ns(),self.state())
    def ready(self):
        self.observation();self.sample();return self
    def press(self):
        self.clock.advance(MS);self.input.receive('key_down',' ');self.input.receive('key_down','w')
    def active(self):self.ready();self.press();return self.sample()

class KeyboardTests(unittest.TestCase):
    def setUp(self):
        self.no_socket=patch.object(socket,'socket',side_effect=AssertionError('No sockets in keyboard offline tests'));self.no_socket.start()
    def tearDown(self):self.no_socket.stop()
    def test_explicit_profile_and_task_scope(self):
        for name in PROFILE:
            p=dict(PROFILE);p.pop(name)
            with self.assertRaises(ValueError):validate_keyboard_profile(p,TASK)
        for change in ({'gripper_mode':'pick_bottle'},{'initial_arm_waypoints_raw':[[0.]*7]}, {'finish_behavior':'disable'}):
            with self.assertRaises(ValueError):validate_keyboard_profile(PROFILE,dict(TASK,**change))
        for name,value in [('translation_m',0),('translation_m',.051),('yaw_deg',30),('input_timeout_ns',True),('deadman_key','w')]:
            with self.assertRaises(ValueError):validate_keyboard_profile(dict(PROFILE,**{name:value}),TASK)
    def test_physical_units_convert_exactly_once(self):
        reg=Registration(np.eye(4),np.eye(4),np.ones(7),np.zeros(7));b=keyboard_bindings(PROFILE)
        t=native_targets(np.eye(4),b['w'],reg)
        self.assertAlmostEqual(t['base_tcp_target'][0,3],.01)
        yaw=native_targets(np.eye(4),b['j'],reg)
        self.assertAlmostEqual(abs(Rotation.from_matrix(yaw['base_tcp_target'][:3,:3]).as_rotvec()[2]),np.deg2rad(1.))
        self.assertNotIn('g',b);self.assertNotIn('h',b)
    def test_prepared_source_episode_and_hash_binding(self):
        p=dict(execution_kind='task',task_configuration=TASK,action_source=SOURCE,contract=CONTRACT)
        self.assertEqual(validate_action_source(p),SOURCE);validate_episode(CONTRACT)
        base=dict(plan_sha256='base',home_raw=[0.]*8)
        policy=task_episode(TASK,{})
        self.assertNotEqual(bind_episode(base,policy)['plan_sha256'],bind_episode(base,CONTRACT)['plan_sha256'])
        for change in ({'action_source':{'kind':'policy'}},{'contract':policy},{'action_source':dict(SOURCE,profile_sha256='x'*64)}):
            with self.assertRaises(ValueError):validate_action_source(dict(p,**change))
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'p.json';p['preparation_sha256']=canonical(p);p['action_source']=dict(SOURCE,profile=dict(PROFILE,translation_m=.02));path.write_text(json.dumps(p))
            with self.assertRaisesRegex(ValueError,'identity changed'):load_preparation(path)
    def test_policy_default_remains_unmodified(self):
        self.assertEqual(validate_action_source({}),{'kind':'policy'})
        validate_episode(task_episode(TASK,{}))
        validate_keyboard_event(dict(kind='hold'),{},None,None)
    def test_hold_and_action_identity_tampering(self):
        f=RowsFixture();action=f.active()
        for kind in ('hold','action_shadow'):
            event=dict(action,kind=kind,reason='keyboard_neutral' if kind=='hold' else 'active')
            validate_keyboard_event(event,f.state(),canonical(PROFILE),f.rows.identity)
            for key,value in [('session','foreign'),('generation',0),('generation',2),('source_epoch',0),('source_epoch',99),
                    ('keyboard_profile_sha256','1'*64),('source_kind','policy'),('hardware_control',True),('execution_eligible',True)]:
                with self.assertRaises(ValueError):validate_keyboard_event(dict(event,**{key:value}),f.state(),canonical(PROFILE),f.rows.identity)
            with self.assertRaises(ValueError):validate_keyboard_event(event,f.state(),None,None)
    def test_actual_receipt_is_not_observation_timestamp(self):
        f=RowsFixture().ready();f.press();raw=f.clock.wall_ns();f.clock.advance(2*MS);f.observation(None)
        event=f.sample()
        self.assertEqual(event['received_ns'],event['tick_ns']);self.assertLess(raw,event['observation_ns'])
        self.assertEqual(event['keyboard_key_received_ns'],raw)
        self.assertFalse(event['hardware_control']);self.assertFalse(event['execution_eligible'])
    def test_raw_events_saved_before_pending_clear(self):
        f=RowsFixture();f.active()
        received=[e for k,_,e in f.recorder.events if k=='keyboard_input_received']
        self.assertEqual([e['event']['key'] for e in received],[' ','w'])
        self.assertEqual(f.rows.keys.pending_events,[])
        self.assertTrue(all('raw_received_ns' in e and 'consumed_ns' in e for e in received))
    def test_release_rearm_and_autorepeat(self):
        f=RowsFixture();self.assertEqual(f.active()['kind'],'action_shadow')
        f.observation();f.clock.advance(MS);f.input.receive('key_up',' ')
        self.assertEqual(f.sample()['reason'],'keyboard_deadman_released')
        f.observation(None);f.clock.advance(MS);f.input.receive('key_down',' ');f.input.receive('key_down','w')
        self.assertNotEqual(f.sample()['kind'],'action_shadow') # held w autorepeat is ignored
        f.observation(None);f.clock.advance(MS);f.input.receive('key_up','w');f.input.receive('key_down','w')
        self.assertEqual(f.sample()['kind'],'action_shadow')
    def test_focus_loss_and_timeout_require_new_edges(self):
        for focus in (False,True):
            f=RowsFixture();f.active();f.observation();f.clock.advance(MS)
            if focus:f.input.receive('focus_lost')
            event=f.sample(50*MS if focus else 121*MS)
            self.assertNotEqual(event['kind'],'action_shadow')
            f.observation(None);f.clock.advance(MS);f.input.receive('heartbeat');f.input.receive('key_down',' ');f.input.receive('key_down','w')
            self.assertNotEqual(f.sample()['kind'],'action_shadow')
            f.observation(None);f.clock.advance(MS)
            for k in (' ','w'):f.input.receive('key_up',k)
            for k in (' ','w'):f.input.receive('key_down',k)
            self.assertEqual(f.sample()['kind'],'action_shadow')
    def test_gripper_rejected_and_remaining_batch_audited(self):
        f=RowsFixture().ready();f.clock.advance(MS);f.input.receive('key_down','g');f.input.receive('key_down',' ');f.input.receive('key_down','w')
        self.assertEqual(f.sample()['reason'],'keyboard_gripper_rejected')
        self.assertEqual(f.rows.rejected_input_events,2)
        self.assertEqual(len([k for k,_,_ in f.recorder.events if k=='keyboard_input_discarded']),2)
    def test_before_ready_and_old_epoch_backlog_not_replayed(self):
        f=RowsFixture();f.press();f.observation();f.sample()
        self.assertEqual(f.rows.action_count,0);self.assertGreater(f.rows.rejected_input_events,0)
    def test_cached_snapshot_exact_150ms_gate(self):
        f=RowsFixture();f.active();o=f.rows.observation
        f.clock.wall=o.observation_ns+150*MS;f.input.receive('heartbeat')
        self.assertEqual(f.rows(f.clock.wall_ns(),f.state())['kind'],'action_shadow')
        f.clock.advance(1)
        self.assertEqual(f.rows(f.clock.wall_ns(),f.state())['reason'],'keyboard_observation_stale')
    def test_post_cutoff_key_is_deferred_without_restamping(self):
        f=RowsFixture().ready();cutoff=f.clock.wall_ns()+50*MS;f.clock.advance(51*MS);f.press()
        receipt=f.clock.wall_ns();event=f.rows(cutoff,f.state())
        self.assertNotEqual(event['kind'],'action_shadow');self.assertEqual(len(f.rows.deferred_inputs),2)
        f.observation()
        self.assertEqual(f.sample()['kind'],'action_shadow');self.assertEqual(f.rows.last_key_received_ns,receipt)
    def test_post_cutoff_camera_is_deferred_without_restamping(self):
        f=RowsFixture().ready();cutoff=f.clock.wall_ns()+50*MS;f.clock.advance(51*MS);f.observation(None)
        f.rows(cutoff,f.state());self.assertIsNotNone(f.rows.deferred_observation)
        f.sample();self.assertEqual(f.rows.observation.sequence,2)
    def test_corrupt_future_camera_is_not_deferred(self):
        f=RowsFixture().ready();f.clock.advance(MS);f.observation(None,received=f.clock.wall_ns()+1_000*MS)
        self.assertEqual(f.sample()['reason'],'keyboard_input_fault');self.assertIsNone(f.rows.deferred_observation)
    def test_corrupt_future_input_latches_fault(self):
        f=RowsFixture().ready();f.press();envelope=f.input.queue.get_nowait();envelope['event']['received_ns']+=10_000*MS;f.input.queue.put_nowait(envelope)
        self.assertEqual(f.sample()['reason'],'keyboard_input_fault')
    def test_delayed_tk_release_after_heartbeat_and_sample(self):
        f=RowsFixture();f.active();f.observation();f.clock.advance(MS);raw=f.clock.wall_ns()
        f.clock.advance(MS);f.input.receive('heartbeat');f.sample()
        f.clock.advance(MS);f.input.receive('key_up','w',received_ns=raw);f.observation(None)
        self.assertEqual(f.sample()['reason'],'keyboard_neutral');self.assertIsNone(f.rows.error)
        self.assertEqual(f.rows.last_key_received_ns,raw)
    def test_timestamped_before_cutoff_but_enqueued_after_sample(self):
        f=RowsFixture();f.active();f.observation();f.clock.advance(MS);f.input.receive('key_up','w');item=f.input.queue.get_nowait()
        f.sample();f.input.queue.put_nowait(item);f.observation(None)
        self.assertEqual(f.sample()['reason'],'keyboard_neutral');self.assertIsNone(f.rows.error)
    def test_wrong_owner_and_observation_generation(self):
        f=RowsFixture().ready()
        for change in ({'session':'foreign'},{'generation':2},{'motor_status_codes':[0]*8}):
            with self.assertRaises(ValueError):f.rows(f.clock.wall_ns()+50*MS,dict(f.state(),**change))
        f.observation(None,generation=0)
        self.assertEqual(f.sample()['reason'],'keyboard_input_fault')
    def test_no_file_io_sleep_or_producer_lock_on_tick(self):
        f=RowsFixture();f.active()
        # A producer-owned lock, if introduced, must not be acquired by reset.
        f.input.lock=threading.Lock();f.input.lock.acquire()
        with patch('builtins.open',side_effect=AssertionError('tick I/O')),patch('time.sleep',side_effect=AssertionError('tick sleep')):
            f.rows.suspend(f.clock.wall_ns());self.assertEqual(f.sample()['reason'],'keyboard_suspended')
        f.input.lock.release()
    def test_stop_is_latched_without_destroying_window(self):
        f=RowsFixture();f.active();f.input.receive('stop')
        self.assertTrue(f.input.finish.is_set());self.assertFalse(f.input.closed.is_set())
        self.assertEqual(f.sample()['reason'],'keyboard_stop_latched')
    def test_live_keyboard_profile_retired(self):
        from openarm_control import cli
        args=['openarm-control','prepare-task-runtime','--p1-review','review','--pose-state','pose',
            '--output','out','--task','task','--keyboard-profile','profile']
        with patch('sys.argv',args),patch('sys.stderr',new_callable=io.StringIO):
            with self.assertRaises(SystemExit):cli.main()
        from openarm_control.runtime import active_runtime as runtime
        with self.assertRaisesRegex(ValueError, "retired"):
            runtime.prepare_active_runtime(None,None,None,None,keyboard_profile=Path("profile"))
        with patch.object(runtime,"load_preparation",return_value=({"contract":{}},{})), \
             patch.object(runtime,"validate_action_source",return_value={"kind":"keyboard"}):
            with self.assertRaisesRegex(ValueError,"retired"):
                runtime.run_active_runtime(preparation="old",output="unused",authorization="unused")
        with patch('sys.argv',['openarm-control','run-task-runtime','--preparation','p','--output','o','--authorization','a','--keyboard-profile','profile']),patch('sys.stderr',new_callable=io.StringIO):
            with self.assertRaises(SystemExit):cli.main()

class PipelineTests(unittest.TestCase):
    def test_terminal_audit_failures_still_close_ui_and_preserve_error(self):
        for failure in ('emit','close'):
            with self.subTest(failure=failure),tempfile.TemporaryDirectory() as d:
                pipeline=ActiveKeyboardPipeline.__new__(ActiveKeyboardPipeline)
                pipeline.clock=lambda:1;pipeline.stop=threading.Event();pipeline.thread=None
                pipeline.error=None;pipeline.synthetic=True;pipeline.output=Path(d);pipeline.published=0
                pipeline.input=LocalKeyboardInput(PROFILE,clock_ns=lambda:1)
                pipeline.row_source=SimpleNamespace(suspend=lambda now:None,error=None,summary=lambda:{})
                pipeline.source=SimpleNamespace(close=lambda:None,video_summary=None)
                recorder=MemoryRecorder()
                if failure=='emit':recorder.emit=lambda *a:(_ for _ in ()).throw(RuntimeError('injected terminal audit error'))
                else:recorder.close=lambda:(_ for _ in ()).throw(RuntimeError('injected recorder close error'))
                pipeline.recorder=recorder
                result=pipeline.close()
                self.assertTrue(pipeline.input.closed.is_set())
                self.assertEqual(len(result['close_errors']),1)
                self.assertIn('injected',result['close_errors'][0])
                self.assertTrue((Path(d)/'summary.json').is_file())

    def test_prepare_park_start_close_without_model_or_device(self):
        from openarm_control.sensing import active_keyboard as module
        calls=[];clock=FakeClock();state=dict(session='synthetic_pipeline',generation=0,
            phase='PREFLIGHT',motor_status_codes=[0]*8)
        owner=SimpleNamespace(session=state['session'],mailbox=SimpleNamespace(snapshot=lambda **kw:dict(state)))
        class Input(LocalKeyboardInput):
            def close(self):calls.append('ui_close');super().close()
        class Camera:
            def __init__(self,**kwargs):
                self.streams={name:SimpleNamespace(read=lambda:(clock.wall_ns(),None,None)) for name in ('main','left_wrist')}
                self.video_summary=None
            def start(self):calls.append('camera_start')
            def publish_once(self):return None
            def close(self):
                self_assert.assertFalse(pipeline.input.closed.is_set())
                calls.append('camera_close')
        self_assert=self
        with tempfile.TemporaryDirectory() as d,patch.object(module,'OwnerCameraSource',Camera),patch('openarm_control.policy.async_worker.AsyncWorker',side_effect=AssertionError('No model worker')),patch.object(socket,'socket',side_effect=AssertionError('No device')):
            pipeline=ActiveKeyboardPipeline(modules={'root':Path(d)},owner=owner,geometry=Path(d)/'unused',
                output=Path(d)/'pipeline',prompt='synthetic',profile=PROFILE,task_configuration=TASK,
                input_factory=Input,synthetic=True,clock_ns=clock.wall_ns)
            pipeline.prepare(lambda:dict(state));self.assertTrue(pipeline.parked.is_set());self.assertFalse(pipeline.run_gate.is_set())
            state.update(generation=1,phase='READY',motor_status_codes=[1]*8);pipeline.start()
            result=pipeline.close()
            self.assertEqual(result['model_workers_started'],0);self.assertEqual(result['ordinary_CAN_readers_opened_by_pipeline'],0)
            self.assertTrue(result['source_is_synthetic']);self.assertEqual(result['close_errors'],[])
            self.assertFalse(pipeline.thread.is_alive());self.assertFalse(pipeline.recorder.thread.is_alive())
            self.assertEqual(calls,['camera_start','camera_close','ui_close'])


class FakeScope:
    start=np.r_[np.zeros(7),.5];speed=np.repeat(np.deg2rad(1.),7);acceleration=np.repeat(np.deg2rad(2.),7)
    lower=np.repeat(-1.,7);upper=np.repeat(1.,7);j2_anchor=0.;sha256='synthetic_scope_not_authorization'
    value=dict(schema='pi05_robot_task_scope_v1',reference_envelope_rad=[.5]*7)

class FakeCore:
    """Source validation is production code. Encoding is intentionally synthetic."""
    def __init__(self,row,identity):
        self.runtime_scope=FakeScope();self.session=row['feedback']['session'];self.plan=dict(home_raw=self.runtime_scope.start.tolist())
        self.start_ns=row['timestamp_ns'];self.support_ready=True;self.handoff=None;self.fault=None
        self.keyboard_profile_sha256=canonical(PROFILE);self.source_identity=identity
        self.gripper=SimpleNamespace(request_local_hold=lambda reason:None);self.samples=[]
    def packets(self,q):return [dict(motor_id=i+1,payload_hex='00'*8,decoded_kp=0.,decoded_kd=0.,decoded_position_rad=float(v)) for i,v in enumerate(q)]
    def preload(self,state):return self.packets(self.plan['home_raw'])
    def encode(self,sample,row):
        RuntimeActuationCore._validate_source(self,sample,row);self.samples.append(copy.deepcopy(sample))
        return dict(packets=self.packets(np.r_[sample['q'],.5]),age_s=9.,reference_source_kind=sample['source_kind'])

class DispatchTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.clock=FakeClock();self.rec=BoundedRecorder(Path(self.tmp.name)/'owner.jsonl',capacity=2048)
        self.device=FakeLeftDevice(FakeBus(FakeScope.start),self.clock)
        self.owner=RuntimeOwner(device=self.device,clock=self.clock,lease_path=Path(self.tmp.name)/'fake.lock',recorder=self.rec,
            core_factory=lambda row:FakeCore(row,self.rows.identity),preflight_review=lambda state:dict(passed=True,scope='fake_only'))
        # Deterministic fake watchdog; these tests do not qualify a real watchdog.
        self.owner.watchdog=SimpleNamespace(start=lambda:None,beat=lambda:None,health=lambda:None,finish=lambda confirmed:None)
        self.input=LocalKeyboardInput(PROFILE,clock_ns=self.clock.wall_ns);self.observations=queue.Queue(maxsize=1)
        self.rows=ActiveKeyboardRows(self.owner.session,PROFILE,self.input,self.observations,MemoryRecorder(),synthetic=True)
        self.owner.start();self.clock.advance(50*MS);self.owner.step();self.assertEqual(self.owner.phase,'READY')
        self.rows.bind_ready(self.owner.last_feedback,self.clock.wall_ns())
        self.provider=ScopedNativeProvider({},Model(),Registration(np.eye(4),np.eye(4),np.ones(7),np.zeros(7)),FakeScope(),self.owner.session,
            event_factory=self.rows,episode_contract=CONTRACT,source_identity=self.rows.identity)
        self.pipeline=ActiveKeyboardPipeline.__new__(ActiveKeyboardPipeline)
        self.pipeline.input=self.input;self.pipeline.owner=self.owner;self.pipeline.row_source=self.rows
        self.pipeline.clock=self.clock.wall_ns;self.pipeline.stop=threading.Event()
        self.no_socket=patch.object(socket,'socket',side_effect=AssertionError('Offline fake only'));self.no_socket.start()
    def tearDown(self):
        self.no_socket.stop()
        if not self.owner.closed:self.owner.stop()
        self.owner.lease.release()  # Release only this synthetic test lease, never a real owner.
        self.tmp.cleanup()
    def tick(self):
        self.clock.advance(50*MS);p=active_provider_for_step(self.owner,self.pipeline,self.provider,True)
        return self.owner.step(p,return_factory=lambda seed,state,now:ScopedReturn(FakeScope(),seed,state,now))
    def observation(self,seq):
        n=self.clock.wall_ns();o=Observation(self.owner.session,seq,1,n-MS,n,Path('synthetic'), '0'*64,'offline','synthetic_protocol_fixture')
        self.observations.put_nowait((o,n))
    def test_owner_provider_actions_holds_and_controlled_return(self):
        self.observation(1);self.tick();self.clock.advance(MS);self.input.receive('key_down',' ');self.input.receive('key_down','w')
        self.assertEqual(self.tick()['reference_source_kind'],'action_shadow')
        self.assertGreater(self.device.fake_frames,0);self.assertEqual(self.owner.core.samples[-1]['buffer_event']['source_kind'],'keyboard')
        self.input.receive('stop');before=len(self.owner.core.samples);self.tick()
        self.assertEqual(self.owner.phase,'BRAKING');self.assertTrue(self.provider.closed)
        self.assertNotIn('buffer_event',self.owner.core.samples[before]);self.assertEqual(self.device.disable_calls,0)
        for _ in range(110):
            if self.owner.closed:break
            self.tick()
        self.assertTrue(self.owner.return_completed);self.assertTrue(self.owner.disabled_confirmed)
        self.assertFalse(self.owner.summary()['hardware_control']);self.assertEqual(self.owner.summary()['actual_can_frames'],0)
    def test_first_tick_escape_returns_from_prepared_hold_without_provider_row(self):
        self.input.receive('stop');self.tick()
        self.assertIsNone(self.provider.planner.segment);self.assertEqual(self.rows.command_count,0)
        self.assertEqual(self.owner.phase,'BRAKING');self.assertIsNone(self.owner.fault);self.assertEqual(self.device.disable_calls,0)
        np.testing.assert_array_equal(self.owner.return_reference.q0,FakeScope.start[:7])
        audit=[v for kind,stamp,v in self.rows.recorder.events if kind=='keyboard_finish_requested']
        self.assertEqual(len(audit),1);self.assertEqual(audit[0]['received_ns'],self.input.finish_receipt_ns)
        self.assertFalse(self.input.closed.is_set())
    def test_provider_rejects_foreign_hold_before_dispatch(self):
        event=dict(kind='hold',reason='keyboard_neutral',source_kind='keyboard',tick_ns=self.clock.wall_ns()+50*MS,
            session=self.owner.session,generation=2,source_epoch=self.rows.epoch,keyboard_profile_sha256=canonical(PROFILE),hardware_control=False,execution_eligible=False)
        self.provider.event_factory=lambda now,state:event
        frames=self.device.fake_frames
        with self.assertRaisesRegex(ValueError,'identity'):self.tick()
        self.assertEqual(self.device.fake_frames,frames)
    def test_core_rejects_forged_hold_in_policy_episode(self):
        core=self.owner.core;core.keyboard_profile_sha256=None
        sample=self.owner.hold_sample();sample['buffer_event']=dict(kind='hold',source_kind='keyboard',reason='keyboard_neutral')
        with self.assertRaisesRegex(ValueError,'not bound'):core.encode(sample,dict(feedback=self.owner.last_feedback))
    def test_feedback_100ms_still_enforced(self):
        self.device.stale=True;frames=self.device.fake_frames
        with self.assertRaisesRegex(ValueError,'Feedback expired'):self.tick()
        self.assertEqual(self.owner.phase,'STOP_UNCONFIRMED');self.assertFalse(self.owner.disabled_confirmed)
        self.assertIsNotNone(self.owner.lease.file);self.assertTrue(self.owner.closed)
        self.assertGreater(self.device.disable_calls,0);self.assertEqual(self.device.fake_frames,frames)

if __name__=='__main__':unittest.main()
