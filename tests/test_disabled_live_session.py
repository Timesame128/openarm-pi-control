"""All live boundaries are fakes; prohibit sockets, legacy import and Tk windows."""
import builtins
import copy
from dataclasses import replace
import json
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from openarm_control.sensing import disabled_live_session as live
from openarm_control.sensing.observations import publish_snapshot


def fixture_feedback(session, stamp):
    return dict(owner='openarm_left_runtime', interface='can1', session=session,
                generation=0, phase='disabled_readonly', motor_status_codes=[0]*8,
                hardware_control=False, execution_eligible=False,
                joint_order=['motor_'+str(i) for i in range(1,9)],
                provenance='native_kernel_timestamp_can1', timestamp_ns=stamp,
                axis_timestamp_ns=[stamp]*8, qpos_rad=[0.]*8,
                qvel_rad_s=[0.]*8, qtorque_nm=[0.]*8)


class Harness:
    def __init__(self, root):
        self.root=root
        self.fail_start=self.fail_camera=self.fail_publish=self.fail_gui=None
        self.fail_owner_close=self.fail_camera_close=None
        self.no_snapshots=False
        self.owner_fault=None
        self.camera_closed=self.owner_closed=0
        self.offset=0.
        self.last_gui_duration=None
        self.ready_change={}
        self.feedback_change={}
        self.query_change={}
        self.gui_hook=None
        self.gui_result_change={}
        self.validation_hook=None
        self.dep=live.Dependencies(prepare=self.prepare, gui=self.gui, monotonic=self.monotonic)

    def monotonic(self):
        return time.monotonic()+self.offset

    def prepare(self, options):
        return dict(root=self.root, owner_factory=self.owner_factory, camera_factory=self.camera_factory,
                    evidence=dict(mode='offline_dependency_injection_no_devices'))

    def owner_factory(self, manifest, output, session):
        h=self
        class Owner:
            stop=threading.Event()
            def start(self):
                h.owner=self
                self.output=output;self.session=session
                output.mkdir()
                self.feedback=fixture_feedback(session,time.time_ns())
                self.feedback.update(h.feedback_change)
                (output/'feedback_latest.json').write_text(json.dumps(self.feedback),encoding='utf-8')
                live.write_json(output/'fixture_marker.json',{'offline':True})
                event=dict(kind='native_readonly_feedback',data=dict(feedback=self.feedback))
                (output/'readonly_events.jsonl').write_text(json.dumps(event)+'\n',encoding='utf-8')
                if h.fail_start:raise RuntimeError(h.fail_start)
                return dict(ready=True,session=session,feedback_file=str(output/'feedback_latest.json')) | h.ready_change
            def fault(self):return h.owner_fault
            def close(self):
                h.owner_closed+=1
                if h.fail_owner_close:raise RuntimeError(h.fail_owner_close)
                query=dict(schema='pi05_readonly_publisher_v1',passed=True,session=self.session,
                           error=None,close_errors=[],can_opened=True,hardware_control=False,
                           execution_eligible=False,distinct_snapshots=10,
                           frame_audit=dict(counts=dict(state_query=80,mode_query=8),unexpected=[],can_errors=[]),
                           control_frames_transmitted=0,initial=self.feedback,final=self.feedback)
                query.update(h.query_change)
                live.write_json(output/'summary.json',query)
                return query
        return Owner()

    def camera_factory(self, **kwargs):
        h=self
        class Camera:
            sequence=0
            def start(self):
                if h.fail_camera:raise RuntimeError(h.fail_camera)
            def publish_once(self):
                if h.fail_publish:raise RuntimeError(h.fail_publish)
                if h.no_snapshots:return None
                self.sequence+=1
                f=kwargs['feedback_reader']()
                return publish_snapshot(kwargs['directory'],session=kwargs['session'],sequence=self.sequence,
                    generation=f['generation'],prompt=kwargs['prompt'],
                    main_frame=(time.time_ns(),np.zeros((16,16,3),np.uint8)),
                    wrist_frame=(time.time_ns(),np.zeros((16,16,3),np.uint8)),
                    state_timestamp_ns=f['timestamp_ns'],model_state=np.zeros(8),raw_motor_rad=f['qpos_rad'])
            def close(self):
                h.camera_closed+=1
                if h.fail_camera_close:raise RuntimeError(h.fail_camera_close)
        return Camera()

    def gui(self, profile, observations, feedback, output, *, duration_s, source_fault, start_sources):
        self.last_gui_duration=duration_s
        start_sources()
        if self.gui_hook:self.gui_hook(source_fault)
        problem=source_fault()
        if problem:raise RuntimeError(problem)
        if self.fail_gui:raise RuntimeError(self.fail_gui)
        output.mkdir()
        result=dict(complete=True,termination='stop',keyboard_events=0,
                    executed_actions=0,training_ready=False,fixture=True)
        result.update(self.gui_result_change)
        live.write_json(output/'summary.json',result)
        (output/'events.jsonl').write_text('',encoding='utf-8')
        return result


class LiveSessionTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.root=Path(self.temp.name)
        self.h=Harness(self.root)
        self.options=SimpleNamespace(duration_s=5.,translation_m=.01,yaw_deg=1.,
            deadman_key='space',input_timeout_ns=100_000_000,prompt='Offline fixture only',
            output=self.root/'run',manifest=self.root/'manifest.json',geometry=self.root/'geometry.urdf',
            legacy_directory=self.root/'legacy',manifest_sha256='0'*64,geometry_sha256='0'*64)
        self.socket_patch=patch.object(socket,'socket',side_effect=AssertionError('No sockets in offline suite'))
        self.socket_patch.start()
        self.import_patch=patch.object(live.importlib,'import_module',side_effect=AssertionError('No legacy imports in fake run'))
        self.import_patch.start()
    def tearDown(self):
        self.import_patch.stop();self.socket_patch.stop();self.temp.cleanup()
    def run_it(self):return live.run_session(self.options,dependencies=self.h.dep)

    def test_successful_fixture_has_real_saved_timestamp_join_and_audit(self):
        r=self.run_it()
        self.assertTrue(r['passed'],r)
        self.assertTrue(r['dependency_injected'])
        self.assertEqual(r['audit']['control_frames_transmitted'],0)
        self.assertEqual(r['capture_validation']['exact_state_joins'],r['producer_snapshots'])
        self.assertEqual(r['keyboard']['keyboard_events'],0)
        self.assertFalse(r['training_ready'])
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(1,1))
        self.assertIn('owner/readonly_events.jsonl',r['evidence_sha256'])
        self.assertTrue(self.h.owner.stop.is_set())

    def test_nonfinite_or_out_of_bounds_duration_opens_nothing(self):
        for duration in (float('nan'),float('inf'),-1,0,31,True,'2'):
            self.options.duration_s=duration
            with self.subTest(duration=duration),self.assertRaises(ValueError):self.run_it()
        self.assertFalse(self.options.output.exists())
        self.assertEqual(self.h.owner_closed,0)

    def test_invalid_profile_precedes_preparation(self):
        self.options.input_timeout_ns=0
        with self.assertRaises(ValueError):self.run_it()
        self.assertFalse(self.options.output.exists())

    def test_existing_output_not_changed(self):
        self.options.output.mkdir();p=self.options.output/'keep';p.write_text('original')
        with self.assertRaises(FileExistsError):self.run_it()
        self.assertEqual(p.read_text(),'original')

    def test_startup_failure_closes_owner(self):
        self.h.fail_start='start failed'
        r=self.run_it()
        self.assertFalse(r['passed']);self.assertIn('start failed',r['error'])
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(1,0))

    def test_owner_readiness_session_identity_mismatch(self):
        self.h.ready_change={'session':'foreign'}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('identity mismatch',r['error'])
        self.assertEqual(self.h.camera_closed,0)

    def test_owner_readiness_path_mismatch(self):
        self.h.ready_change={'feedback_file':str(self.root/'foreign.json')}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('identity mismatch',r['error'])

    def test_enabled_feedback_is_rejected_without_camera_start(self):
        self.h.feedback_change={'motor_status_codes':[1]*8}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('disabled',r['error'])
        self.assertEqual(self.h.camera_closed,0)

    def test_generation_is_not_promoted(self):
        self.h.feedback_change={'generation':1}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('generation',r['error'])

    def test_owner_exit_aborts(self):
        self.h.owner_fault='owner exited'
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('owner exited',r['error'])
        self.assertEqual(self.h.owner_closed,1)

    def test_camera_start_failure_closes_both(self):
        self.h.fail_camera='camera start failed'
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('camera start failed',r['error'])
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(1,1))

    def test_camera_publish_failure_aborts(self):
        self.h.fail_publish='camera read failed'
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('camera read failed',r['error'])

    def test_gui_exception_still_closes_both(self):
        self.h.fail_gui='GUI error'
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('GUI error',r['error'])
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(1,1))

    def test_gui_stop_cleanly_closes_sources(self):
        r=self.run_it();self.assertTrue(r['passed'],r);self.assertEqual(r['keyboard']['termination'],'stop')

    def test_gui_fault_callback_propagates_owner_failure(self):
        def hook(callback):
            self.h.owner_fault='in-session owner fault'
            self.assertIn('owner fault',callback())
        self.h.gui_hook=hook
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('owner fault',r['error'])

    def test_stale_camera_readiness_does_not_become_source_fault(self):
        def hook(callback):
            # Advance only the GUI receipt clock; do not forge owner data or
            # make the independent fake producer's feedback stale.
            self.h.dep.wall_ns=lambda:time.time_ns()+(200_000_000 if threading.current_thread() is threading.main_thread() else 0)
            self.assertIsNone(callback())
        self.h.gui_hook=hook
        self.h.gui_result_change=dict(observation_pause_count=1,observation_recovery_count=0,
            observation_paused_ns=50_000_000,ended_observation_paused=True,
            observation_freshness='pauses_observed')
        r=self.run_it();self.assertTrue(r['passed'],r)
        self.assertEqual(r['observation_readiness']['observation_pause_count'],1)
        self.assertEqual(r['observation_readiness']['observation_freshness'],'pauses_observed')
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(1,1))
        self.assertEqual(r['audit']['control_frames_transmitted'],0)

    def test_owner_fault_while_observation_is_stale_still_ends_session(self):
        def hook(callback):
            self.h.dep.wall_ns=lambda:time.time_ns()+(200_000_000 if threading.current_thread() is threading.main_thread() else 0)
            self.assertIsNone(callback())
            self.h.owner_fault='owner failed during pause'
            self.assertIn('owner failed',callback())
        self.h.gui_hook=hook
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('owner failed',r['error'])

    def test_future_snapshot_is_still_a_source_fault(self):
        def hook(callback):
            self.h.dep.wall_ns=lambda:time.time_ns()-(200_000_000 if threading.current_thread() is threading.main_thread() else 0)
            self.assertIn('future',callback())
        self.h.gui_hook=hook
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('future',r['error'])

    def test_publication_that_ages_during_write_is_counted_but_not_startup_ready(self):
        original_factory=self.h.camera_factory
        late=threading.local()
        def wall():
            if getattr(late,'once',False):
                late.once=False
                return time.time_ns()+200_000_000
            return time.time_ns()
        self.h.dep.wall_ns=wall
        def factory(**kwargs):
            camera=original_factory(**kwargs);publish=camera.publish_once
            def publish_once():
                obs=publish()
                if camera.sequence==1:late.once=True
                return obs
            camera.publish_once=publish_once
            return camera
        self.h.camera_factory=factory
        r=self.run_it();self.assertTrue(r['passed'],r)
        self.assertEqual(r['stale_publications'],1)
        self.assertGreaterEqual(r['producer_snapshots'],2)
        self.assertEqual(r['capture_validation']['exact_state_joins'],r['producer_snapshots'])
        self.assertIsNone(r['producer_error'])

    def test_invalid_identity_on_stale_producer_return_is_not_recoverable(self):
        original_factory=self.h.camera_factory
        def factory(**kwargs):
            camera=original_factory(**kwargs);publish=camera.publish_once
            def publish_once():
                obs=publish()
                return replace(obs,session='wrong',observation_ns=obs.observation_ns-200_000_000)
            camera.publish_once=publish_once
            return camera
        self.h.camera_factory=factory
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('identity',r['producer_error'])
        self.assertEqual(r['stale_publications'],0)
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(1,1))

    def test_startup_counts_against_session_deadline(self):
        factory=self.h.dep.prepare
        def prepare(options):
            p=factory(options);original=p['owner_factory']
            def owner_factory(*args):
                owner=original(*args);start=owner.start
                def slow_start():
                    ready=start();self.h.offset=6.;return ready
                owner.start=slow_start;return owner
            p['owner_factory']=owner_factory;return p
        self.h.dep.prepare=prepare
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('deadline',r['error'])
        self.assertEqual(self.h.camera_closed,0)

    def test_delayed_tk_initialization_precedes_first_source_snapshot(self):
        h=self.h
        class Root:
            def __init__(self):
                self.bindings={};self.callbacks=[];self.destroyed=False
            def title(self,*args):pass
            def geometry(self,*args):pass
            def bind(self,name,callback):self.bindings[name]=callback
            def protocol(self,*args):pass
            def update(self):pass
            def after(self,delay,callback):self.callbacks.append(callback)
            def focus_get(self):return self
            def quit(self):pass
            def destroy(self):self.destroyed=True
            def mainloop(self):
                self.callbacks.pop(0)()
                self.bindings['<KeyPress>'](SimpleNamespace(keysym='Escape',time=1))
        root=Root()
        def slow_tk():
            self.assertFalse(hasattr(h,'owner'),'Tk must precede owner and camera startup')
            # The field run's cached first observation was 731 ms old at the
            # first GUI check. This delay must occur before any source sample.
            time.sleep(.732)
            return root
        tk=SimpleNamespace(Tk=slow_tk,StringVar=lambda **kwargs:SimpleNamespace(set=lambda value:None),
                           Label=lambda *args,**kwargs:SimpleNamespace(pack=lambda **options:None))
        self.h.dep.gui=live.run_tk
        with patch.dict(sys.modules,{'tkinter':tk}):r=self.run_it()
        self.assertTrue(r['passed'],r)
        self.assertGreaterEqual(r['elapsed_including_cleanup_s'],.732)
        self.assertGreater(r['keyboard']['observation_records'],0)
        self.assertEqual(r['keyboard']['executed_actions'],0)
        self.assertEqual(r['capture_validation']['exact_state_joins'],r['producer_snapshots'])
        self.assertTrue(root.destroyed)

    def test_tk_construction_failure_starts_no_owner_or_camera(self):
        def fail_tk():raise RuntimeError('Tk display unavailable')
        self.h.dep.gui=live.run_tk
        with patch.dict(sys.modules,{'tkinter':SimpleNamespace(Tk=fail_tk)}):r=self.run_it()
        self.assertFalse(r['passed']);self.assertIn('Tk display unavailable',r['error'])
        self.assertFalse(hasattr(self.h,'owner'))
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(0,0))
        self.assertEqual(r['producer_snapshots'],0)
        self.assertIsNone(r['audit'])

    def test_gui_startup_cannot_open_sources_after_session_deadline(self):
        def slow_gui(*args,start_sources,**kwargs):
            self.h.offset=6.
            start_sources()
        self.h.dep.gui=slow_gui
        r=self.run_it()
        self.assertFalse(r['passed']);self.assertIn('GUI startup',r['error'])
        self.assertFalse(hasattr(self.h,'owner'))
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(0,0))

    def test_keyboard_cancel_before_start_has_explicit_error_and_no_devices(self):
        self.h.dep.gui=lambda *args,**kwargs:dict(complete=True,termination='stop')
        r=self.run_it()
        self.assertFalse(r['passed']);self.assertIn('before source startup',r['error'])
        self.assertNotIn('AttributeError',r['error'])
        self.assertFalse(hasattr(self.h,'owner'))
        self.assertEqual((self.h.owner_closed,self.h.camera_closed),(0,0))
        self.assertIsNone(r['audit'])

    def test_gui_budget_is_bounded_by_remaining_session_budget(self):
        r=self.run_it();self.assertTrue(r['passed'],r)
        self.assertGreater(self.h.last_gui_duration,0)
        self.assertLessEqual(self.h.last_gui_duration,self.options.duration_s)

    def test_no_snapshots_is_not_success(self):
        self.h.no_snapshots=True
        self.options.duration_s=1.
        # Keep fake feedback fresh while waiting for the first (absent) camera frame.
        self.h.dep.wall_ns=lambda:self.h.owner.feedback['timestamp_ns']
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('No fresh',r['error'])
        self.assertEqual(r['producer_snapshots'],0)

    def test_camera_close_error_invalidates_gui_success(self):
        self.h.fail_camera_close='camera close failed'
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('camera close failed',str(r['cleanup_errors']))

    def test_owner_close_failure_leaves_unknown_audit_not_zero(self):
        self.h.fail_owner_close='owner close failed'
        r=self.run_it();self.assertFalse(r['passed']);self.assertIsNone(r['audit'])
        self.assertNotIn('control_frames_transmitted',r)

    def test_missing_frame_audit_is_unknown(self):
        self.h.query_change={'frame_audit':{}}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIsNone(r['audit'])

    def test_nonzero_actuation_is_not_relabelled_zero(self):
        self.h.query_change={'frame_audit':dict(counts=dict(state_query=8,mode_query=8,enable=1),unexpected=[],can_errors=[]),
                             'control_frames_transmitted':1}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIsNone(r['audit'])
        self.assertEqual(r['query_owner']['control_frames_transmitted'],1)

    def test_failed_owner_summary_rejects_gui_success(self):
        self.h.query_change={'passed':False,'error':'query deadline'}
        r=self.run_it();self.assertFalse(r['passed']);self.assertIsNone(r['audit'])

    def test_broken_original_state_join_fails_combined_summary(self):
        original=self.h.dep.validate_capture
        def validate(capture,output):
            events=capture/'owner/readonly_events.jsonl'
            row=json.loads(events.read_text());row['data']['feedback']['qpos_rad'][0]=1.
            events.write_text(json.dumps(row)+'\n')
            return original(capture,output)
        self.h.dep.validate_capture=validate
        r=self.run_it();self.assertFalse(r['passed']);self.assertIn('payload differ',r['validation_error'])

    def test_hash_mismatch_is_rejected_before_import(self):
        p=self.root/'one.py';p.write_text('value=1')
        with self.assertRaisesRegex(ValueError,'identity changed'):
            live.checked_files(self.root,{'one.py':'0'*64})

    def test_foreign_cached_module_rejected(self):
        p=self.root/'one.py';p.write_text('value=1')
        with patch.dict(sys.modules,{'one':SimpleNamespace(__file__=str(self.root/'elsewhere.py'))}):
            with self.assertRaisesRegex(ValueError,'Foreign cached'):
                live.checked_files(self.root,{'one.py':live.digest(p)})

    def test_hash_identity_success_and_path_escape_rejected(self):
        p=self.root/'one.py';p.write_text('value=1')
        self.assertEqual(live.checked_files(self.root,{'one.py':live.digest(p)})['one.py']['sha256'],live.digest(p))
        with self.assertRaises(ValueError):live.checked_files(self.root,{'../escape.py':'0'*64})

    def test_input_hash_rejected_before_legacy_import(self):
        self.options.legacy_directory.mkdir()
        self.options.manifest.write_text('{}');self.options.geometry.write_text('<robot/>')
        with self.assertRaisesRegex(ValueError,'SHA256 mismatch'):live.prepare_sources(self.options)

    def test_verify_only_never_starts_live_session(self):
        arguments=['--legacy-directory','legacy','--manifest','manifest','--geometry','geometry',
                   '--output','unused','--manifest-sha256','0'*64,'--geometry-sha256','0'*64,
                   '--deadman-key','space','--prompt','fixture','--duration-s','5',
                   '--translation-m','.01','--yaw-deg','1','--input-timeout-ms','100','--verify-only']
        with patch.object(live,'prepare_sources',return_value={'evidence':{'fixture':True}}), \
             patch.object(live,'run_session',side_effect=AssertionError('Must not start')), \
             patch.object(builtins,'print'):
            self.assertEqual(live.main(arguments),0)

    def test_no_main_thread_gui(self):
        with patch.object(live.threading,'current_thread',return_value=object()):
            with self.assertRaisesRegex(ValueError,'main thread'):self.run_it()
        self.assertFalse(self.options.output.exists())


if __name__=='__main__':unittest.main()
