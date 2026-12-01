"""Offline fixtures only: no GUI, source process, network, CAN or device access."""
import builtins
import contextlib
import copy
import io
import json
from pathlib import Path
import socket
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from openarm_control.sensing.disabled_keyboard import (
    DiagnosticWriter, DisabledKeyboardDiagnostic, PublishedDisabledSource,
    diagnostic_profile, validate_profile, validate_feedback, run_tk, main,
    validate_saved_capture, validate_observation, ObservationStaleError)
from openarm_control.sensing.keyboard_teacher import KeyboardTeacher
from openarm_control.sensing.observations import publish_snapshot

BASE = 1_800_000_000_000_000_000
MS = 1_000_000


def profile():
    return diagnostic_profile(session='disabled-test', translation_m=.01, yaw_deg=2.,
                              deadman_key='space', input_timeout_ns=80*MS,
                              source_mode='synthetic_protocol_fixture')


def feedback(stamp=BASE):
    return dict(owner='openarm_left_runtime', interface='can1', session='disabled-test',
                generation=0, phase='disabled_readonly', motor_status_codes=[0]*8,
                hardware_control=False, execution_eligible=False,
                joint_order=['motor_'+str(i) for i in range(1,9)],
                provenance='synthetic_protocol_fixture', timestamp_ns=stamp,
                axis_timestamp_ns=[stamp]*8, qpos_rad=[0.]*8, qvel_rad_s=[0.]*8, qtorque_nm=[0.]*8)


class DisabledDiagnosticTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.p = profile()
        self.source = PublishedDisabledSource(self.root/'observations', self.root/'feedback.json')
        self.writer = DiagnosticWriter(self.root/'output', self.p)
        self.d = DisabledKeyboardDiagnostic(self.p, self.source, self.writer)
        self.network = patch.object(socket, 'socket', side_effect=AssertionError('No network allowed'))
        self.network.start()
        self.publish(0, BASE)
        self.write_feedback()
        self.d.poll_sources(BASE)

    def tearDown(self):
        if not self.writer.closed:
            self.writer.abort()
        self.network.stop()
        self.temp.cleanup()

    def publish(self, sequence, stamp, *, stamps=None, source_mode='synthetic_protocol_fixture'):
        stamps = [stamp]*3 if stamps is None else stamps
        return publish_snapshot(self.root/'observations', session=self.p['session'], sequence=sequence,
            generation=0, prompt='Synthetic diagnostic, never hardware', main_frame=(stamps[0], np.zeros((16,16,3),np.uint8)),
            wrist_frame=(stamps[1], np.zeros((16,16,3),np.uint8)), state_timestamp_ns=stamps[2],
            model_state=np.zeros(8), raw_motor_rad=np.zeros(8), created_ns=stamp, source_mode=source_mode)

    def write_feedback(self, stamp=BASE, **changes):
        f = feedback(stamp)
        f.update(changes)
        self.source.feedback.write_text(json.dumps(f), encoding='utf-8')
        return f

    def events(self):
        return [json.loads(line) for line in (self.root/'output/events.jsonl').read_text().splitlines()]

    def press(self, offset=1):
        self.d.input_event('key_down', 'space', BASE+offset)
        self.d.input_event('key_down', 'w', BASE+offset+1)

    def test_fresh_disabled_generation_zero_is_read_only_intent(self):
        self.assertTrue(self.d.ready)
        self.press()
        row = self.d.sample_intent(BASE+10)
        self.assertEqual(row['translation_m'], [.01,0.,0.])
        self.assertIsNone(row['executed_action'])
        self.assertNotIn('teacher_action', row)

    def test_active_teacher_still_rejects_zero_generation(self):
        p = dict(schema='keyboard_teacher_profile_v1', clock_domain=self.p['clock_domain'],
                 session='s', generation=0, source='synthetic_fixture', action_space='libero_delta_7',
                 frame='policy_world', input_timeout_ns=80*MS, deadman_key='space', bindings={'w':[.2,0,0,0,0,0,0]})
        with self.assertRaisesRegex(ValueError, 'positive bound generation'):
            KeyboardTeacher(p)

    def test_profile_requires_explicit_bounded_parameters(self):
        for key, value in [('generation',1), ('generation',False), ('interface','can0'), ('session',''),
                           ('translation_m',0), ('yaw_deg',float('nan')), ('deadman_key','w'),
                           ('input_timeout_ns',0), ('input_timeout_ns',True)]:
            p = copy.deepcopy(self.p)
            p[key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                validate_profile(p)

    def test_all_upstream_keys_have_expected_physical_intent(self):
        meanings = {'w':(0,.01),'s':(0,-.01),'a':(1,.01),'d':(1,-.01),
                    'r':(2,.01),'f':(2,-.01),'j':(5,np.deg2rad(2)),
                    'l':(5,-np.deg2rad(2)),'g':(6,1.),'h':(6,-1.)}
        for key,(axis,value) in meanings.items():
            expected = np.zeros(7)
            expected[axis] = value
            np.testing.assert_allclose(self.d.keys.bindings[key], expected)

    def test_repeat_does_not_accumulate(self):
        self.press()
        self.d.input_event('key_down', 'w', BASE+10)
        self.assertEqual(self.d.sample_intent(BASE+11)['translation_m'][0], .01)
        self.assertTrue(self.events()[-2]['repeat'])

    def test_key_release_zeroes_intent_immediately(self):
        self.press()
        self.d.input_event('key_up', 'w', BASE+10)
        self.assertEqual(self.d.sample_intent(BASE+10)['translation_m'], [0.,0.,0.])

    def test_deadman_release_clears_all_held_keys(self):
        self.press()
        self.d.input_event('key_up', 'space', BASE+10)
        self.assertEqual(self.d.keys.held, set())
        self.d.input_event('key_down', 'space', BASE+11)
        self.d.input_event('key_down', 'w', BASE+12)  # Still physically held => repeat.
        self.assertEqual(self.d.sample_intent(BASE+13)['translation_m'][0], 0.)

    def test_focus_loss_requires_release_then_new_press(self):
        self.press()
        self.d.input_event('focus_lost', None, BASE+10)
        self.d.input_event('key_down', 'space', BASE+11)
        self.d.input_event('key_down', 'w', BASE+12)
        self.assertEqual(self.d.sample_intent(BASE+13)['translation_m'][0], 0.)
        self.d.input_event('key_up', 'space', BASE+14)
        self.d.input_event('key_up', 'w', BASE+15)
        self.press(16)
        self.assertEqual(self.d.sample_intent(BASE+20)['translation_m'][0], .01)

    def test_input_timeout_and_repeat_cannot_rearm(self):
        self.press()
        self.assertEqual(self.d.sample_intent(BASE+81*MS)['reason'], 'input_timeout')
        self.d.input_event('key_down', 'space', BASE+82*MS)
        self.d.input_event('key_down', 'w', BASE+83*MS)
        self.assertEqual(self.d.sample_intent(BASE+84*MS)['translation_m'][0], 0.)

    def test_focused_heartbeat_preserves_input_liveness(self):
        self.press()
        self.d.input_event('heartbeat', None, BASE+70*MS)
        self.assertEqual(self.d.sample_intent(BASE+90*MS)['translation_m'][0], .01)

    def test_heartbeat_after_timeout_clears_old_held_state(self):
        self.press()
        self.d.input_event('heartbeat', None, BASE+81*MS)
        self.assertEqual(self.d.sample_intent(BASE+82*MS)['translation_m'][0], 0.)

    def test_stale_feedback_pauses_without_new_observation_poll(self):
        self.press()
        row = self.d.sample_intent(BASE+101*MS)
        self.assertFalse(row['gate_ready'])
        self.assertEqual(self.d.keys.held, set())

    def test_stale_observation_blocks_even_with_fresh_owner(self):
        self.write_feedback(BASE+151*MS)
        self.d.poll_sources(BASE+151*MS)
        self.assertFalse(self.d.ready)
        self.assertIn('Observation is stale', self.d.reason)

    def test_future_feedback_blocks(self):
        self.write_feedback(BASE+10*MS)
        self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)

    def test_wrong_identity_enabled_phase_and_status_block(self):
        cases = [('owner','other'),('interface','can0'),('session','new'),
                 ('generation',1),('generation',False),('phase','READY'),
                 ('motor_status_codes',[1]*8),('motor_status_codes',[False]*8),
                 ('hardware_control',True),('execution_eligible',True),
                 ('provenance','fake'),('joint_order',['motor_1']*8)]
        for key,value in cases:
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                validate_feedback(dict(feedback(), **{key:value}), self.p, BASE)

    def test_all_eight_axis_measurements_and_timestamps_required(self):
        cases = [('axis_timestamp_ns',[BASE]*7), ('axis_timestamp_ns',[BASE-101*MS]+[BASE]*7),
                 ('qpos_rad',[0.]*7), ('qvel_rad_s',[float('nan')]*8),
                 ('qtorque_nm',[0.,True,0.,0.,0.,0.,0.,0.]), ('qpos_rad',['0']*8)]
        for key,value in cases:
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_feedback(dict(feedback(), **{key:value}), self.p, BASE)

    def test_missing_owner_file_pauses_and_input_is_not_queued(self):
        self.press()
        self.source.feedback.unlink()
        self.d.poll_sources(BASE+10)
        self.assertFalse(self.d.ready)
        self.assertEqual(self.d.keys.held, set())
        self.d.input_event('key_down','a',BASE+11)
        self.write_feedback(BASE+12)
        self.d.poll_sources(BASE+12)
        self.assertTrue(self.d.ready)
        self.d.input_event('key_down','space',BASE+13)
        self.d.input_event('key_down','a',BASE+14)
        self.assertEqual(self.d.sample_intent(BASE+15)['translation_m'], [0.,0.,0.])

    def test_recovery_needs_release_and_fresh_press(self):
        self.press()
        self.write_feedback(BASE+10, session='changed')
        self.d.poll_sources(BASE+10)
        self.write_feedback(BASE+20)
        self.d.poll_sources(BASE+20)
        self.assertTrue(self.d.ready)
        self.d.input_event('key_down','space',BASE+21)
        self.d.input_event('key_down','w',BASE+22)
        self.assertEqual(self.d.sample_intent(BASE+23)['translation_m'][0], 0.)
        self.d.input_event('key_up','space',BASE+24)
        self.d.input_event('key_up','w',BASE+25)
        self.press(26)
        self.assertEqual(self.d.sample_intent(BASE+28)['translation_m'][0], .01)

    def test_x11_repeat_hint_after_immediate_release_does_not_rearm(self):
        self.press()
        self.d.input_event('key_up','space',BASE+10)
        self.assertEqual(self.d.keys.held, set())
        self.d.input_event('key_down','space',BASE+11,repeat_hint=True)
        self.d.input_event('key_up','w',BASE+12)
        self.d.input_event('key_down','w',BASE+13,repeat_hint=True)
        self.assertEqual(self.d.sample_intent(BASE+14)['translation_m'][0], 0.)

    def test_same_timestamp_feedback_mutation_and_rollback_pause(self):
        self.write_feedback(qpos_rad=[.1]*8)
        self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)
        self.write_feedback(BASE-1)
        self.d.poll_sources(BASE+2)
        self.assertFalse(self.d.ready)

    def test_multiple_intent_ticks_do_not_duplicate_observations(self):
        self.press()
        for t in range(10,60,10):
            self.d.poll_sources(BASE+t, observation_due=(t == 50))
            self.d.sample_intent(BASE+t)
        self.assertEqual(sum(e['kind']=='observation' for e in self.events()),1)
        self.assertEqual(sum(e['kind']=='intent' for e in self.events()),5)

    def test_repeated_camera_timestamps_remain_explicit(self):
        self.publish(1,BASE+10*MS,stamps=[BASE,BASE,BASE+10*MS])
        self.write_feedback(BASE+10*MS)
        self.d.poll_sources(BASE+10*MS)
        row = [e for e in self.events() if e['kind']=='observation'][-1]
        self.assertEqual(row['source_timestamp_first_seen'],[False,False,True])
        self.assertEqual(row['metadata']['source_timestamps_ns'],[BASE,BASE,BASE+10*MS])
        self.assertTrue(row['current_feedback_not_joined_as_original_state'])
        self.assertEqual(row['original_state_timestamp_ns'],BASE+10*MS)

    def test_payload_corruption_is_a_real_fault(self):
        with (self.root/'observations/request_0.npz').open('ab') as f:
            f.write(b'changed')
        with self.assertRaisesRegex(ValueError,'payload changed'):
            self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)
        self.assertEqual(self.d.keys.held,set())

    def test_metadata_mutation_is_a_real_fault(self):
        path=self.root/'observations/observation_0.json'
        row=json.loads(path.read_text())
        row['prompt']='changed'
        path.write_text(json.dumps(row))
        with self.assertRaisesRegex(ValueError,'metadata changed'):
            self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)

    def test_synthetic_cannot_be_labelled_owner_capture(self):
        self.d.profile['source_mode']='owner_frame_snapshot'
        with self.assertRaisesRegex(ValueError,'identity or provenance'):
            self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)

    def test_stop_terminal_flushed_without_final_camera_frame(self):
        self.source.feedback.unlink()
        self.d.input_event('stop',None,BASE+10)
        self.assertTrue(self.d.closed)
        self.assertEqual([e for e in self.events() if e['kind']=='keyboard'][-1]['event']['kind'],'stop')
        self.assertEqual(self.events()[-1]['kind'],'terminal')
        result=json.loads((self.root/'output/summary.json').read_text())
        self.assertFalse(result['training_ready'])
        self.assertEqual(result['executed_actions'],0)
        with self.assertRaises(RuntimeError):
            self.d.input_event('key_down','w',BASE+11)

    def test_close_is_idempotent_and_latches_zero(self):
        first=self.d.close(BASE+1,reason='duration_limit')
        self.assertEqual(first,self.d.close(BASE+2,reason='duration_limit'))
        self.assertEqual(sum(e['kind']=='terminal' for e in self.events()),1)

    def test_output_directory_cannot_be_overwritten(self):
        before=(self.root/'output/session.json').read_bytes()
        with self.assertRaises(FileExistsError):
            DiagnosticWriter(self.root/'output',self.p)
        self.assertEqual(before,(self.root/'output/session.json').read_bytes())

    def test_partial_recording_has_no_success_marker(self):
        self.press()
        self.writer.abort()
        self.assertFalse((self.root/'output/summary.json').exists())

    def test_writer_append_failure_latches_zero_and_blocks_completion(self):
        self.press()
        with patch.object(self.writer.stream,'write',side_effect=OSError('disk full')):
            with self.assertRaises(OSError):
                self.d.sample_intent(BASE+10)
        self.assertFalse(self.d.ready)
        self.assertTrue(self.d.failed)
        self.assertEqual(self.d.keys.held,set())
        with self.assertRaises(RuntimeError):
            self.d.close(BASE+11,reason='stop')
        self.assertFalse((self.root/'output/summary.json').exists())

    def test_writer_flush_failure_blocks_completion(self):
        with patch.object(self.writer.stream,'flush',side_effect=OSError('flush failed')):
            with self.assertRaises(OSError):
                self.d.input_event('heartbeat',None,BASE+1)
        self.assertTrue(self.d.failed)
        self.assertFalse((self.root/'output/summary.json').exists())

    def test_writer_finish_failure_does_not_publish_summary(self):
        with patch.object(self.writer,'finish',side_effect=OSError('close failed')):
            with self.assertRaises(OSError):
                self.d.close(BASE+1,reason='stop')
        self.assertTrue(self.d.failed)
        self.assertFalse((self.root/'output/summary.json').exists())

    def test_backdated_events_rejected(self):
        self.d.input_event('heartbeat',None,BASE+20)
        with self.assertRaises(ValueError):
            self.d.input_event('key_down','w',BASE+10)
        self.assertTrue(self.d.failed)
        self.assertEqual(self.d.keys.held,set())

    def test_unknown_key_or_event_rejected(self):
        for kind,key in [('key_down','unknown'),('unknown',None),('heartbeat','w')]:
            with self.assertRaises(ValueError):
                self.d.input_event(kind,key,BASE+1)

    def test_tk_not_loaded_for_offline_path_and_bad_run_rejected_before_gui(self):
        p=copy.deepcopy(self.p)
        with patch.dict('sys.modules',{'tkinter':None}):
            with self.assertRaisesRegex(ValueError,'actual owner'):
                run_tk(p,self.root,self.root,self.root,duration_s=1)
            p['source_mode']='owner_frame_snapshot'
            with self.assertRaisesRegex(ValueError,'within one hour'):
                run_tk(p,self.root,self.root,self.root,duration_s=float('nan'))

    def test_150ms_boundary_is_unchanged_and_future_is_not_recoverable_stale(self):
        obs=self.d.observation['observation']
        validate_observation(dict(observation=obs),self.p,BASE+150*MS)
        with self.assertRaises(ObservationStaleError):
            validate_observation(dict(observation=obs),self.p,BASE+150*MS+1)
        with self.assertRaises(ValueError) as caught:
            validate_observation(dict(observation=obs),self.p,BASE-1)
        self.assertNotIsInstance(caught.exception,ObservationStaleError)
        with self.assertRaises(ValueError) as caught:
            validate_observation(dict(observation=obs),dict(self.p,session='other'),BASE+200*MS)
        self.assertNotIsInstance(caught.exception,ObservationStaleError)

    def test_no_initial_publication_waits_but_published_payload_disappearance_faults(self):
        missing=PublishedDisabledSource(self.root/'not_yet_published',self.source.feedback)
        with self.assertRaisesRegex(ValueError,'No published'):
            missing.read_observation()
        (self.root/'observations/request_0.npz').unlink()
        with self.assertRaises(FileNotFoundError):
            self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)

    def test_all_previously_published_metadata_disappearing_is_a_fault(self):
        (self.root/'observations/observation_0.json').unlink()
        with self.assertRaisesRegex(ValueError,'disappeared'):
            self.d.poll_sources(BASE+1)

    def test_new_sequence_with_backward_source_timestamp_is_a_fault(self):
        self.publish(1,BASE+10*MS,stamps=[BASE-1,BASE+10*MS,BASE+10*MS])
        self.write_feedback(BASE+10*MS)
        with self.assertRaisesRegex(ValueError,'timestamp went backwards'):
            self.d.poll_sources(BASE+10*MS)
        self.assertFalse(self.d.ready)

    def test_backward_candidate_after_stale_publication_is_a_real_fault(self):
        self.publish(1,BASE+100*MS)
        self.write_feedback(BASE+251*MS)
        self.d.poll_sources(BASE+251*MS)
        self.assertFalse(self.d.ready)
        self.assertEqual(self.d.observation_count,1)
        self.publish(2,BASE+50*MS)
        self.write_feedback(BASE+252*MS)
        with self.assertRaisesRegex(ValueError,'timestamp went backwards'):
            self.d.poll_sources(BASE+252*MS)
        self.assertEqual(self.d.observation_count,1)

    def test_future_observation_is_a_fault_not_a_pause(self):
        self.publish(1,BASE+10*MS)
        with self.assertRaisesRegex(ValueError,'future'):
            self.d.poll_sources(BASE+1)
        self.assertFalse(self.d.ready)

    def test_stale_key_callback_pauses_once_then_requires_release_and_fresh_press(self):
        self.press()
        self.write_feedback(BASE+149*MS)
        self.d.poll_sources(BASE+149*MS,observation_due=False)
        # The source can age between polls. A key callback must zero it now.
        self.d.input_event('key_down','a',BASE+151*MS)
        self.assertFalse(self.d.ready)
        self.assertEqual(self.d.keys.held,set())
        row=self.d.sample_intent(BASE+152*MS)
        self.assertEqual(row['translation_m'],[0.,0.,0.])
        self.assertFalse(row['observation_usable'])
        self.publish(1,BASE+160*MS)
        self.write_feedback(BASE+160*MS)
        self.d.poll_sources(BASE+160*MS)
        self.d.input_event('key_down','space',BASE+161*MS)
        self.d.input_event('key_down','w',BASE+162*MS)
        self.assertEqual(self.d.sample_intent(BASE+163*MS)['translation_m'],[0.,0.,0.])
        for i,key in enumerate(('space','w','a')):
            self.d.input_event('key_up',key,BASE+(164+i)*MS)
        self.d.input_event('key_down','space',BASE+167*MS)
        self.d.input_event('key_down','w',BASE+168*MS)
        self.assertEqual(self.d.sample_intent(BASE+169*MS)['translation_m'][0],.01)
        result=self.d.close(BASE+170*MS,reason='stop')
        self.assertEqual((result['observation_pause_count'],result['observation_recovery_count']),(1,1))
        self.assertEqual(result['observation_paused_ns'],9*MS)
        self.assertEqual(result['observation_freshness'],'pauses_observed')
        self.assertFalse(result['ended_observation_paused'])
        self.assertEqual(sum(e['kind']=='observation_pause' for e in self.events()),1)
        self.assertEqual(sum(e['kind']=='observation_recovery' for e in self.events()),1)

    def test_terminal_evaluates_newly_stale_observation(self):
        self.write_feedback(BASE+149*MS)
        self.d.poll_sources(BASE+149*MS)
        result=self.d.close(BASE+151*MS,reason='duration_limit')
        self.assertTrue(result['ended_observation_paused'])
        self.assertEqual(result['observation_pause_count'],1)
        self.assertEqual(result['observation_recovery_count'],0)
        self.assertEqual(result['observation_freshness'],'pauses_observed')

    def test_close_before_first_observation_does_not_claim_freshness(self):
        writer=DiagnosticWriter(self.root/'never_started',self.p)
        diagnostic=DisabledKeyboardDiagnostic(self.p,self.source,writer)
        result=diagnostic.close(BASE,reason='stop')
        self.assertEqual(result['observation_freshness'],'not_observed')
        self.assertEqual(result['observation_records'],0)

    def test_duration_end_while_stale_records_pause_without_fake_recovery(self):
        self.write_feedback(BASE+151*MS)
        self.d.poll_sources(BASE+151*MS)
        self.d.sample_intent(BASE+160*MS)
        result=self.d.close(BASE+180*MS,reason='duration_limit')
        self.assertTrue(result['complete'])
        self.assertTrue(result['ended_observation_paused'])
        self.assertEqual(result['observation_pause_count'],1)
        self.assertEqual(result['observation_recovery_count'],0)
        self.assertEqual(result['observation_paused_ns'],29*MS)
        self.assertEqual(self.d.observation_count,1)  # Stale reread was not accepted.

    def test_post_read_receipt_clock_accepts_publication_during_io(self):
        self.publish(1,BASE+10*MS)
        self.write_feedback(BASE+10*MS)
        self.d.receipt_clock=Mock(side_effect=[BASE+20*MS,BASE+30*MS])
        self.d.poll_sources(BASE+1)
        self.assertTrue(self.d.ready)
        rows=self.events()
        self.assertEqual([r for r in rows if r['kind']=='current_owner_feedback'][-1]['received_ns'],BASE+20*MS)
        self.assertEqual([r for r in rows if r['kind']=='observation'][-1]['received_ns'],BASE+30*MS)
        self.assertEqual(self.d.last_now,BASE+30*MS)

    def test_slow_read_expires_sources_at_actual_receipt(self):
        self.press()
        self.write_feedback(BASE+5*MS)
        self.d.receipt_clock=Mock(side_effect=[BASE+10*MS,BASE+200*MS])
        self.d.poll_sources(BASE+3)
        self.assertFalse(self.d.ready)
        self.assertEqual(self.d.keys.held,set())
        self.assertEqual(self.d.sample_intent(BASE+201*MS)['translation_m'],[0.,0.,0.])

    def fake_tk(self, before_tick=None, on_update=None):
        class Root:
            def __init__(self):
                self.bindings={}
                self.callbacks=[]
                self.quit_called=self.destroyed=False
                self.update_count=0
                self.status_messages=[]
            def update(self):
                self.update_count+=1
                if on_update is not None:on_update(self)
            def title(self,*args): pass
            def geometry(self,*args): pass
            def bind(self,name,callback): self.bindings[name]=callback
            def protocol(self,*args): pass
            def after(self,delay,callback): self.callbacks.append(callback)
            def focus_get(self): return self
            def quit(self): self.quit_called=True
            def destroy(self): self.destroyed=True
            def mainloop(self):
                if before_tick is not None:
                    before_tick(self)
                else:
                    self.callbacks.pop(0)()
                if not self.quit_called:
                    raise AssertionError('GUI did not quit after terminal fault')
        root=Root()
        module=SimpleNamespace(Tk=lambda:root, StringVar=lambda **kwargs:SimpleNamespace(set=root.status_messages.append),
                               Label=lambda *args,**kwargs:SimpleNamespace(pack=lambda **options:None))
        return root,module

    def test_persistent_writer_cleanup_failure_still_quits_and_destroys_gui(self):
        root,module=self.fake_tk()
        p=copy.deepcopy(self.p)
        p['source_mode']='owner_frame_snapshot'
        self.publish(1,BASE,source_mode='owner_frame_snapshot')
        self.write_feedback(provenance='native_kernel_timestamp_can1')
        writer=Mock(closed=False)
        writer.append.side_effect=OSError('persistent disk failure')
        writer.abort.side_effect=OSError('persistent close failure')
        with patch.dict('sys.modules',{'tkinter':module}), patch(
                'openarm_control.sensing.disabled_keyboard.DiagnosticWriter',return_value=writer), patch(
                'openarm_control.sensing.disabled_keyboard.time.time_ns',return_value=BASE):
            with self.assertRaisesRegex(OSError,'persistent disk failure'):
                run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',duration_s=1)
        self.assertTrue(root.quit_called)
        self.assertTrue(root.destroyed)
        writer.finish.assert_not_called()

    def test_source_fault_stops_before_poll_and_never_marks_complete(self):
        root,module=self.fake_tk()
        p=copy.deepcopy(self.p)
        p['source_mode']='owner_frame_snapshot'
        with patch.dict('sys.modules',{'tkinter':module}), patch.object(
                PublishedDisabledSource,'read_feedback',side_effect=AssertionError('must not poll')):
            with self.assertRaisesRegex(RuntimeError,'Source fault: producer stopped'):
                run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',duration_s=1,
                       source_fault=lambda:'producer stopped')
        self.assertTrue(root.quit_called and root.destroyed)
        self.assertFalse((self.root/'gui_output/summary.json').exists())

    def test_source_fault_checked_before_keyboard_acceptance(self):
        root,module=self.fake_tk(lambda r:r.bindings['<KeyPress>'](SimpleNamespace(keysym='w',time=123)))
        p=copy.deepcopy(self.p)
        p['source_mode']='owner_frame_snapshot'
        with patch.dict('sys.modules',{'tkinter':module}):
            with self.assertRaisesRegex(RuntimeError,'Source fault: stopped before input'):
                run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',duration_s=1,
                       source_fault=lambda:'stopped before input')
        self.assertTrue(root.quit_called and root.destroyed)
        rows=[json.loads(line) for line in (self.root/'gui_output/events.jsonl').read_text().splitlines()]
        self.assertFalse(any(r['kind']=='keyboard' for r in rows))
        self.assertFalse((self.root/'gui_output/summary.json').exists())

    def test_startup_queue_rejected_until_release_and_fresh_press(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        self.publish(1,BASE,source_mode='owner_frame_snapshot')
        self.write_feedback(provenance='native_kernel_timestamp_can1')
        order=[]
        serial=iter(range(100))
        def key(root,kind,name):
            root.bindings[kind](SimpleNamespace(keysym=name,time=next(serial)))
        def startup_update(root):
            order.append('update')
            if root.update_count==2:
                # Presses queued while owner/cameras start are received before
                # readiness, never replayed with a new accepted input timestamp.
                key(root,'<KeyPress>','space');key(root,'<KeyPress>','w')
        def mainloop(root):
            root.callbacks.pop(0)()  # First live poll opens the gate, no held intent.
            key(root,'<KeyPress>','space');key(root,'<KeyPress>','w')  # Held repeats.
            root.callbacks.pop(0)()
            key(root,'<KeyRelease>','w');key(root,'<KeyRelease>','space')
            key(root,'<KeyPress>','space');key(root,'<KeyPress>','w')
            root.callbacks.pop(0)()
            key(root,'<KeyPress>','Escape')
        root,module=self.fake_tk(mainloop,startup_update)
        def start():order.append('start')
        with patch.dict('sys.modules',{'tkinter':module}), patch(
                'openarm_control.sensing.disabled_keyboard.time.time_ns',return_value=BASE):
            result=run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',
                          duration_s=1,start_sources=start,
                          source_fault=lambda:order.append('fault'))
        self.assertEqual(order[:3],['update','start','update'])
        self.assertEqual(result['nonzero_intent_records'],1)
        rows=[json.loads(line) for line in (self.root/'gui_output/events.jsonl').read_text().splitlines()]
        presses=[r for r in rows if r['kind']=='keyboard' and r['event']['kind']=='key_down']
        self.assertEqual([r['accepted'] for r in presses],[False,False,False,False,True,True])
        self.assertEqual([r['repeat'] for r in presses],[False,False,True,True,False,False])
        intents=[r for r in rows if r['kind']=='intent']
        self.assertEqual([r['translation_m'][0] for r in intents],[0.,0.,p['translation_m']])
        self.assertTrue(root.destroyed)

    def test_tk_space_direction_release_and_every_tick_publication_refresh(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        self.publish(1,BASE,source_mode='owner_frame_snapshot')
        self.write_feedback(provenance='native_kernel_timestamp_can1')
        now=[BASE]
        serial=iter(range(100))
        def key(root,kind,name):
            root.bindings[kind](SimpleNamespace(keysym=name,time=next(serial)))
        def mainloop(root):
            root.callbacks.pop(0)()
            self.assertIn('SPACE: not held',root.status_messages[-1])
            key(root,'<KeyPress>','space');key(root,'<KeyPress>','W')
            root.callbacks.pop(0)()
            self.assertIn('SPACE: held',root.status_messages[-1])
            key(root,'<KeyRelease>','space')
            root.callbacks.pop(0)()
            key(root,'<KeyRelease>','W')
            # Fake monotonic stays unchanged, proving there is no extra 50 ms
            # observation schedule retaining an older snapshot.
            now[0]=BASE+151*MS
            self.write_feedback(now[0],provenance='native_kernel_timestamp_can1')
            root.callbacks.pop(0)()
            self.assertIn('PAUSED',root.status_messages[-1])
            self.assertIn('Intent = ZERO',root.status_messages[-1])
            self.assertFalse(root.quit_called)
            now[0]=BASE+160*MS
            self.publish(2,now[0],source_mode='owner_frame_snapshot')
            self.write_feedback(now[0],provenance='native_kernel_timestamp_can1')
            root.callbacks.pop(0)()
            self.assertIn('SOURCE READY',root.status_messages[-1])
            key(root,'<KeyPress>','space');key(root,'<KeyPress>','d')
            root.callbacks.pop(0)()
            key(root,'<KeyRelease>','d')
            root.callbacks.pop(0)()
            key(root,'<KeyPress>','Escape')
        root,module=self.fake_tk(mainloop)
        with patch.dict('sys.modules',{'tkinter':module}), patch(
                'openarm_control.sensing.disabled_keyboard.time.time_ns',side_effect=lambda:now[0]), patch(
                'openarm_control.sensing.disabled_keyboard.time.monotonic',return_value=0.):
            result=run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',duration_s=1)
        self.assertEqual(result['nonzero_intent_records'],2)
        self.assertEqual((result['observation_pause_count'],result['observation_recovery_count']),(1,1))
        rows=[json.loads(line) for line in (self.root/'gui_output/events.jsonl').read_text().splitlines()]
        space=[r for r in rows if r['kind']=='keyboard' and r['event']['key']=='space']
        self.assertEqual([r['event']['kind'] for r in space],['key_down','key_up','key_down'])
        intents=[r for r in rows if r['kind']=='intent']
        self.assertEqual([r['translation_m'] for r in intents],
                         [[0.,0.,0.],[.01,0.,0.],[0.,0.,0.],[0.,0.,0.],[0.,0.,0.],[0.,-.01,0.],[0.,0.,0.]])
        self.assertTrue(root.destroyed)

    def test_escape_during_startup_drain_stops_without_polling(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        start=Mock()
        def queued_stop(root):
            if root.update_count==2:
                root.bindings['<KeyPress>'](SimpleNamespace(keysym='Escape',time=1))
        root,module=self.fake_tk(on_update=queued_stop)
        with patch.dict('sys.modules',{'tkinter':module}), patch.object(
                PublishedDisabledSource,'read_feedback',side_effect=AssertionError('must not poll')):
            result=run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',
                          duration_s=1,start_sources=start,
                          source_fault=lambda:(_ for _ in ()).throw(AssertionError('not ready')))
        start.assert_called_once_with()
        self.assertEqual(result['termination'],'stop')
        self.assertEqual(result['intent_records'],0)
        self.assertTrue(root.quit_called and root.destroyed)

    def test_close_before_source_start_never_invokes_startup(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        start=Mock()
        def queued_stop(root):
            root.bindings['<KeyPress>'](SimpleNamespace(keysym='Escape',time=1))
        root,module=self.fake_tk(on_update=queued_stop)
        with patch.dict('sys.modules',{'tkinter':module}):
            result=run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',
                          duration_s=1,start_sources=start)
        start.assert_not_called()
        self.assertEqual(result['termination'],'stop')
        self.assertTrue(root.destroyed)

    def test_gui_initialization_consumes_budget_before_sources(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        root,module=self.fake_tk();start=Mock()
        with patch.dict('sys.modules',{'tkinter':module}), patch(
                'openarm_control.sensing.disabled_keyboard.time.monotonic',side_effect=[0.,2.]):
            with self.assertRaisesRegex(TimeoutError,'GUI startup'):
                run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',
                       duration_s=1,start_sources=start)
        start.assert_not_called()
        self.assertTrue(root.destroyed)
        self.assertFalse((self.root/'gui_output/summary.json').exists())

    def test_source_startup_does_not_reset_gui_deadline(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        root,module=self.fake_tk();start=Mock()
        with patch.dict('sys.modules',{'tkinter':module}), patch.object(
                PublishedDisabledSource,'read_feedback',side_effect=AssertionError('budget expired')), patch(
                'openarm_control.sensing.disabled_keyboard.time.monotonic',side_effect=[0.,.1,2.]):
            result=run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',
                          duration_s=1,start_sources=start)
        start.assert_called_once_with()
        self.assertEqual(result['termination'],'duration_limit')
        self.assertEqual(result['intent_records'],0)
        self.assertTrue(root.destroyed)

    def test_source_start_exception_destroys_gui_and_aborts_writer(self):
        p=copy.deepcopy(self.p);p['source_mode']='owner_frame_snapshot'
        root,module=self.fake_tk()
        with patch.dict('sys.modules',{'tkinter':module}):
            with self.assertRaisesRegex(RuntimeError,'startup failed'):
                run_tk(p,self.source.observations,self.source.feedback,self.root/'gui_output',
                       duration_s=1,start_sources=Mock(side_effect=RuntimeError('startup failed')))
        self.assertTrue(root.destroyed)
        self.assertFalse((self.root/'gui_output/summary.json').exists())

    def test_cli_validation_failure_is_not_success(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            code=main(['validate-saved','--capture',str(self.root/'missing'),'--output',str(self.root/'unused')])
        self.assertEqual(code,2)
        self.assertFalse(json.loads(output.getvalue())['complete'])
        self.assertFalse((self.root/'unused').exists())


if __name__ == '__main__':
    unittest.main()

