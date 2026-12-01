"""Software-only startup timing regressions: no Tk, cameras, sockets or SDK."""
import copy
from collections import deque
from pathlib import Path
import socket
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from openarm_control.hardware.native_can import NativeLeftDevice
from openarm_control.runtime.active_runtime import disabled_startup_snapshot, start_active_owner
from openarm_control.runtime.runtime_owner import RuntimeOwner
from openarm_control.runtime.runtime_services import FakeClock, FeedbackMailbox
from openarm_control.simulation.runtime_fake import FakeLeftDevice
from openarm_control.sensing.active_keyboard import ActiveKeyboardPipeline
from openarm_control.sensing.active_keyboard_input import LocalKeyboardInput

MS = 1_000_000
TASK = dict(schema='pi05_task_configuration_v1', name='offline startup fixture',
            prompt='Synthetic startup only', maximum_policy_s=6., maximum_requests=24,
            maximum_total_s=60., gripper_mode='hold_current', finish_behavior='return_to_start')
PROFILE = dict(schema='active_keyboard_profile_v1', input_location='robot_host_local_tk',
               translation_m=.01, yaw_deg=1., deadman_key=' ', input_timeout_ns=120*MS,
               gripper_mode='hold_current', finish_behavior='return_to_start',
               input_semantics='held_key_target_offset')


class MemoryRecorder:
    def __init__(self, *args, **kwargs):
        self.events = []
        self.closed = False

    def emit(self, kind, stamp, data):
        self.events.append((kind, stamp, copy.deepcopy(data)))

    def health(self):
        pass

    def close(self):
        self.closed = True


class CachedDevice:
    """Simulated receiver: ordinary reads NEVER renew its recorded timestamp."""
    def __init__(self, clock):
        self.clock = clock
        self.renewals = []
        self.received = []
        self.provide_new_reply = True
        self.receive()

    def receive(self):
        stamp = self.clock.wall_ns()
        self.cached = dict(interface='can1', timestamp_ns=stamp, axis_timestamp_ns=[stamp]*8,
                           qpos_rad=[0.]*8, qvel_rad_s=[0.]*8, qtorque_nm=[0.]*8,
                           motor_status_codes=[0]*8)
        self.received.append(copy.deepcopy(self.cached))

    def begin_disabled_handshake(self, epoch):
        self.renewals.append((epoch, self.clock.wall_ns()))
        # Simulate a new receiver reply only for an explicit disabled query.
        # Tests can withhold it; clearing a cache cannot itself create feedback.
        if self.provide_new_reply:
            self.receive()

    def snapshot(self, epoch):
        if not 0 <= self.clock.wall_ns()-self.cached['timestamp_ns'] <= 100*MS:
            raise ValueError('Local feedback expired: synthetic recorded cache')
        return copy.deepcopy(self.cached)


class StartupTests(unittest.TestCase):
    def setUp(self):
        self.no_socket = patch.object(socket, 'socket', side_effect=AssertionError('No device/socket'))
        self.no_socket.start()
        self.addCleanup(self.no_socket.stop)
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.clock = FakeClock(2000*MS)
        self.owner = RuntimeOwner.__new__(RuntimeOwner)
        self.owner.native = True  # Only the callback uses this; no native owner is started.
        self.owner.phase = 'PREFLIGHT'
        self.owner.generation = 0
        self.owner.enable_may_have_occurred = False
        self.owner.frames = 0
        self.owner.epoch = 'synthetic_epoch'
        self.owner.session = 'synthetic_startup'
        self.owner.clock = self.clock
        self.owner.device = CachedDevice(self.clock)
        self.owner.mailbox = FeedbackMailbox()
        self.owner.last_feedback = None
        self.owner.recent_feedback = deque(maxlen=10)
        self.owner._snapshot()
        self.ui_delay = 0
        self.camera_delay = 0
        self.ui_failure = None
        self.camera_failure = None
        self.ui_cancel = False
        self.camera_cancel = False
        self.frame_hook = None
        self.camera_started = False
        self.streams_closed = []
        fixture = self

        class Input(LocalKeyboardInput):
            def start(self):
                fixture.clock.advance(fixture.ui_delay)
                self.receive('key_down', ' ')
                self.receive('key_down', 'w')
                if fixture.ui_cancel:
                    self.receive('stop')
                if fixture.ui_failure:
                    self.error = fixture.ui_failure
                self.ready.set()

        class Stream:
            def __init__(self, name):
                self.name = name

            def read(self):
                if fixture.frame_hook:
                    return fixture.frame_hook()
                return fixture.clock.wall_ns(), np.zeros((1, 1, 3), dtype=np.uint8), (1, 1)

            def close(self):
                fixture.streams_closed.append(self.name)

        def streams():
            fixture.camera_started = True
            # Real OwnerCameraSource.start has already validated owner/session.
            fixture.clock.advance(fixture.camera_delay)
            if fixture.camera_cancel:
                fixture.pipeline.input.receive('stop')
            if fixture.camera_failure:
                raise RuntimeError(fixture.camera_failure)
            return {name: Stream(name) for name in ('main', 'left_wrist')}

        with patch('openarm_control.sensing.active_keyboard.BoundedRecorder', MemoryRecorder):
            self.pipeline = ActiveKeyboardPipeline(modules={'root': Path(self.temporary.name)},
                owner=self.owner, geometry=Path(self.temporary.name)/'unused',
                output=Path(self.temporary.name)/'pipeline', prompt='Synthetic startup only',
                profile=PROFILE, task_configuration=TASK, input_factory=Input,
                stream_factory=streams, encoder=lambda raw: raw, synthetic=True,
                clock_ns=self.clock.wall_ns)
        self.addCleanup(self.close_pipeline)

    def close_pipeline(self):
        if not self.pipeline.input.closed.is_set():
            self.pipeline.close()

    def prepare(self):
        return self.pipeline.prepare(self.owner._snapshot,
            refresh_after_setup=lambda: disabled_startup_snapshot(self.owner))

    def test_slow_ui_finishes_before_owner_start_and_inputs_remain_parked(self):
        self.ui_delay = 637*MS
        calls = []
        def owner_start():
            calls.append(self.clock.wall_ns())
            self.assertTrue(self.pipeline.input_prepared)
            self.assertEqual(self.pipeline.input.epoch, 0)
            self.assertTrue(self.pipeline.input.queue.empty())
            self.assertFalse(self.camera_started)
            return 'started'
        result = start_active_owner(SimpleNamespace(start=owner_start), self.pipeline, keyboard=True)
        self.assertEqual(result, 'started')
        self.assertEqual(calls, [2637*MS])
        self.assertEqual(self.owner.device.renewals, [])
        self.assertFalse(self.pipeline.run_gate.is_set())

    def test_slow_ui_and_camera_get_new_real_boundary_samples(self):
        self.ui_delay, self.camera_delay = 637*MS, 732*MS
        first = copy.deepcopy(self.owner.device.cached)
        self.prepare()
        self.assertTrue(self.pipeline.prepared)
        self.assertFalse(self.pipeline.run_gate.is_set())
        self.assertEqual([stamp for _, stamp in self.owner.device.renewals], [2637*MS, 3369*MS])
        self.assertEqual(self.owner.last_feedback['timestamp_ns'], 3369*MS)
        self.assertEqual(first, self.owner.device.received[0])
        self.assertEqual(first['timestamp_ns'], 2000*MS)
        self.assertTrue(all(stage['passed'] for stage in self.pipeline.startup_stages))
        self.assertEqual([s['stage'] for s in self.pipeline.startup_stages],
            ['keyboard_ui', 'disabled_before_camera', 'camera_start',
             'disabled_after_camera', 'camera_frames', 'camera_worker_park'])

    def test_slow_camera_without_boundary_callback_still_fails_100ms(self):
        self.camera_delay = 637*MS
        with self.assertRaisesRegex(ValueError, 'Local feedback expired'):
            self.pipeline.prepare(self.owner._snapshot)
        self.assertFalse(self.pipeline.prepared)
        self.assertEqual(self.owner.device.renewals, [])

    def test_boundary_does_not_make_missing_fresh_replies_valid(self):
        self.ui_delay = 637*MS
        self.owner.device.provide_new_reply = False
        with self.assertRaisesRegex(ValueError, 'Local feedback expired'):
            self.prepare()
        self.assertFalse(self.camera_started)
        self.assertEqual(self.owner.device.cached['timestamp_ns'], 2000*MS)

    def test_normal_frame_polling_does_not_reset_a_stale_cache(self):
        reads = []
        def slow_read():
            if not reads:
                self.clock.advance(101*MS)
            reads.append(True)
            return None
        self.frame_hook = slow_read
        with self.assertRaisesRegex(ValueError, 'Local feedback expired'):
            self.prepare()
        self.assertEqual(len(self.owner.device.renewals), 2)
        self.assertEqual(self.pipeline.startup_stages[-1]['stage'], 'camera_frames')
        self.assertFalse(self.pipeline.startup_stages[-1]['passed'])

    def test_exact_original_100ms_gate_is_unchanged(self):
        self.clock.advance(100*MS)
        self.owner._snapshot()
        self.clock.advance(1)
        with self.assertRaisesRegex(ValueError, 'Local feedback expired'):
            self.owner._snapshot()

    def assert_ui_stops_startup(self):
        calls = []
        with self.assertRaises(RuntimeError):
            start_active_owner(SimpleNamespace(start=lambda: calls.append('owner')),
                               self.pipeline, keyboard=True)
        self.assertEqual(calls, [])
        self.assertFalse(self.camera_started)
        self.assertFalse(self.pipeline.startup_stages[-1]['passed'])
        self.assertIn('error', self.pipeline.startup_stages[-1])
        self.pipeline.close()
        self.assertTrue(self.pipeline.input.closed.is_set())

    def test_ui_failure_never_starts_owner_or_camera(self):
        self.ui_failure = 'synthetic Tk initialization failed'
        self.assert_ui_stops_startup()

    def test_ui_cancel_never_starts_owner_or_camera(self):
        self.ui_cancel = True
        self.assert_ui_stops_startup()

    def test_camera_failure_is_recorded_and_cleanup_closes_input(self):
        self.camera_delay = 637*MS
        self.camera_failure = 'synthetic camera failure'
        with self.assertRaisesRegex(RuntimeError, self.camera_failure):
            self.prepare()
        self.assertEqual(self.pipeline.startup_stages[-1]['stage'], 'camera_start')
        self.assertFalse(self.pipeline.startup_stages[-1]['passed'])
        summary = self.pipeline.close()
        self.assertTrue(self.pipeline.input.closed.is_set())
        self.assertEqual(summary['startup_stages'][-1]['error'], "RuntimeError('synthetic camera failure')")

    def test_cancel_during_camera_start_prevents_next_handshake_and_closes_streams(self):
        self.camera_delay = 637*MS
        self.camera_cancel = True
        with self.assertRaisesRegex(RuntimeError, 'finish requested before enable'):
            self.prepare()
        self.assertEqual(len(self.owner.device.renewals), 1)
        self.assertFalse(self.pipeline.prepared)
        self.pipeline.close()
        self.assertCountEqual(self.streams_closed, ['main', 'left_wrist'])
        self.assertTrue(self.pipeline.input.closed.is_set())

    def test_ui_timeout_has_failed_stage_and_no_owner(self):
        self.ui_delay = 9000*MS
        with patch('openarm_control.sensing.active_keyboard.time.monotonic',
                   side_effect=lambda: self.clock.monotonic_ns()/1e9):
            with self.assertRaisesRegex(RuntimeError, 'UI startup timeout'):
                start_active_owner(SimpleNamespace(start=lambda: self.fail('owner started')),
                                   self.pipeline, keyboard=True)
        self.assertFalse(self.camera_started)
        self.assertFalse(self.pipeline.startup_stages[-1]['passed'])

    def test_camera_timeout_remains_a_failure_before_prepared(self):
        self.camera_delay = 9000*MS
        with patch('openarm_control.sensing.active_keyboard.time.monotonic',
                   side_effect=lambda: self.clock.monotonic_ns()/1e9):
            with self.assertRaisesRegex(RuntimeError, 'cameras timed out'):
                self.prepare()
        self.assertFalse(self.pipeline.prepared)
        self.assertFalse(self.pipeline.startup_stages[-1]['passed'])

    def test_source_never_opens_camera_without_valid_owner(self):
        self.owner.mailbox._state = None
        with self.assertRaisesRegex(ValueError, 'No owner feedback'):
            self.pipeline.source.start()
        self.assertFalse(self.camera_started)

    def test_non_disabled_reply_is_not_accepted_after_slow_setup(self):
        original = self.owner.device.receive
        def enabled_reply():
            original()
            self.owner.device.cached['motor_status_codes'] = [1]*8
        self.owner.device.receive = enabled_reply
        with self.assertRaisesRegex(ValueError, 'disabled generation zero'):
            self.prepare()
        self.assertFalse(self.camera_started)

    def test_boundary_callback_rejects_active_or_uncertain_owner(self):
        for name, value in [('phase', 'READY'), ('generation', 1),
                            ('enable_may_have_occurred', True), ('frames', 1)]:
            with self.subTest(name=name):
                old = getattr(self.owner, name)
                setattr(self.owner, name, value)
                with self.assertRaisesRegex(ValueError, 'pre-enable owner'):
                    disabled_startup_snapshot(self.owner)
                setattr(self.owner, name, old)
        self.assertEqual(self.owner.device.renewals, [])

    def test_native_primitive_still_prohibits_preload_enable_or_unverified_off(self):
        for name, value in [('control_replies', True), ('enable_calls', 1),
                            ('actual_frames', 1), ('off_verified_ns', 0)]:
            with self.subTest(name=name):
                calls = []
                device = NativeLeftDevice.__new__(NativeLeftDevice)
                device._check = lambda *args: None
                device.control_replies = False
                device.enable_calls = 0
                device.actual_frames = 0
                device.bus = SimpleNamespace(off_verified_ns=SimpleNamespace(value=1))
                device.feedback = SimpleNamespace(begin_disabled_epoch=lambda stamp: calls.append(stamp))
                if name == 'off_verified_ns':
                    device.bus.off_verified_ns.value = value
                else:
                    setattr(device, name, value)
                with self.assertRaisesRegex(ValueError, 'before preload/enable'):
                    device.begin_disabled_handshake('synthetic')
                self.assertEqual(calls, [])

    def test_final_owner_rechecks_pose_after_disabled_setup(self):
        bus = SimpleNamespace(lock=threading.RLock(), q=[0.]*8, enabled=[0]*8)
        device = FakeLeftDevice(bus, self.clock)
        def review(state):
            # Simulate a changed pose while the disabled preparation runs.
            bus.q[0] = .0031
            return dict(passed=True, scope='fake_only')
        owner = RuntimeOwner(device=device, clock=self.clock,
            lease_path=Path(self.temporary.name)/'synthetic_owner.lock',
            recorder=MemoryRecorder(), preflight_review=review,
            core_factory=lambda row: SimpleNamespace(plan={'home_raw': [0.]*8}))
        owner.watchdog = SimpleNamespace(start=lambda: None, finish=lambda disabled: None)
        with self.assertRaisesRegex(ValueError, 'Starting disabled pose changed'):
            owner.start()
        self.assertEqual(device.enable_calls, 0)
        self.assertEqual(device.preload_frames, 0)
        self.assertEqual(device.fake_frames, 0)
        self.assertTrue(owner.closed)

    def test_policy_start_order_is_unchanged(self):
        calls = []
        pipeline = SimpleNamespace(prepare_input=lambda: self.fail('policy must not prepare Tk'))
        start_active_owner(SimpleNamespace(start=lambda: calls.append('owner')), pipeline, keyboard=False)
        self.assertEqual(calls, ['owner'])


if __name__ == '__main__':
    unittest.main()
