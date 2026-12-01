"""Prepared keyboard input -> existing scoped provider, without a model worker.

Only the owner thread consumes input/observations and mutates KeyIntentState.
Camera publication and Tk run in parked bounded workers, never on that thread.
This module does not own, read, enable, disable or dispatch a CAN device.
"""
import copy
import json
from pathlib import Path
import queue
import threading
import time

import numpy as np

from openarm_control.recording.demonstrations import MAX_SENSOR_AGE_NS
from openarm_control.runtime.runtime_scope import canonical
from openarm_control.runtime.runtime_services import BoundedRecorder
from openarm_control.sensing.active_keyboard_input import TkKeyboardInput
from openarm_control.sensing.active_keyboard_profile import keyboard_bindings, validate_keyboard_profile
from openarm_control.sensing.camera_source import OwnerCameraSource
from openarm_control.sensing.keyboard_input import KeyIntentState


class ActiveKeyboardRows:
    def __init__(self, session, profile, input_source, observations, recorder, *, synthetic=False):
        self.session, self.profile = session, copy.deepcopy(profile)
        self.input, self.observations, self.recorder = input_source, observations, recorder
        self.profile_sha256 = canonical(profile)
        self.source_mode = 'synthetic_protocol_fixture' if synthetic else 'owner_frame_snapshot'
        self.generation = None
        self.epoch = 0
        self.boundary = -1
        self.last_tick = -1
        self.last_input_id = 0
        self.last_key_received_ns = self.last_heartbeat_received_ns = None
        self.observation = None
        self.observation_received_ns = None
        self.last_observation_sequence = -1
        self.last_observation_stamp = -1
        self.deferred_observation = None
        self.deferred_inputs = []
        self.rejected_input_events = 0
        self.command_count = self.action_count = self.input_count = 0
        self.rejected_gripper_events = 0
        self.rows = []
        self.holds = {}
        self.paused_reason = 'keyboard_waiting_observation'
        self.suspended = False
        self.error = None
        self._keys()

    def _keys(self):
        self.keys = KeyIntentState(keyboard_bindings(self.profile), self.profile['deadman_key'],
                                   self.profile['input_timeout_ns'])

    def bind_ready(self, state, now):
        if self.generation is not None or self.suspended:
            raise ValueError('Keyboard source cannot restart or change owner generation')
        self._owner(state)
        if state.get('phase') != 'READY':
            raise ValueError('Keyboard binding requires the real READY owner')
        self.generation = state['generation']
        self._pause('keyboard_waiting_observation', now, force=True)

    def _owner(self, state):
        if (state.get('session') != self.session or type(state.get('generation')) is not int
                or state['generation'] < 1 or state.get('motor_status_codes') != [1]*8
                or (self.generation is not None and state['generation'] != self.generation)):
            raise ValueError('Keyboard source requires its real active owner epoch')

    def _pause(self, reason, now, *, force=False):
        if force or self.paused_reason != reason:
            self.epoch += 1
            self.boundary = now
            self._keys()
            self.input.reset(self.epoch, reason + ': release all keys, then press deadman and a direction.')
        self.paused_reason = reason

    def suspend(self, now):
        if not self.suspended:
            self.suspended = True
            self._pause('keyboard_suspended', now, force=True)
            self.input.status = 'Input disabled. Controller is finishing or holding; wait for shutdown.'

    def identity(self):
        return dict(session=self.session, generation=self.generation,
                    source_epoch=self.epoch, profile_sha256=self.profile_sha256)

    def _take_observation(self, now):
        item = self.deferred_observation
        self.deferred_observation = None
        if item is None:
            try:
                item = self.observations.get_nowait()
            except queue.Empty:
                return
        observation, received = item
        if now < received <= self.input.clock():
            self.deferred_observation = item
            return
        if (observation.session != self.session or observation.generation != self.generation
                or observation.source_mode != self.source_mode):
            raise ValueError('Keyboard observation owner/provenance mismatch')
        if (observation.sequence <= self.last_observation_sequence
                or observation.observation_ns <= self.last_observation_stamp
                or not observation.observation_ns <= observation.created_ns <= received <= now):
            raise ValueError('Keyboard observation repeated, backdated or future')
        self.last_observation_sequence = observation.sequence
        self.last_observation_stamp = observation.observation_ns
        self.observation, self.observation_received_ns = observation, received

    def _input(self, now):
        reason = None
        batch = self.deferred_inputs
        self.deferred_inputs = []
        for _ in range(self.input.queue.qsize()):
            try:
                batch.append(self.input.queue.get_nowait())
            except queue.Empty:
                break
        for index, envelope in enumerate(batch):
            if reason is not None or envelope['source_epoch'] < self.epoch:
                self.rejected_input_events += 1
                self.recorder.emit('keyboard_input_discarded', now, dict(envelope=envelope,
                    reason=reason or 'old_source_epoch', consumed_ns=now))
                continue  # parked/stale epoch inputs never become commands
            if envelope['source_epoch'] != self.epoch:
                raise ValueError('Keyboard input source epoch changed')
            event = envelope['event']
            stamp = event['received_ns']
            if type(stamp) is int and now < stamp <= self.input.clock():
                self.deferred_inputs = batch[index:]
                break
            identity = int(event['event_id'])
            if (identity <= self.last_input_id or type(stamp) is not int
                    or stamp <= self.boundary
                    or not 0 <= now-stamp <= self.profile['input_timeout_ns']):
                raise ValueError('Keyboard input repeated, backdated, future or aged in queue')
            self.last_input_id = identity
            self.input_count += 1
            if event['kind'] in ('key_down', 'key_up'):
                self.last_key_received_ns = envelope['raw_received_ns']
            elif event['kind'] == 'heartbeat':
                self.last_heartbeat_received_ns = envelope['raw_received_ns']
            self.recorder.emit('keyboard_input_received', now, dict(source_epoch=self.epoch,
                event=copy.deepcopy(event), raw_received_ns=envelope['raw_received_ns'], consumed_ns=now))
            if event['key'] in ('g', 'h'):
                self.rejected_gripper_events += 1
                reason = 'keyboard_gripper_rejected'
                self._pause(reason, now, force=True)
                continue
            # Motion pressed before deadman must be released and pressed again.
            if (event['kind'] == 'key_down' and event['key'] in self.keys.bindings
                    and self.profile['deadman_key'] not in self.keys.held):
                continue
            # Delivery can cross a sample boundary after producer timestamping.
            # Monotonic IDs, epoch boundary and timeout still reject replay.
            was_armed = self.profile['deadman_key'] in self.keys.held
            self.keys.feed(event, allow_delayed_delivery=True)
            if event['kind'] == 'focus_lost':
                reason = 'keyboard_focus_lost'
            elif was_armed and event['kind'] == 'key_up' and event['key'] == self.profile['deadman_key']:
                reason = 'keyboard_deadman_released'
            if reason:
                self._pause(reason, now, force=True)
        return reason

    def __call__(self, now, state):
        self._owner(state)
        if self.generation is None or type(now) is not int or now <= self.last_tick:
            raise ValueError('Unbound or backdated keyboard sample')
        try:
            self._take_observation(now)
        except Exception as exc:
            self.error = repr(exc)
        o = self.observation
        values = np.zeros(7)
        if self.error:
            reason = 'keyboard_input_fault'
        elif self.suspended:
            reason = 'keyboard_suspended'
        elif self.input.finish.is_set():
            reason = 'keyboard_stop_latched'
        elif o is None:
            reason = 'keyboard_waiting_observation'
        elif not o.created_ns <= now <= o.observation_ns + MAX_SENSOR_AGE_NS:
            reason = 'keyboard_observation_stale'
        else:
            if self.paused_reason in ('keyboard_waiting_observation', 'keyboard_observation_stale'):
                self._pause('keyboard_waiting_fresh_press', now, force=True)
            try:
                reason = self._input(now)
            except Exception as exc:
                self.error = repr(exc)
                reason = 'keyboard_input_fault'
            if reason is None:
                values, key_reason = self.keys.intent(now)
                reason = 'active' if key_reason == 'active' else 'keyboard_' + key_reason
        if reason != 'active':
            values = np.zeros(7)
            if reason not in ('keyboard_neutral', 'keyboard_deadman_released', 'keyboard_waiting_fresh_press'):
                self._pause(reason, now)
        else:
            self.paused_reason = None
        self.keys.last_sample = now
        self.keys.pending_events.clear()
        self.command_count += 1
        event = dict(kind='action_shadow' if reason == 'active' else 'hold', reason=reason,
                     tick_ns=now, session=self.session, generation=self.generation,
                     sequence=o.sequence if o else None, row=self.command_count-1,
                     observation_ns=o.observation_ns if o else None,
                     received_ns=now,
                     observation_received_ns=self.observation_received_ns,
                     original_action=values.tolist(), native_action_scale=1.,
                     hardware_control=False, execution_eligible=False,
                     source_kind='keyboard', source_epoch=self.epoch,
                     keyboard_profile_sha256=self.profile_sha256,
                     keyboard_command_id=f'{self.session}:keyboard:{self.command_count}',
                     keyboard_input_received_ns=self.keys.last_received,
                     keyboard_key_received_ns=self.last_key_received_ns,
                     keyboard_heartbeat_received_ns=self.last_heartbeat_received_ns,
                     observation_identity=o.identity() if o else None,
                     payload_sha256=o.payload_sha256 if o else None,
                     source_mode=self.source_mode)
        if reason == 'active':
            self.action_count += 1
            self.rows.append((o.sequence, event['row']))
        else:
            self.holds[reason] = self.holds.get(reason, 0) + 1
        self.last_tick = now
        self.recorder.emit('keyboard_control_sample', now, dict(event=event))
        return event

    def summary(self):
        return dict(input_events=self.input_count, control_samples=self.command_count,
                    action_samples=self.action_count, hold_reasons=self.holds,
                    rejected_gripper_events=self.rejected_gripper_events,
                    rejected_input_events=self.rejected_input_events,
                    source_epoch=self.epoch, profile_sha256=self.profile_sha256)


class ActiveKeyboardPipeline:
    def __init__(self, *, modules, owner, geometry, output, prompt, profile, task_configuration,
                 stream_factory=None, encoder=None, synthetic=False, input_factory=None,
                 record_main_video=False, clock_ns=time.time_ns):
        self.profile = validate_keyboard_profile(profile, task_configuration)
        self.owner, self.clock, self.synthetic = owner, clock_ns, synthetic
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=False)
        self.stop, self.run_gate, self.parked = threading.Event(), threading.Event(), threading.Event()
        self.error = None
        self.prepared = False
        self.input_prepared = False
        self.input_started = False
        self.startup_stages = []
        self.thread = None
        self.published = 0
        self.observations = queue.Queue(maxsize=1)
        self.recorder = BoundedRecorder(self.output/'keyboard_events.jsonl', capacity=128)
        self.input = (input_factory or TkKeyboardInput)(self.profile, clock_ns=clock_ns)
        self.row_source = ActiveKeyboardRows(owner.session, self.profile, self.input,
                                             self.observations, self.recorder, synthetic=synthetic)
        self.source = OwnerCameraSource(root=modules['root'], geometry=geometry,
            feedback_file=self.output/'unused', directory=self.output/'observations',
            session=owner.session, prompt=prompt, clock_ns=clock_ns,
            feedback_reader=lambda: owner.mailbox.snapshot(session=owner.session, now_ns=clock_ns()),
            active_owner=True, allow_disabled_start=True, stream_factory=stream_factory, encoder=encoder,
            source_mode='synthetic_protocol_fixture' if synthetic else 'owner_frame_snapshot',
            record_main_video=record_main_video)

    def fault(self):
        return self.error or self.input.fault() or self.row_source.error

    def _startup_stage(self, name, action):
        stage = dict(stage=name, started_ns=self.clock(),
                     monotonic_started_ns=time.monotonic_ns())
        self.startup_stages.append(stage)
        failure = None
        try:
            return action()
        except Exception as exc:
            failure = exc
            stage['error'] = repr(exc)
            raise
        finally:
            stage.update(finished_ns=self.clock(),
                         elapsed_ns=time.monotonic_ns()-stage['monotonic_started_ns'],
                         passed=failure is None)
            try:
                self.recorder.emit('keyboard_startup_stage', self.clock(), dict(stage))
            except Exception as exc:
                stage['record_error'] = repr(exc)
                stage['passed'] = False
                if failure is None:
                    raise

    def _check_startup(self):
        if self.fault():
            raise RuntimeError(self.fault())
        if self.input.finish.is_set() or self.stop.is_set():
            raise RuntimeError('Keyboard finish requested before enable')

    def prepare_input(self, timeout=8.):
        """Create Tk before the runner attaches CAN; input stays in epoch zero."""
        if self.input_prepared:
            self._check_startup()
            return

        def initialize():
            self._check_startup()
            if self.input_started:
                raise RuntimeError('Keyboard UI startup cannot be retried')
            self.input_started = True
            deadline = time.monotonic() + timeout
            self.input.start()
            while not self.input.ready.is_set():
                self._check_startup()
                if time.monotonic() >= deadline:
                    raise RuntimeError('Keyboard UI startup timeout before enable')
                time.sleep(.01)
            self._check_startup()
            if time.monotonic() >= deadline:
                raise RuntimeError('Keyboard UI startup timeout before enable')
            self.input_prepared = True

        self._startup_stage('keyboard_ui', initialize)

    def prepare(self, refresh_owner, timeout=8., *, refresh_after_setup=None):
        # The runner already prepared Tk before owner.start(). Direct synthetic
        # callers may still prepare here. Neither path publishes startup input.
        self.prepare_input(timeout)
        boundary_refresh = refresh_after_setup or refresh_owner

        def disabled_refresh(refresh):
            self._check_startup()
            state = refresh()
            if state['motor_status_codes'] != [0]*8 or state['generation'] != 0:
                raise ValueError('Keyboard preparation requires disabled generation zero')
            self._check_startup()
            return state

        # Only these explicit slow-setup boundaries may discard a pre-enable
        # cache. Ordinary readiness polling keeps all original freshness errors.
        self._startup_stage('disabled_before_camera',
                            lambda: disabled_refresh(boundary_refresh))
        deadline = time.monotonic() + timeout
        self._startup_stage('camera_start', self.source.start)
        self._startup_stage('disabled_after_camera',
                            lambda: disabled_refresh(boundary_refresh))

        def wait_frames():
            while time.monotonic() < deadline:
                disabled_refresh(refresh_owner)
                frames = [s.read() for s in self.source.streams.values()]
                if all(f is not None and 0 <= self.clock()-f[0] <= MAX_SENSOR_AGE_NS for f in frames):
                    self._check_startup()
                    return
                time.sleep(.02)
            raise RuntimeError('Keyboard cameras timed out before enable')

        self._startup_stage('camera_frames', wait_frames)

        def park_worker():
            self.thread = threading.Thread(target=self._produce, name='active-keyboard-camera', daemon=True)
            self.thread.start()
            if not self.parked.wait(1.):
                raise RuntimeError('Keyboard camera worker did not park before enable')
            self._check_startup()

        self._startup_stage('camera_worker_park', park_worker)
        self.prepared = True

    def start(self):
        if not self.prepared:
            raise ValueError('Prepare keyboard cameras/UI before enabling')
        state = self.owner.mailbox.snapshot(session=self.owner.session, now_ns=self.clock())
        self.row_source.bind_ready(state, self.clock())
        self.run_gate.set()

    def _produce(self):
        self.parked.set()
        while not self.run_gate.wait(.02):
            if self.stop.is_set():
                return
        try:
            while not self.stop.is_set():
                o = self.source.publish_once()
                if o is not None and not self.stop.is_set():
                    received = self.clock()
                    self.recorder.emit('keyboard_observation', received,
                        dict(identity=o.identity(), payload_sha256=o.payload_sha256,
                             input_path=str(o.input_path), received_ns=received))
                    try:
                        self.observations.get_nowait()
                    except queue.Empty:
                        pass
                    self.observations.put_nowait((o, received))
                    self.published += 1
                self.stop.wait(.02)
        except Exception as exc:
            if not self.stop.is_set():
                self.error = repr(exc)

    def before_step(self):
        # The runner calls this BEFORE owner.step. Escape is a finish/return
        # request, not an emergency stop and not an implicit torque removal.
        if self.input.finish.is_set() and not self.input.finish_logged:
            self.row_source.recorder.emit('keyboard_finish_requested', self.clock(),
                dict(received_ns=self.input.finish_receipt_ns, source_epoch=self.row_source.epoch,
                     finish_behavior='return_to_start', hardware_control=False, execution_eligible=False))
            self.input.finish_logged = True
        if self.input.finish.is_set() and self.owner.geometry_stop is None:
            if self.owner.phase in ('READY', 'RUNNING'):
                self.suspend()
                self.input.status = 'Returning to the prepared start. Input disabled; wait for shutdown.'
                self.owner.request_return()
            else:
                self.input.status = 'Finish requested. Completing startup before controlled return; input disabled.'

    def suspend(self):
        self.stop.set()
        self.row_source.suspend(self.clock())

    def close(self):
        self.suspend()
        errors = []
        if self.thread is not None:
            self.thread.join(2.)
            if self.thread.is_alive():
                errors.append('Keyboard camera worker did not stop')
        for source in (self.source,):
            try:
                source.close()
            except Exception as exc:
                errors.append(repr(exc))
        summary = dict(source='keyboard', published=self.published, **self.row_source.summary(),
                       fault=self.fault(), close_errors=errors, source_is_synthetic=self.synthetic,
                       ordinary_CAN_readers_opened_by_pipeline=0, model_workers_started=0,
                       main_video=self.source.video_summary,
                       startup_stages=copy.deepcopy(getattr(self, 'startup_stages', [])))
        try:
            self.recorder.emit('keyboard_pipeline_terminal', self.clock(), summary)
        except Exception as exc:
            errors.append('Terminal record: ' + repr(exc))
        try:
            self.recorder.close()
        except Exception as exc:
            errors.append('Recorder close: ' + repr(exc))
        try:
            self.input.close()
        except Exception as exc:
            errors.append(repr(exc))
        (self.output/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        return summary
