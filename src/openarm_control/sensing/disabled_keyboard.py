"""Disabled-owner keyboard diagnostic. Reads files, logs intent, never commands robots."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from openarm_control.compat.dora_collection import CARTESIAN_KEY_MAP
from openarm_control.recording.demonstrations import CLOCK, MAX_SENSOR_AGE_NS
from openarm_control.sensing.keyboard_input import KeyIntentState
from openarm_control.sensing.observations import integer, read_published


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def _vector(value):
    a = np.asarray(value)
    if (a.shape != (8,) or a.dtype.kind not in 'fiu' or not np.isfinite(a).all()
            or any(isinstance(x, (bool, np.bool_)) for x in value)):
        raise ValueError('Expected eight finite numeric axes')


def diagnostic_profile(*, session, translation_m, yaw_deg, deadman_key,
                       input_timeout_ns, source_mode='owner_frame_snapshot'):
    """Explicit logged offsets only, never deployment defaults."""
    p = dict(schema='disabled_keyboard_diagnostic_v1', clock_domain=CLOCK,
             session=session, generation=0, owner='openarm_left_runtime', interface='can1',
             source_mode=source_mode, translation_m=translation_m, yaw_deg=yaw_deg,
             deadman_key=deadman_key, input_timeout_ns=input_timeout_ns)
    validate_profile(p)
    return p


def validate_profile(p):
    if (p.get('schema') != 'disabled_keyboard_diagnostic_v1' or p.get('clock_domain') != CLOCK
            or p.get('owner') != 'openarm_left_runtime' or p.get('interface') != 'can1'
            or type(p.get('generation')) is not int or p['generation'] != 0
            or not isinstance(p.get('session'), str) or not p['session']
            or p.get('source_mode') not in ('owner_frame_snapshot', 'synthetic_protocol_fixture')):
        raise ValueError('Specify the exact disabled left-owner identity and clock')
    for k, limit in (('translation_m', .05), ('yaw_deg', math.degrees(.5))):
        if type(p.get(k)) not in (int, float) or not math.isfinite(p[k]) or not 0 < p[k] <= limit:
            raise ValueError('Specify a positive bounded diagnostic amplitude: '+k)
    if (not isinstance(p.get('deadman_key'), str) or not p['deadman_key']
            or p['deadman_key'] in CARTESIAN_KEY_MAP or p['deadman_key'] == 'Escape'):
        raise ValueError('Specify a distinct deadman key')
    if not 0 < integer(p.get('input_timeout_ns'), 'input_timeout_ns') <= 10_000_000_000:
        raise ValueError('Specify input timeout within ten seconds')


def _bindings(p):
    axes = {'X +':(0,1), 'X -':(0,-1), 'Y +':(1,1), 'Y -':(1,-1),
            'Z +':(2,1), 'Z -':(2,-1), 'Yaw +':(5,1), 'Yaw -':(5,-1),
            'Gripper Close':(6,1), 'Gripper Open':(6,-1)}
    out = {}
    for key, meaning in CARTESIAN_KEY_MAP.items():
        axis, sign = axes[meaning]
        row = np.zeros(7)
        row[axis] = sign * (p['translation_m'] if axis < 3 else
                            math.radians(p['yaw_deg']) if axis == 5 else 1.)
        out[key] = row
    return out


def validate_feedback(feedback, profile, now_ns):
    """Current gate evidence, never relabelled as the observation's original state."""
    integer(now_ns, 'host receipt timestamp')
    for key in ('owner', 'interface', 'session', 'generation'):
        if feedback.get(key) != profile[key] or (key == 'generation' and type(feedback.get(key)) is not int):
            raise ValueError('Disabled owner identity changed: '+key)
    codes = feedback.get('motor_status_codes')
    if (feedback.get('phase') != 'disabled_readonly' or codes != [0]*8
            or any(type(x) is not int for x in codes)
            or feedback.get('hardware_control') is not False
            or feedback.get('execution_eligible') is not False):
        raise ValueError('Owner is not explicitly disabled and ineligible')
    if feedback.get('joint_order') != ['motor_'+str(i) for i in range(1,9)]:
        raise ValueError('Incorrect axis order')
    expected = ('synthetic_protocol_fixture' if profile['source_mode'] == 'synthetic_protocol_fixture'
                else 'native_kernel_timestamp_can1')
    if feedback.get('provenance') != expected:
        raise ValueError('Feedback provenance mismatch')
    stamps = [feedback.get('timestamp_ns')] + list(feedback.get('axis_timestamp_ns', []))
    if (len(stamps) != 9 or any(type(x) is not int or not 0 <= now_ns-x <= 100_000_000 for x in stamps)
            or feedback['timestamp_ns'] != min(stamps[1:])):
        raise ValueError('Incomplete, future or stale eight-axis feedback')
    for key in ('qpos_rad', 'qvel_rad_s', 'qtorque_nm'):
        _vector(feedback.get(key))


class ObservationStaleError(ValueError):
    """A valid observation exceeded the unchanged 150 ms readiness limit."""


class ObservationUnavailableError(ValueError):
    """No complete observation has been published yet."""


def validate_observation(record, profile, now_ns):
    obs = record['observation']
    if (obs.session != profile['session'] or obs.generation != 0
            or type(obs.generation) is not int or obs.source_mode != profile['source_mode']):
        raise ValueError('Observation identity or provenance changed')
    if now_ns < obs.created_ns:
        raise ValueError('Observation is future')
    if now_ns > obs.observation_ns+MAX_SENSOR_AGE_NS:
        raise ObservationStaleError('Observation is stale')


class PublishedDisabledSource:
    """Only reads published files; neither CAN, cameras nor an owner is started."""
    def __init__(self, observations, feedback):
        self.observations = Path(observations).resolve()
        self.feedback = Path(feedback).resolve()
        self.seen_metadata = {}
        self.last_sequence = -1

    def read_feedback(self):
        data = self.feedback.read_bytes()
        return json.loads(data), _digest(data)

    def read_observation(self):
        candidates = []
        for path in self.observations.glob('observation_*.json'):
            suffix = path.stem.removeprefix('observation_')
            if suffix.isdecimal():
                candidates.append((int(suffix), path))
        if not candidates:
            if self.last_sequence >= 0:
                raise ValueError('Previously published observations disappeared')
            raise ObservationUnavailableError('No published observations')
        sequence, path = max(candidates)
        if sequence < self.last_sequence:
            raise ValueError('Published observation sequence went backwards')
        before = path.read_bytes()
        obs = read_published(path)
        if path.read_bytes() != before:
            raise ValueError('Observation metadata changed while reading')
        digest = _digest(before)
        if sequence in self.seen_metadata and self.seen_metadata[sequence] != digest:
            raise ValueError('Published observation metadata changed')
        self.seen_metadata[sequence] = digest
        self.last_sequence = sequence
        return dict(observation=obs, metadata=json.loads(before), metadata_sha256=digest,
                    metadata_path=str(path))


class DiagnosticWriter:
    """Exclusive output, flushed events, completion marker only after successful close."""
    def __init__(self, output, profile):
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=False)
        self.closed = self.failed = False
        self.count = 0
        with (self.output/'session.json').open('x', encoding='utf-8') as f:
            f.write(_json(dict(profile=profile, complete=False, training_ready=False,
                               hardware_access=False, format='intent_diagnostic_not_episode'))+'\n')
        self.stream = (self.output/'events.jsonl').open('x', encoding='utf-8')

    def append(self, record):
        if self.closed or self.failed:
            raise RuntimeError('Diagnostic writer is closed or failed')
        try:
            self.stream.write(_json(dict(ordinal=self.count, **record))+'\n')
            self.stream.flush()
            self.count += 1
        except Exception:
            self.failed = True
            raise

    def finish(self, summary):
        try:
            self.stream.flush()
            self.stream.close()
            self.closed = True
            if self.failed:
                raise RuntimeError('Failed diagnostic output cannot be completed')
            temporary = self.output/'summary.pending'
            with temporary.open('x', encoding='utf-8') as f:
                f.write(_json(dict(summary, records=self.count))+'\n')
                f.flush()
            temporary.rename(self.output/'summary.json')
        except Exception:
            self.failed = True
            raise

    def abort(self):
        self.failed = True
        try:
            self.stream.close()
        finally:
            self.closed = True


class DisabledKeyboardDiagnostic:
    """Independent intent/observation schedules; no action or execution interface."""
    def __init__(self, profile, source, writer, *, receipt_clock=None):
        validate_profile(profile)
        self.profile = copy.deepcopy(profile)
        self.source, self.writer = source, writer
        self.receipt_clock = receipt_clock
        self.keys = KeyIntentState(_bindings(profile), profile['deadman_key'], profile['input_timeout_ns'])
        self.physical_keys = set()
        self.ready = self.closed = self.failed = False
        self.reason = 'waiting_for_sources'
        self.feedback = self.observation = None
        self.feedback_error = 'waiting_for_sources'
        self.observation_error = ObservationUnavailableError('waiting_for_sources')
        self.observation_paused = False
        self.observation_pause_count = self.observation_recovery_count = 0
        self.observation_paused_ns = 0
        self.observation_pause_started_ns = None
        self.last_feedback_stamp = -1
        self.last_feedback_hash = None
        self.last_observation_sequence = -1
        self.last_candidate_sequence = -1
        self.last_observation_stamps = None
        self.last_observation_created_ns = -1
        self.seen_stamps = [set(), set(), set()]
        self.counter = self.intent_count = self.nonzero_intent_count = self.observation_count = 0
        self.last_now = -1
        self.summary = None

    def _time(self, now_ns):
        integer(now_ns, 'host receipt timestamp')
        if now_ns < self.last_now:
            self.keys.held.clear()
            self.keys.stopped = self.failed = True
            self.ready = False
            raise ValueError('Diagnostic host clock went backwards')
        self.last_now = now_ns

    def _write(self, kind, now_ns, **values):
        try:
            self.writer.append(dict(kind=kind, received_ns=now_ns, clock_domain=CLOCK,
                                    hardware_access=False, training_ready=False, **values))
        except Exception:
            self.keys.held.clear()
            self.keys.stopped = self.failed = True
            self.ready = False
            raise

    def _require_open(self):
        if self.closed or self.failed:
            raise RuntimeError('Diagnostic is closed or failed')

    def _gate(self, now_ns):
        reason = None
        observation_pause = False
        try:
            if self.feedback_error:
                raise ValueError(self.feedback_error)
            if self.observation_error:
                raise self.observation_error
            validate_feedback(self.feedback, self.profile, now_ns)
            validate_observation(self.observation, self.profile, now_ns)
            if self.keys.stopped:
                raise ValueError('stop_latched')
        except (ValueError, TypeError, KeyError) as exc:
            reason = str(exc)
            observation_pause = isinstance(exc, (ObservationStaleError, ObservationUnavailableError))
        ready = reason is None
        if (ready, reason or 'ready') != (self.ready, self.reason):
            self.keys.held.clear()
            self.ready, self.reason = ready, reason or 'ready'
            self._write('gate', now_ns, ready=ready, reason=self.reason, fresh_press_required=True)
        if observation_pause and not self.observation_paused:
            self.observation_paused = True
            self.observation_pause_started_ns = now_ns
            self.observation_pause_count += 1
            self._write('observation_pause', now_ns, reason=reason, intent_zero=True,
                        fresh_press_required=True)
        elif ready and self.observation_paused:
            self.observation_paused_ns += now_ns-self.observation_pause_started_ns
            self.observation_paused = False
            self.observation_pause_started_ns = None
            self.observation_recovery_count += 1
            self._write('observation_recovery', now_ns, intent_zero=True, fresh_press_required=True)
        return ready

    def _read_received(self, reader, now_ns):
        try:
            value, error = reader(), None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            value, error = None, exc
        # Real polling stamps receipt AFTER I/O. Fixed synthetic clocks remain
        # explicit; no saved timestamp is replaced or made current.
        received = self.receipt_clock() if self.receipt_clock is not None else now_ns
        self._time(received)
        return value, error, received

    def poll_sources(self, now_ns, *, observation_due=True):
        self._require_open()
        self._time(now_ns)
        result, error, now_ns = self._read_received(self.source.read_feedback, now_ns)
        try:
            if error is not None:
                raise error
            feedback, digest = result
            validate_feedback(feedback, self.profile, now_ns)
            if feedback['timestamp_ns'] < self.last_feedback_stamp:
                raise ValueError('Owner feedback timestamp went backwards')
            if feedback['timestamp_ns'] == self.last_feedback_stamp and digest != self.last_feedback_hash:
                raise ValueError('Owner feedback changed at the same timestamp')
            self.feedback = copy.deepcopy(feedback)
            self.feedback_error = None
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.feedback, self.feedback_error = None, str(exc)
        else:
            if digest != self.last_feedback_hash:
                self._write('current_owner_feedback', now_ns, feedback=feedback, source_sha256=digest,
                            purpose='current_gate_only_not_observation_state')
                self.last_feedback_stamp, self.last_feedback_hash = feedback['timestamp_ns'], digest
        if observation_due:
            result, error, now_ns = self._read_received(self.source.read_observation, now_ns)
            try:
                if error is not None:
                    raise error
                record = result
                obs, stamps = record['observation'], record['metadata']['source_timestamps_ns']
                if obs.sequence < self.last_candidate_sequence:
                    raise ValueError('Observation sequence went backwards')
                if (obs.created_ns < self.last_observation_created_ns or
                        (self.last_observation_stamps is not None and
                         any(a < b for a, b in zip(stamps, self.last_observation_stamps)))):
                    raise ValueError('Observation source or creation timestamp went backwards')
                try:
                    validate_observation(record, self.profile, now_ns)
                except ObservationStaleError:
                    # An age-rejected but structurally valid publication still
                    # establishes monotonicity for the next candidate.
                    self.last_candidate_sequence = obs.sequence
                    self.last_observation_stamps = list(stamps)
                    self.last_observation_created_ns = obs.created_ns
                    raise
                self.last_candidate_sequence = obs.sequence
                self.last_observation_stamps = list(stamps)
                self.last_observation_created_ns = obs.created_ns
                self.observation, self.observation_error = record, None
            except (ObservationStaleError, ObservationUnavailableError) as exc:
                self.observation, self.observation_error = None, exc
            except Exception as exc:
                self.observation, self.observation_error = None, exc
                self.keys.held.clear()
                self.ready = False
                raise
            else:
                obs, stamps = record['observation'], record['metadata']['source_timestamps_ns']
                if obs.sequence != self.last_observation_sequence:
                    changed = [stamp not in seen for stamp, seen in zip(stamps, self.seen_stamps)]
                    self._write('observation', now_ns, metadata=record['metadata'],
                                metadata_path=record['metadata_path'], metadata_sha256=record['metadata_sha256'],
                                source_timestamp_first_seen=changed,
                                source_order=['main_rgb', 'wrist_rgb', 'raw_motor_rad'],
                                original_state_timestamp_ns=stamps[2],
                                current_feedback_not_joined_as_original_state=True)
                    for stamp, seen in zip(stamps, self.seen_stamps):
                        seen.add(stamp)
                    self.last_observation_sequence = obs.sequence
                    self.observation_count += 1
        self._gate(now_ns)

    def input_event(self, kind, key, now_ns, *, repeat_hint=False):
        self._require_open()
        self._time(now_ns)
        self._gate(now_ns)
        event = dict(event_id='diagnostic:'+str(self.counter), received_ns=now_ns,
                     clock_domain=CLOCK, kind=kind, key=key)
        repeat = kind == 'key_down' and (key in self.physical_keys or repeat_hint)
        accepted = self.ready and not repeat
        if kind in ('key_down', 'key_up'):
            if key != self.profile['deadman_key'] and key not in self.keys.bindings:
                raise ValueError('Unmapped key')
            if kind == 'key_down':
                self.physical_keys.add(key)
            else:
                self.physical_keys.discard(key)
        if kind not in ('key_down', 'key_up', 'heartbeat', 'focus_lost', 'stop'):
            raise ValueError('Unknown keyboard event')
        if kind not in ('key_down', 'key_up') and key is not None:
            raise ValueError('Non-key events require key=null')
        if accepted or kind in ('key_up', 'focus_lost', 'stop'):
            self.keys.feed(event)
            self.keys.pending_events.clear()
        self.counter += 1
        self._write('keyboard', now_ns, event=event, accepted=accepted, repeat=repeat, gate=self.reason)
        if kind == 'stop':
            self.close(now_ns, reason='stop')

    def sample_intent(self, now_ns):
        self._require_open()
        self._time(now_ns)
        ready = self._gate(now_ns)
        values, reason = self.keys.intent(now_ns)
        if not ready:
            values, reason = np.zeros(7), self.reason
        row = dict(intent_index=self.intent_count, reason=reason, gate_ready=ready,
                   frame='policy_world', semantics='held_key_offset_intent_only',
                   translation_m=values[:3].tolist(), rotation_rad=values[3:6].tolist(),
                   gripper_intent=float(values[6]), held_keys=sorted(self.keys.held),
                   last_input_received_ns=self.keys.last_received,
                   latest_observation_sequence=(self.observation['observation'].sequence
                                                if self.observation else None),
                   latest_feedback_timestamp_ns=(self.feedback['timestamp_ns'] if self.feedback else None),
                   observation_usable=ready, executed_action=None)
        self._write('intent', now_ns, **row)
        self.intent_count += 1
        self.nonzero_intent_count += int(bool(np.any(values)))
        return row

    def close(self, now_ns, *, reason):
        if self.closed:
            return self.summary
        self._require_open()
        self._time(now_ns)
        self._gate(now_ns)  # Include expiry first noticed at Close/deadline.
        ended_observation_paused = self.observation_paused
        if self.observation_paused:
            self.observation_paused_ns += now_ns-self.observation_pause_started_ns
        self.keys.held.clear()
        self.keys.stopped = True
        self.ready = False
        self._write('terminal', now_ns, reason=reason, held_keys=[], intent_zero=True)
        summary = dict(complete=True, termination=reason, hardware_access=False,
                       training_ready=False, intent_records=self.intent_count,
                       nonzero_intent_records=self.nonzero_intent_count,
                       observation_records=self.observation_count,
                       observation_pause_count=self.observation_pause_count,
                       observation_recovery_count=self.observation_recovery_count,
                       observation_paused_ns=self.observation_paused_ns,
                       ended_observation_paused=ended_observation_paused,
                       observation_freshness=('pauses_observed' if self.observation_pause_count else
                                              'no_pause_observed' if self.observation_count else 'not_observed'),
                       unique_sensor_timestamps=[len(s) for s in self.seen_stamps],
                       keyboard_events=self.counter, executed_actions=0, source_mode=self.profile['source_mode'])
        try:
            self.writer.finish(summary)
        except Exception:
            self.failed = True
            raise
        self.closed, self.summary = True, summary
        return summary

    def abort(self, now_ns, error):
        self.keys.held.clear()
        self.keys.stopped = True
        self.ready = False
        if not self.failed and not self.closed:
            try:
                self._write('error', now_ns, error=str(error), complete=False)
            except Exception:
                pass
        self.failed = True
        self.writer.abort()


def run_tk(profile, observations, feedback, output, *, duration_s, source_fault=None,
           start_sources=None):
    """Call on the producing robot's desktop only after separate authorization."""
    validate_profile(profile)
    if profile['source_mode'] != 'owner_frame_snapshot':
        raise ValueError('Interactive diagnostic requires actual owner provenance')
    if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or not 0 < duration_s <= 3600:
        raise ValueError('Specify duration within one hour')
    deadline = time.monotonic()+duration_s
    import tkinter as tk  # Lazy import: offline validation never creates a GUI.
    root = tk.Tk()
    status = None
    writer = diagnostic = None
    errors, releases = [], {}
    sources_ready = start_sources is None
    next_heartbeat = 0.

    def fail(exc):
        errors.append(exc)
        try:
            if diagnostic is not None:
                diagnostic.abort(time.time_ns(), exc)
        except Exception as cleanup_error:
            errors.append(cleanup_error)
        finally:
            root.quit()

    def check_source():
        fault = source_fault() if source_fault is not None else None
        if fault is not None:
            raise RuntimeError('Source fault: '+str(fault))

    def emit(kind, key=None, *, repeat_hint=False):
        if diagnostic is None or diagnostic.closed or diagnostic.failed:
            return
        try:
            if sources_ready:
                check_source()
            diagnostic.input_event(kind, key, time.time_ns(), repeat_hint=repeat_hint)
            if diagnostic.closed:
                root.quit()
        except Exception as exc:
            fail(exc)

    def keydown(event):
        key = event.keysym.lower() if len(event.keysym) == 1 else event.keysym
        if key == 'Escape':
            emit('stop')
        elif key in diagnostic.keys.bindings or key == profile['deadman_key']:
            emit('key_down', key, repeat_hint=releases.get(key) == event.time)

    def keyup(event):
        key = event.keysym.lower() if len(event.keysym) == 1 else event.keysym
        if key in diagnostic.keys.bindings or key == profile['deadman_key']:
            # Immediate release, including deadman: no delayed release timer.
            # X11 repeat release/press pairs conservatively clear the intent;
            # their paired repeat press cannot be a fresh recovery press.
            releases[key] = event.time
            emit('key_up', key)

    def tick():
        nonlocal next_heartbeat
        try:
            check_source()
            now = time.monotonic()
            if now >= deadline:
                diagnostic.close(time.time_ns(), reason='duration_limit')
                root.quit()
                return
            # Check the newest complete publication on every tick, not a second
            # 50 ms schedule. Keep all immutable metadata, hash and payload checks.
            diagnostic.poll_sources(time.time_ns())
            if diagnostic.feedback_error:
                raise RuntimeError('Owner feedback invalid: '+diagnostic.feedback_error)
            if now >= next_heartbeat and root.focus_get() is not None:
                emit('heartbeat')
                next_heartbeat = now+.05
            if diagnostic.failed or diagnostic.closed:
                return
            row = diagnostic.sample_intent(time.time_ns())
            deadman = profile['deadman_key'].upper()
            if not row['gate_ready']:
                status.set('PAUSED | '+row['reason']+'\nIntent = ZERO. Release all keys; wait for fresh '+
                           'sources, then hold '+deadman+' + a direction key.')
            else:
                held = profile['deadman_key'] in row['held_keys']
                status.set('INTENT ONLY | SOURCE READY | '+deadman+': '+('held' if held else 'not held')+
                           '\nHold '+deadman+' + direction (short press). '+row['reason']+'\n'+
                           str(row['translation_m'])+' m, yaw '+str(row['rotation_rad'][2])+
                           ' rad, gripper '+str(row['gripper_intent']))
            root.after(20, tick)
        except Exception as exc:
            fail(exc)

    try:
        root.title('Disabled keyboard diagnostic: intent only, NO robot commands')
        root.geometry('650x220')
        status = tk.StringVar(value=('Preparing disabled sources. Release all keys before starting.'
                                    if start_sources is not None else
                                    'Waiting for existing disabled-owner files. No source is started.'))
        tk.Label(root, textvariable=status, wraplength=620).pack(padx=15, pady=15)
        tk.Label(root, text='W/S X, A/D Y, R/F Z, J/L yaw, G/H gripper\nHold '+profile['deadman_key']+
                 '; release all keys after a pause. Escape / Close ends logging.').pack()
        writer = DiagnosticWriter(output, profile)
        diagnostic = DisabledKeyboardDiagnostic(profile, PublishedDisabledSource(observations, feedback), writer,
                                                receipt_clock=time.time_ns)
        root.bind('<KeyPress>', keydown)
        root.bind('<KeyRelease>', keyup)
        root.bind('<FocusOut>', lambda event: emit('focus_lost'))
        root.protocol('WM_DELETE_WINDOW', lambda: emit('stop'))
        if start_sources is not None:
            # Construct and render Tk before any live snapshot can age. No poll
            # runs here, so keys stay rejected and physical held keys are tracked.
            root.update()
            if not errors and not diagnostic.closed:
                if time.monotonic() >= deadline:
                    raise TimeoutError('Keyboard deadline reached during GUI startup')
                start_sources()
                # Drain startup input while still unready. Retaining physical_keys
                # rejects a held/repeated key after readiness until release/repress.
                root.update()
                sources_ready = True
        if not errors and not diagnostic.closed:
            root.after(0, tick)
            root.mainloop()
        if errors:
            raise errors[0]
        if not diagnostic.closed:
            raise RuntimeError('GUI ended without terminal record')
        return diagnostic.summary
    except BaseException as exc:
        try:
            if diagnostic is not None and not diagnostic.closed:
                diagnostic.abort(time.time_ns(), exc)
            elif writer is not None and not writer.closed:
                writer.abort()
        except Exception:
            pass  # Preserve the original error; always destroy the UI below.
        raise
    finally:
        root.destroy()


def validate_saved_capture(capture, output):
    """Historical validation at original publication times; no keyboard simulation."""
    capture, output = Path(capture), Path(output)
    feedbacks = {}
    for line in (capture/'owner/readonly_events.jsonl').read_text(encoding='utf-8').splitlines():
        event = json.loads(line)
        if event['kind'] == 'native_readonly_feedback':
            feedback = event['data']['feedback']
            feedbacks.setdefault(feedback['timestamp_ns'], []).append(feedback)
    paths = sorted((capture/'pipeline/observations').glob('observation_*.json'),
                   key=lambda p: int(p.stem.split('_')[-1]))
    if not paths:
        raise ValueError('No saved observations')
    seen, records, session = [set(), set(), set()], [], None
    for path in paths:
        raw = path.read_bytes()
        metadata = json.loads(raw)
        obs = read_published(path)
        if session is None:
            session = obs.session
        stamps = metadata['source_timestamps_ns']
        candidates = feedbacks.get(stamps[2], [])
        if not candidates:
            raise ValueError('No exact original-state feedback timestamp join')
        # These values only build a schema validator, never generate keys/intent.
        profile = diagnostic_profile(session=session, translation_m=.01, yaw_deg=1.,
                                      deadman_key='space', input_timeout_ns=100_000_000)
        validate_observation(dict(observation=obs), profile, obs.created_ns)
        for feedback in candidates:
            validate_feedback(feedback, profile, obs.created_ns)
        with np.load(obs.input_path, allow_pickle=False) as data:
            if not all(np.array_equal(data['raw_motor_rad'], f['qpos_rad']) for f in candidates):
                raise ValueError('Original-state feedback and payload differ')
        first_seen = [stamp not in known for stamp, known in zip(stamps, seen)]
        for stamp, known in zip(stamps, seen):
            known.add(stamp)
        records.append(dict(identity=obs.identity(), created_ns=obs.created_ns,
                            source_timestamps_ns=stamps, metadata_sha256=_digest(raw),
                            payload_sha256=obs.payload_sha256, source_timestamp_first_seen=first_seen))
    summary = dict(passed=True, scope='historical_saved_sensor_validation_only', session=session,
                   observations=len(records), exact_state_joins=len(records),
                   unique_sensor_timestamps=[len(s) for s in seen], keyboard_events=0,
                   timestamps_rewritten=False, hardware_access=False, training_ready=False,
                   current_liveness_validated=False, records=records)
    output.mkdir(parents=True, exist_ok=False)
    with (output/'validation.json').open('x', encoding='utf-8') as f:
        f.write(_json(summary)+'\n')
    return {k:v for k,v in summary.items() if k != 'records'}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    run = commands.add_parser('run', help='Focused local GUI; read existing files only')
    for name in ('profile', 'observations', 'feedback', 'output'):
        run.add_argument('--'+name, type=Path, required=True)
    run.add_argument('--duration-s', type=float, required=True)
    verify = commands.add_parser('validate-saved', help='Validate preserved capture without keyboard events')
    verify.add_argument('--capture', type=Path, required=True)
    verify.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == 'run':
            result = run_tk(json.loads(args.profile.read_text(encoding='utf-8')), args.observations,
                            args.feedback, args.output, duration_s=args.duration_s)
        else:
            result = validate_saved_capture(args.capture, args.output)
    except Exception as exc:
        result = dict(complete=False, passed=False, error=repr(exc), hardware_access=False)
    print(_json(result))
    return 0 if result.get('complete', result.get('passed', False)) else 2


if __name__ == '__main__':
    raise SystemExit(main())

