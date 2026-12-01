"""Offline bridge for the extracted Dora keyboard/UI/recorder protocol.

Reuses pure upstream definitions, never starts Dora, UI, drivers or cameras.
Arm commands below only gate offline inputs; they do not start/stop hardware.
"""
import copy
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from openarm_control.compat.dora_collection import CARTESIAN_KEY_MAP, Episode, State, extract_qpos
from openarm_control.recording.demonstrations import pack_episode
from openarm_control.sensing.keyboard_teacher import KeyboardTeacher, _vector
from openarm_control.sensing.observations import integer, read_published


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def dora_keyboard_profile(base, *, translation_m, yaw_deg):
    """Reuse upstream key layout with explicit current-contract target magnitudes."""
    if (type(translation_m) not in (int, float) or type(yaw_deg) not in (int, float)
            or not math.isfinite(translation_m) or not math.isfinite(yaw_deg)
            or not 0 < translation_m <= .05 or not 0 < math.radians(yaw_deg) <= .5):
        raise ValueError("Specify translation/yaw within the existing seven-dimensional action range")
    semantics = {"X +":(0,1), "X -":(0,-1), "Y +":(1,1), "Y -":(1,-1),
                 "Z +":(2,1), "Z -":(2,-1), "Yaw +":(5,1), "Yaw -":(5,-1),
                 "Gripper Close":(6,1), "Gripper Open":(6,-1)}
    bindings = {}
    for key, meaning in CARTESIAN_KEY_MAP.items():
        axis, sign = semantics[meaning]
        row = [0.]*7
        row[axis] = sign*(translation_m/.05 if axis < 3 else math.radians(yaw_deg)/.5 if axis == 5 else 1.)
        bindings[key] = row
    profile = copy.deepcopy(base)
    profile.update(bindings=bindings, frame="policy_world", action_space="libero_delta_7",
                   keyboard_layout="upstream_dora_cartesian",
                   input_semantics="held_key_target_offset_not_upstream_persistent_absolute_target")
    KeyboardTeacher(profile)  # Validate the complete explicit configuration.
    return profile


def decode_dora_qpos(value):
    """Reuse upstream struct/flat/nested parsing, then enforce finite eight-axis data."""
    rows = value.to_pylist()
    if not rows:
        raise ValueError("Invalid Dora qpos payload")
    first = rows[0]
    if isinstance(first, dict):
        values = next((first[k] for k in ("qpos", "new_position", "position") if first.get(k) is not None), None)
    else:
        values = first if isinstance(first, (list, tuple)) else rows
    if isinstance(values, (list, tuple, np.ndarray)) and any(isinstance(v, (bool, np.bool_)) for v in values):
        raise ValueError("Boolean joint feedback is not numeric measurement")
    _vector(values, 8)  # Reject text before the upstream float conversion.
    result = extract_qpos(_SavedArrow(rows))
    if result is None:
        raise ValueError("Invalid Dora qpos payload")
    return _vector(result, 8).tolist()


class DoraOfflineCollection:
    """One episode; separate recording and input-gate state, no physical owner."""
    def __init__(self, profile):
        self.profile = copy.deepcopy(profile)
        KeyboardTeacher(self.profile)
        self.state = State()
        self.state.arm_status_left = "unverified"
        self.state.arm_status_right = "unused_unverified"
        self.episode = None
        self.teacher = None
        self.gate = "PAUSED"
        self.resume_boundary = -1
        self.last_time = -1
        self.ids = set()
        self.rows, self.audit = [], []
        self.finished = False
        self.outcome = None
        self.disposition = "retain"

    def _time(self, stamp):
        integer(stamp, "received_ns")
        if stamp < self.last_time:
            raise ValueError("Protocol time went backwards")

    def command(self, *, event_id, channel, value, received_ns, metadata=None):
        self._time(received_ns)
        if not isinstance(event_id, str) or not event_id or event_id in self.ids:
            raise ValueError("Missing or repeated protocol event ID")
        if not self.state.running:
            raise ValueError("Collection is closed")
        metadata = {} if metadata is None else copy.deepcopy(metadata)
        if channel == "command":
            if value == "start":
                if self.state.collecting or self.finished:
                    raise ValueError("One episode per adapter; duplicate/restart cannot replace data")
                number = integer(metadata.get("episode_number"), "episode_number")
                task_index = integer(metadata.get("task_index"), "task_index")
                self.episode = Episode(number=number, task_index=task_index)
                self.state.episode_number, self.state.task_index = number, task_index
                self.state.collecting = True
                self.teacher = None
                self.gate = "PAUSED"
            elif value in ("success", "fail", "cancel"):
                if not self.state.collecting:
                    raise ValueError("No active episode to finish")
                if value == "success" and not self.rows:
                    raise ValueError("Empty episode cannot be marked successful")
                self.outcome = {"success":"success", "fail":"failure", "cancel":"aborted"}[value]
                self.disposition = "discarded_preserved_for_audit" if value == "cancel" else "retain"
                self.episode.success = value == "success"
                self.state.collecting = False
                self.finished = True
                self.teacher = None
                self.gate = "PAUSED"
            elif value == "quit":
                if self.state.collecting:
                    self.outcome = "aborted"
                    self.state.collecting = False
                    self.finished = True
                self.state.running = False
                self.teacher = None
                self.gate = "CLOSED"
            else:
                raise ValueError("Unknown recording command")
        elif channel == "arm_command":
            if value == "stop":
                self.teacher = None
                self.gate = "PAUSED"
                self.state.arm_status_left = "stop_requested_not_observed"
            elif value == "start":
                if not self.state.collecting or self.gate != "PAUSED":
                    raise ValueError("Resume requires an active episode and paused input gate")
                self.teacher = KeyboardTeacher(self.profile)
                self.resume_boundary = received_ns
                self.gate = "WAITING_FRESH_OWNER"
                self.state.arm_status_left = "start_requested_not_observed"
            else:
                raise ValueError("Unknown arm command")
        else:
            raise ValueError("Unknown command channel; recording and arm control are distinct")
        self.ids.add(event_id)
        self.last_time = received_ns
        self.audit.append(dict(kind="command", event_id=event_id, channel=channel, value=value,
                               received_ns=received_ns, metadata=metadata, gate=self.gate,
                               collecting=self.state.collecting, hardware_command_sent=False))

    def key_event(self, event):
        self._time(event["received_ns"])
        if not self.state.collecting or self.gate != "READY":
            raise ValueError("Keyboard input is not queued while paused or awaiting fresh owner")
        if event["received_ns"] <= self.resume_boundary or event["event_id"] in self.ids:
            raise ValueError("Old or repeated key event after resume")
        self.teacher.feed(event)
        self.ids.add(event["event_id"])
        self.last_time = event["received_ns"]
        self.audit.append(dict(kind="keyboard", event=copy.deepcopy(event), hardware_command_sent=False))

    def sample(self, observation, feedback, now_ns, *, phase):
        self._time(now_ns)
        if not self.state.collecting or self.gate not in ("WAITING_FRESH_OWNER", "READY"):
            raise ValueError("Collection input gate is paused")
        try:
            if (observation.observation_ns < self.resume_boundary
                    or feedback.get("timestamp_ns", -1) < self.resume_boundary
                    or any(t < self.resume_boundary for t in feedback.get("axis_timestamp_ns", []))):
                raise ValueError("Resume requires new sensor and owner timestamps, not a refreshed old target")
            if feedback.get("phase") not in ("READY", "RUNNING") or feedback.get("motor_status_codes") != [1]*8:
                raise ValueError("Saved owner is not ready and enabled")
            if self.rows and (observation.sequence <= self.rows[-1]["teacher_action"]["sequence"]
                              or observation.observation_ns <= self.rows[-1]["teacher_action"]["observation_ns"]):
                raise ValueError("Observation cannot be replayed across pause/resume")
            row = self.teacher.sample(observation, feedback, now_ns, phase=phase)
        except Exception as exc:
            self.teacher = None
            self.gate = "PAUSED"
            self.last_time = now_ns
            self.audit.append(dict(kind="sample_rejected", received_ns=now_ns, error=repr(exc),
                                   gate=self.gate, hardware_command_sent=False))
            raise
        self.gate = "READY"
        self.state.arm_status_left = "saved_owner_ready_not_live"
        self.last_time = now_ns
        self.rows.append(copy.deepcopy(row))
        # The reused container's action fields mean executed joint targets.
        # Teacher actions are seven-dimensional and stay in their separate file.
        self.episode.left_observation_timestamps.append(feedback["timestamp_ns"])
        self.episode.left_observations.append(copy.deepcopy(feedback["qpos_rad"]))
        self.audit.append(dict(kind="sample", received_ns=now_ns, identity=observation.identity(),
                               command_id=row["teacher_action"]["command_id"], gate=self.gate,
                               hardware_command_sent=False))
        return row

    def export(self, observations, output, *, episode_id, task):
        if not self.finished or self.episode is None:
            raise ValueError("Finish the episode before export")
        output = Path(output)
        output.mkdir(parents=True, exist_ok=False)
        values = {
            "keyboard_profile.json": _json(self.profile)+"\n",
            "upstream_episode_container.json": _json(asdict(self.episode))+"\n",
            "ui_state.json": _json(asdict(self.state))+"\n",
            "protocol_audit.jsonl": "".join(_json(row)+"\n" for row in self.audit),
            "keyboard_inputs.jsonl": "".join(_json(row)+"\n" for row in self.rows),
            "teacher_actions.jsonl": "".join(_json(row["teacher_action"])+"\n" for row in self.rows)}
        for name, content in values.items():
            with (output/name).open("x", encoding="utf-8") as stream:
                stream.write(content)
        archive = pack_episode(observations, output/"teacher_actions.jsonl", output/"episode",
                               episode_id=episode_id, task=task, outcome=self.outcome) if self.rows else None
        summary = dict(passed=True, episode_id=episode_id, steps=len(self.rows), outcome=self.outcome,
                       disposition=self.disposition, archive=archive,
                       upstream_left_actions_populated=False, hardware_access=False,
                       live_owner_connected=False, training_ready=False,
                       files_sha256={name:hashlib.sha256((output/name).read_bytes()).hexdigest() for name in values})
        with (output/"collection.json").open("x", encoding="utf-8") as stream:
            stream.write(_json(summary)+"\n")
        return summary


class _SavedArrow:
    def __init__(self, rows):
        self.rows = rows
    def to_pylist(self):
        return copy.deepcopy(self.rows)


def replay_dora_collection(observations, events, profile, output, *, episode_id, task):
    """Read an offline protocol trace; no Dora or Arrow runtime is imported."""
    observations = Path(observations)
    trace = [json.loads(line) for line in Path(events).read_text(encoding="utf-8").splitlines() if line.strip()]
    session = DoraOfflineCollection(json.loads(Path(profile).read_text(encoding="utf-8")))
    for row in trace:
        if row["type"] == "command":
            session.command(**{key:value for key,value in row.items() if key != "type"})
        elif row["type"] == "keyboard":
            session.key_event(row["event"])
        elif row["type"] == "sample":
            observation = read_published(observations/f"observation_{integer(row['sequence'], 'sequence')}.json")
            feedback = copy.deepcopy(row["feedback"])
            if "dora_qpos_payload" in feedback:
                decoded = decode_dora_qpos(_SavedArrow(feedback["dora_qpos_payload"]))
                if "qpos_rad" in feedback and not np.array_equal(_vector(feedback["qpos_rad"], 8), decoded):
                    raise ValueError("Conflicting canonical and Dora qpos values")
                feedback["qpos_rad"] = decoded
            session.sample(observation, feedback, row["sampled_ns"], phase=row["phase"])
        else:
            raise ValueError("Unknown trace row type")
    return session.export(observations, output, episode_id=episode_id, task=task)
