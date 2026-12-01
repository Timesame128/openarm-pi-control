"""File-driven keyboard teacher adapter. No keyboard hook, device or network I/O.

The caller supplies saved owner feedback and published observations. Native
runtime admission is deliberately not wired; preview uses only the existing
pure ContinuousReference math, never ScopedNativeProvider or RuntimeOwner.
"""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np

from openarm_control.recording.demonstrations import (
    CLOCK, MAX_SENSOR_AGE_NS, SOURCES, pack_episode)
from openarm_control.sensing.observations import integer, read_published, sha256
from openarm_control.sensing.keyboard_input import KeyIntentState


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def _vector(value, size):
    out = np.asarray(value)
    if out.shape != (size,) or out.dtype.kind not in "fiu" or not np.isfinite(out).all():
        raise ValueError("Expected finite numeric vector")
    return out.astype(float)


class KeyboardTeacher(KeyIntentState):
    """Explicit key mapping and host-received events, sampled against observations."""
    def __init__(self, profile):
        self.profile = copy.deepcopy(profile)
        p = self.profile
        if (p.get("schema") != "keyboard_teacher_profile_v1"
                or p.get("clock_domain") != CLOCK
                or p.get("action_space") != "libero_delta_7"
                or p.get("frame") != "policy_world"
                or p.get("source") not in SOURCES):
            raise ValueError("Unsupported explicit keyboard profile")
        if not isinstance(p.get("session"), str) or not p["session"]:
            raise ValueError("Missing session")
        integer(p.get("generation"), "generation")
        if p["generation"] < 1:
            raise ValueError("Keyboard collection requires a positive bound generation")
        integer(p.get("input_timeout_ns"), "input_timeout_ns")
        if p["input_timeout_ns"] == 0:
            raise ValueError("Specify a positive input timeout")
        deadman = p.get("deadman_key")
        if not isinstance(deadman, str) or not deadman:
            raise ValueError("Specify a deadman key")
        bindings = p.get("bindings")
        if not isinstance(bindings, dict) or not bindings or deadman in bindings:
            raise ValueError("Specify motion keys separate from the deadman key")
        self.bindings = {}
        for key, values in bindings.items():
            if not isinstance(key, str) or not key:
                raise ValueError("Invalid key name")
            vector = _vector(values, 7)
            if np.max(np.abs(vector)) > 1 or not np.any(vector):
                raise ValueError("Key values must be explicit nonzero normalized actions within [-1,1]")
            self.bindings[key] = vector
        self.profile_sha256 = hashlib.sha256(_json(p).encode("utf-8")).hexdigest()
        super().__init__(self.bindings, p["deadman_key"], p["input_timeout_ns"])
        self.last_sequence = self.last_source = -1

    def sample(self, observation, feedback, now_ns, *, phase):
        integer(now_ns, "sample timestamp")
        p = self.profile
        if now_ns <= self.last_sample or (self.last_received is not None and self.last_received > now_ns):
            raise ValueError("Sample time reversed or has future keyboard input")
        if (observation.session != p["session"] or observation.generation != p["generation"]
                or observation.sequence <= self.last_sequence or observation.observation_ns <= self.last_source):
            raise ValueError("Observation identity/generation/order changed")
        if not observation.created_ns <= now_ns <= observation.observation_ns+MAX_SENSOR_AGE_NS:
            raise ValueError("Observation is stale or not yet published")
        expected = "synthetic_protocol_fixture" if p["source"] == "synthetic_fixture" else "owner_frame_snapshot"
        if observation.source_mode != expected:
            raise ValueError("Observation provenance does not match keyboard source")
        if sha256(observation.input_path) != observation.payload_sha256:
            raise ValueError("Observation bytes changed")
        if (feedback.get("owner") != "openarm_left_runtime" or feedback.get("interface") != "can1"
                or feedback.get("session") != p["session"] or feedback.get("generation") != p["generation"]):
            raise ValueError("Feedback is not from the bound left owner")
        stamps = [feedback.get("timestamp_ns")] + list(feedback.get("axis_timestamp_ns", []))
        if len(stamps) != 9 or any(type(x) is not int or not 0 <= now_ns-x <= 100_000_000 for x in stamps):
            raise ValueError("Incomplete, future or stale owner feedback")
        _vector(feedback.get("qpos_rad"), 8)
        if not isinstance(phase, str) or not phase.strip():
            raise ValueError("Missing task phase")
        values, reason = self.intent(now_ns)
        command = dict(command_id=f"{p['session']}:keyboard:{observation.sequence}",
                       **observation.identity(), action_timestamp_ns=now_ns, clock_domain=CLOCK,
                       source=p["source"], action_space="libero_delta_7",
                       values=values.tolist(), phase=phase)
        result = dict(teacher_action=command, keyboard_input=dict(
            device="keyboard", frame=p["frame"], profile_sha256=self.profile_sha256,
            last_received_ns=self.last_received, held_keys=sorted(self.held),
            reason=reason, events=copy.deepcopy(self.pending_events)),
            owner_feedback=copy.deepcopy(feedback), hardware_access=False)
        self.last_sample, self.last_sequence, self.last_source = now_ns, observation.sequence, observation.observation_ns
        self.pending_events.clear()
        return result


def preview_reference(reference, sample):
    """Adapt to the existing mathematical action interface, never a live provider."""
    from openarm_control.motion.cartesian_reference import ContinuousReference
    if type(reference) is not ContinuousReference:
        raise TypeError("Preview requires the pure ContinuousReference, not a live provider")
    command = sample["teacher_action"]
    if command["action_space"] != "libero_delta_7" or command["source"] not in SOURCES:
        raise ValueError("Expected explicit teacher command")
    now = command["action_timestamp_ns"]
    values = _vector(command["values"], 7)
    active = bool(np.any(values))
    # action_shadow is an internal compatibility shape for the unchanged math.
    # The external result stays labelled keyboard_teacher, never policy output.
    event = dict(kind="action_shadow" if active else "hold", tick_ns=now,
                 session=command["session"], sequence=command["sequence"], row=0,
                 generation=command["generation"], observation_ns=command["observation_ns"],
                 received_ns=now, original_action=values.tolist(), native_action_scale=1.,
                 hardware_control=False, execution_eligible=False, actions_executed=0)
    result = reference.step(event, sample["owner_feedback"], now)
    result.pop("prediction_timing", None)
    result.update(source_kind="keyboard_teacher" if active else "hold",
                  teacher_command_id=command["command_id"], teacher_source=command["source"],
                  input_reason=sample["keyboard_input"]["reason"],
                  integration_scope="offline_reference_preview_only")
    return result


def replay_keyboard_events(observations, events, samples, profile, output, *,
                           episode_id, task, outcome="unknown"):
    """Replay saved events and owner snapshots, then pack an unqualified episode."""
    observations, events, samples, profile, output = map(Path, (observations, events, samples, profile, output))
    event_bytes, sample_bytes, profile_bytes = events.read_bytes(), samples.read_bytes(), profile.read_bytes()
    inputs = [json.loads(line) for line in event_bytes.decode("utf-8").splitlines() if line.strip()]
    ticks = [json.loads(line) for line in sample_bytes.decode("utf-8").splitlines() if line.strip()]
    if not ticks:
        raise ValueError("No sampling rows")
    teacher = KeyboardTeacher(json.loads(profile_bytes))
    rows = []
    cursor = 0
    for tick in ticks:
        now = integer(tick["sampled_ns"], "sampled_ns")
        while cursor < len(inputs) and integer(inputs[cursor]["received_ns"], "received_ns") <= now:
            teacher.feed(inputs[cursor])
            cursor += 1
        observation = read_published(observations/f"observation_{integer(tick['sequence'], 'sequence')}.json")
        rows.append(teacher.sample(observation, tick["feedback"], now, phase=tick["phase"]))
    if cursor != len(inputs):
        raise ValueError("Keyboard events remain after the last sample; include the terminal sample")
    output.mkdir(parents=True, exist_ok=False)
    for name, data in (("keyboard_profile.json", profile_bytes), ("keyboard_events.jsonl", event_bytes),
                       ("owner_samples.jsonl", sample_bytes)):
        (output/name).write_bytes(data)
    actions = output/"teacher_actions.jsonl"
    actions.write_text("".join(_json(row["teacher_action"])+"\n" for row in rows), encoding="utf-8")
    (output/"keyboard_inputs.jsonl").write_text("".join(_json(row)+"\n" for row in rows), encoding="utf-8")
    summary = pack_episode(observations, actions, output/"episode",
                           episode_id=episode_id, task=task, outcome=outcome)
    summary.update(input_device="keyboard", keyboard_events=len(inputs), profile_sha256=teacher.profile_sha256,
                   reference_preview_generated=False, live_owner_connected=False)
    (output/"keyboard_replay.json").write_text(_json(summary)+"\n", encoding="utf-8")
    return summary
