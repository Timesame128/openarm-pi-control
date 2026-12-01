"""Explicit test-service contract, not an OpenPI checkpoint adapter."""
import base64
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros2_offline_20261019"))
from mock_model import JOINTS, NAMESPACE, PLUGIN, load_mock_model

SCHEMA = "openarm_mock_flow_v1"
PERIOD = 0.2


def state_vector(value):
    q = np.asarray(value, dtype=np.float64)
    if q.shape != (16,) or not np.isfinite(q).all():
        raise ValueError("Expected 16 finite model joint positions")
    return q


def validate_observation(obs):
    if (obs.get("schema") != SCHEMA or obs.get("hardware_control") is not False or
            obs.get("state_source") != "ros2_mock" or obs.get("joint_order") != JOINTS):
        raise ValueError("Only the explicit ROS2 mock observation contract is accepted")
    q = state_vector(obs["state"])
    now = time.time_ns()
    for key in ("image_timestamp_ns", "state_timestamp_ns"):
        if not -5_000_000 <= now - int(obs[key]) <= 700_000_000:
            raise ValueError("Observation is stale or future-dated")
    if abs(obs["image_timestamp_ns"] - obs["state_timestamp_ns"]) > 150_000_000:
        raise ValueError("Image and state host timestamps differ by more than 150 ms")
    if not isinstance(obs.get("prompt"), str) or not obs["prompt"].strip():
        raise ValueError("Task text is missing")
    if obs.get("image_encoding") != "jpeg_224x224":
        raise ValueError("Unexpected image encoding")
    data = base64.b64decode(obs["image_jpeg_base64"], validate=True)
    bgr = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if bgr is None or bgr.shape != (224, 224, 3):
        raise ValueError("Invalid 224x224 JPEG image")
    return q, bgr


def test_policy(obs):
    """A deterministic image/state-dependent transport test, with no learned model."""
    q, bgr = validate_observation(obs)
    brightness = float(bgr.mean()) / 255.0
    phase = float(obs["sequence"]) * 0.15
    target = q.copy()
    target[6] = 0.004 * (1.0 + np.sin(phase)) * (0.5 + 0.5 * brightness)
    target[14] = 0.004 * (1.0 + np.cos(phase)) * (0.5 + 0.5 * brightness)
    target[7] = 0.008 * (1.0 + np.sin(phase))
    target[15] = -0.008 * (1.0 + np.cos(phase))
    return {
        "schema": SCHEMA, "hardware_control": False,
        "source": "deterministic_test_service", "learned_policy": False,
        "request_id": obs["request_id"], "sequence": obs["sequence"],
        "observation_timestamp_ns": obs["state_timestamp_ns"],
        "issued_timestamp_ns": time.time_ns(), "joint_order": JOINTS,
        "semantics": "absolute_model_joint_rad", "sample_period_s": PERIOD,
        "actions": np.linspace(q, target, 6)[1:].tolist(),
        "image_mean": brightness,
    }


def bounded_targets(chunk, current, anchor, manifest):
    """Reject malformed responses; bound every zero-end-velocity cubic segment."""
    if (chunk.get("schema") != SCHEMA or chunk.get("hardware_control") is not False or
            chunk.get("source") != "deterministic_test_service" or
            chunk.get("learned_policy") is not False or chunk.get("joint_order") != JOINTS or
            chunk.get("semantics") != "absolute_model_joint_rad" or
            chunk.get("sample_period_s") != PERIOD):
        raise ValueError("Unexpected test action contract")
    if not 0 <= time.time_ns() - int(chunk["observation_timestamp_ns"]) <= 1_200_000_000:
        raise ValueError("Action response is stale")
    if not -5_000_000 <= time.time_ns() - int(chunk["issued_timestamp_ns"]) <= 1_200_000_000:
        raise ValueError("Action issue time is invalid")
    raw = np.asarray(chunk["actions"], dtype=np.float64)
    if raw.shape != (5, 16) or not np.isfinite(raw).all():
        raise ValueError("Expected five finite 16-joint test actions")
    current, anchor = state_vector(current), state_vector(anchor)
    if any(manifest["joints"][j]["unit"] != "rad" for j in JOINTS):
        raise ValueError("This test configuration requires the installed revolute model")
    lower = np.maximum([manifest["joints"][j]["lower"] for j in JOINTS],
                       anchor - np.deg2rad(2.0))
    upper = np.minimum([manifest["joints"][j]["upper"] for j in JOINTS],
                       anchor + np.deg2rad(2.0))
    # Cubic with zero velocities at both endpoints: vmax=1.5*dq/dt,
    # amax=6*dq/dt^2. Apply these command-curve bounds at every segment.
    max_step = min(np.deg2rad(2.0) * PERIOD / 1.5,
                   np.deg2rad(8.0) * PERIOD ** 2 / 6.0)
    result, last = [], current.copy()
    for row in raw:
        goal = np.clip(row, lower, upper)
        last = last + np.clip(goal - last, -max_step, max_step)
        result.append(last.copy())
    return np.asarray(result), int(np.count_nonzero(np.abs(raw - result) > 1e-10))
