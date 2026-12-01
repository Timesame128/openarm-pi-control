"""Eight model-joint angles, two RGB views, and a separate single-left test schema."""
import base64
import time

import cv2
import numpy as np

from single_model import JOINTS

SCHEMA = "openarm_single_left_mock_v1"
VIEWS = ("main", "left_wrist")
PERIOD = 0.2


def vector(value):
    q = np.asarray(value, dtype=np.float64)
    if q.shape != (8,) or not np.isfinite(q).all():
        raise ValueError("Expected exactly eight finite LEFT model-joint angles")
    return q


def validate_observation(obs):
    if (obs.get("schema") != SCHEMA or obs.get("arm_side") != "left" or
            obs.get("hardware_control") is not False or obs.get("state_source") != "ros2_mock" or
            obs.get("state_unit") != "model_joint_rad" or obs.get("joint_order") != JOINTS):
        raise ValueError("Observation is not the explicit single-left mock contract")
    q = vector(obs["state"])
    if type(obs.get("sequence")) is not int or obs["sequence"] < 0:
        raise ValueError("Invalid observation sequence")
    if not isinstance(obs.get("prompt"), str) or not obs["prompt"].strip():
        raise ValueError("Task text is missing")
    if obs.get("view_order") != list(VIEWS) or set(obs.get("images", {})) != set(VIEWS):
        raise ValueError("Both main and left_wrist images are required")
    now, decoded, stamps, devices = time.time_ns(), {}, [int(obs["state_timestamp_ns"])], []
    for view in VIEWS:
        frame = obs["images"][view]
        if frame.get("view") != view or frame.get("camera_source") != "real" or frame.get("encoding") != "jpeg_224x224":
            raise ValueError("Incorrect image view, source or encoding")
        devices.append(frame.get("device"))
        stamp = int(frame["timestamp_ns"])
        stamps.append(stamp)
        image = cv2.imdecode(np.frombuffer(base64.b64decode(frame["jpeg_base64"], validate=True), np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape != (224, 224, 3):
            raise ValueError(f"Invalid image: {view}")
        decoded[view] = image
    if any(not isinstance(d, str) or not d.startswith("/dev/") for d in devices) or len(set(devices)) != 2:
        raise ValueError("The two camera devices must be explicit and distinct")
    if any(not -5_000_000 <= now - stamp <= 700_000_000 for stamp in stamps):
        raise ValueError("Stale or future observation timestamp")
    if max(stamps) - min(stamps) > 150_000_000:
        raise ValueError("Image/state host timestamp spread exceeds 150 ms")
    return q, decoded


def test_policy(obs):
    q, images = validate_observation(obs)
    means = {view: float(images[view].mean()) / 255 for view in VIEWS}
    target = q.copy()
    phase = obs["sequence"] * 0.15
    target[6] = 0.004 * (1 + np.sin(phase)) * (0.5 + 0.25 * sum(means.values()))
    target[7] = 0.008 * (1 + np.cos(phase))
    return {"schema": SCHEMA, "arm_side": "left", "hardware_control": False,
            "source": "single_left_test_service", "learned_policy": False,
            "request_id": obs["request_id"], "sequence": obs["sequence"],
            "joint_order": JOINTS, "semantics": "absolute_model_joint_rad",
            "observation_timestamp_ns": obs["state_timestamp_ns"], "issued_timestamp_ns": time.time_ns(),
            "sample_period_s": PERIOD, "actions": np.linspace(q, target, 6)[1:].tolist(),
            "validated_views": list(VIEWS), "image_means": means}


def bounded_targets(chunk, current, anchor, manifest):
    if (chunk.get("schema") != SCHEMA or chunk.get("arm_side") != "left" or
            chunk.get("hardware_control") is not False or chunk.get("source") != "single_left_test_service" or
            chunk.get("learned_policy") is not False or chunk.get("joint_order") != JOINTS or
            chunk.get("semantics") != "absolute_model_joint_rad" or chunk.get("sample_period_s") != PERIOD or
            type(chunk.get("sequence")) is not int):
        raise ValueError("Only single-left test actions are accepted")
    now = time.time_ns()
    if not 0 <= now - int(chunk["observation_timestamp_ns"]) <= 1_200_000_000 or not -5_000_000 <= now - int(chunk["issued_timestamp_ns"]) <= 1_200_000_000:
        raise ValueError("Expired or future action response")
    raw = np.asarray(chunk["actions"], dtype=float)
    if raw.shape != (5, 8) or not np.isfinite(raw).all():
        raise ValueError("Expected five finite actions of eight LEFT joint targets")
    current, anchor = vector(current), vector(anchor)
    lower = np.maximum([manifest["joints"][j]["lower"] for j in JOINTS], anchor - np.deg2rad(2))
    upper = np.minimum([manifest["joints"][j]["upper"] for j in JOINTS], anchor + np.deg2rad(2))
    max_step = min(np.deg2rad(2) * PERIOD / 1.5, np.deg2rad(8) * PERIOD ** 2 / 6)
    rows, last = [], current.copy()
    for row in raw:
        last = last + np.clip(np.clip(row, lower, upper) - last, -max_step, max_step)
        rows.append(last.copy())
    result = np.asarray(rows)
    return result, int(np.count_nonzero(abs(result - raw) > 1e-10))
