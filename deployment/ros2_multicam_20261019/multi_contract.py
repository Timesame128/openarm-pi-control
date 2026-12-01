"""Require both named RGB views while preserving the existing mock action schema."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros2_flow_20261019"))
from flow_contract import test_policy, validate_observation

VIEWS = ("main", "left_wrist")
IMAGE_FIELDS = ("image_timestamp_ns", "image_encoding", "image_jpeg_base64")


def validate_dual(obs):
    images = obs.get("images")
    if obs.get("view_order") != list(VIEWS) or not isinstance(images, dict) or set(images) != set(VIEWS):
        raise ValueError("Both named views main and left_wrist are required")
    devices = [images[view].get("device") for view in VIEWS]
    if any(not isinstance(d, str) or not d.startswith("/dev/") for d in devices) or len(set(devices)) != 2:
        raise ValueError("Camera device identities must be explicit and distinct")
    if any(obs.get(field) != images["main"].get(field) for field in IMAGE_FIELDS):
        raise ValueError("Primary image alias must refer to the main camera")
    decoded = {}
    for view in VIEWS:
        image = images[view]
        if image.get("camera_source") != "real" or image.get("view") != view:
            raise ValueError("Incorrect camera source or semantic view label")
        _, decoded[view] = validate_observation({**obs, **{k: image[k] for k in IMAGE_FIELDS}})
    difference = abs(images["main"]["image_timestamp_ns"] - images["left_wrist"]["image_timestamp_ns"])
    if difference > 150_000_000:
        raise ValueError("Camera host timestamps differ by more than 150 ms")
    return decoded


def dual_test_policy(obs):
    decoded = validate_dual(obs)
    result = test_policy(obs)
    means = {view: float(image.mean()) / 255.0 for view, image in decoded.items()}
    phase = obs["sequence"] * 0.15
    target = np.asarray(result["actions"][-1], dtype=float)
    # The test response depends on both image streams; no learned model is loaded.
    target[14] = 0.004 * (1 + np.cos(phase)) * (0.5 + 0.5 * means["left_wrist"])
    result["actions"] = np.linspace(obs["state"], target, 6)[1:].tolist()
    result.update(validated_views=list(VIEWS), image_means=means)
    return result
