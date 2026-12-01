"""Offline left OpenArm encoder/reference conversion for the deployed LIBERO π0.5 policy."""
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


MODEL_URDF = Path("pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/geometry/geometry.urdf")
POLICY_PERIOD_NS = 50_000_000  # One row of the deployed 20 Hz, ten-row action buffer.
BOTTLE_SURFACE_HEIGHT_M = .165
DELTA_SCALE = np.array([.05, .05, .05, .5, .5, .5])
JAW_LABELS = {"close": 1., "open": -1., "hold": 0.}


def _vector(value, size):
    v = np.asarray(value, dtype=np.float64)
    if v.shape != (size,) or not np.isfinite(v).all():
        raise ValueError(f"Expected {size} finite values")
    return v


def gripper_label(next_jaw_target, *, previous_jaw_target=None, jaw_intent=None):
    """Use the asserted teacher intent or the change in successive smoothed J8 targets.

    A held close command stays +1 even if the arm is already gripping. A flat
    target without an explicit intent denotes maintaining the selected opening (0).
    Smaller left J8 angles close. Contact/tracking error never supplies a label.
    """
    if jaw_intent is not None:
        if jaw_intent not in JAW_LABELS:
            raise ValueError("Expected jaw_intent 'close', 'open' or 'hold'")
        return JAW_LABELS[jaw_intent]
    if previous_jaw_target is None or not np.isfinite([previous_jaw_target, next_jaw_target]).all():
        raise ValueError("A previous smoothed J8 target or explicit jaw intent is required")
    return float(np.sign(previous_jaw_target - next_jaw_target))


class Pi05Kinematics:
    def __init__(self, model, calibration, decode_target, *, surface_height_m, joint_offsets=None):
        self.model = model
        self.calibration = calibration
        self._decode_target = decode_target
        self.surface_height_m = float(surface_height_m)
        if not np.isfinite(self.surface_height_m):
            raise ValueError("Policy surface height must be finite")
        self.joint_offsets = _vector(np.zeros(8) if joint_offsets is None else joint_offsets, 8).copy()

    @classmethod
    def from_runtime(cls, runtime_root, *, geometry=None, surface_height_m=BOTTLE_SURFACE_HEIGHT_M,
                     joint_offsets=None):
        """Load the existing geometry, observation encoder, jaw calibration and OSC decoder.

        runtime_root contains pi_left_adapter_20261019 and pi_left_libero_contract_20261020,
        including the registered JSON and its referenced full-stroke profile.
        geometry is the compiled left-only URDF used by the deployed policy.
        joint_offsets are those of the Dora recording (encoder_raw = stored_qpos + offsets).
        """
        root = Path(runtime_root).resolve()
        adapter_dir = root / "pi_left_adapter_20261019"
        calibration_dir = root / "pi_left_libero_contract_20261020"
        urdf = Path(geometry) if geometry is not None else root / MODEL_URDF
        geometry_xml = urdf.read_text(encoding="utf-8")
        original_search_path = sys.path.copy()
        try:
            sys.path[:0] = [str(calibration_dir), str(adapter_dir)]
            import adapter
            import registered_calibration
            if (Path(adapter.__file__).resolve().parent != adapter_dir or
                    Path(registered_calibration.__file__).resolve().parent != calibration_dir):
                raise ValueError("The loaded policy geometry/calibration is from a different runtime")
            model = adapter.LeftArmModel(geometry_xml)
            calibration = registered_calibration.RegisteredCalibration()
        finally:
            sys.path[:] = original_search_path
        return cls(model, calibration, adapter.libero_delta_target, surface_height_m=surface_height_m,
                   joint_offsets=joint_offsets)

    def raw_motor(self, recorded_qpos):
        q = _vector(recorded_qpos, 8)
        raw = q + self.joint_offsets
        # A Parquet float32 may round an exact physical stroke endpoint outward.
        # Recover only the endpoint's exact stored representation.
        for endpoint in (self.calibration.mapping.closed, self.calibration.mapping.open):
            if q[7] == float(np.float32(endpoint - self.joint_offsets[7])):
                raw[7] = endpoint
        return raw

    def state(self, observed_qpos):
        """Production XYZ, downward-LIBERO axis-angle and two measured-stroke finger proxies."""
        state, _ = self.calibration.state(self.model, self.raw_motor(observed_qpos))
        state = _vector(state, 8).copy()
        state[2] -= self.surface_height_m
        return state.astype(np.float32)

    def pose(self, recorded_qpos):
        """Policy-world EEF in the same translated task frame as state()."""
        q = self.raw_motor(recorded_qpos)
        base_tcp = self.model.fk(self.calibration.arm_q(q))
        target = self.calibration.policy_from_base @ base_tcp @ self.calibration.tcp_to_eef
        target[2, 3] -= self.surface_height_m
        return target

    def action(self, observed_qpos, next_reference_qpos, *, previous_jaw_target=None, jaw_intent=None):
        """Normalized target from measured pose at t to smoothed physical reference at t+50 ms."""
        reference = _vector(next_reference_qpos, 8)
        current, target = self.pose(observed_qpos), self.pose(reference)
        delta_translation = target[:3, 3] - current[:3, 3]
        delta_rotation = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()
        normalized = np.r_[delta_translation, delta_rotation] / DELTA_SCALE
        if np.any(np.abs(normalized) > 1. + 1e-12):
            raise ValueError("Teacher pose increment exceeds the deployed LIBERO action range")
        jaw = gripper_label(reference[7], previous_jaw_target=previous_jaw_target, jaw_intent=jaw_intent)
        return np.r_[np.clip(normalized, -1., 1.), jaw].astype(np.float32)

    def reconstruct_pose(self, observed_qpos, action):
        """Decode a label with the original policy's OSC target function, in the task frame."""
        return self._decode_target(self.pose(observed_qpos), _vector(action, 7))
