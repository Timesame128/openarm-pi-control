"""Shared robot description for left-arm IK and gravity compensation."""
from pathlib import Path

BIMANUAL_XML = Path(__file__).resolve().parents[2] / "teaching/lib/openarm_mujoco/v2/openarm_bimanual.xml"
ARM_ORIGIN = "arm_origin"
