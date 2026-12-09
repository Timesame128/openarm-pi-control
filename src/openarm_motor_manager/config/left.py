"""Field calibration endpoints and current reference limits for the left arm."""
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).resolve().parents[3] / "teaching/configs/left-safe-native.yaml"
# From gripper_execution in the existing measured left preparation/plan.json.
CLOSED_RAW = 0.024986648355840302
OPEN_RAW = 0.7814526588845663
# 0.005 rad taper band covers 100 ms of travel, braking and one encoder count.
JAW_SPEED = 0.017
JAW_ACCEL = 0.05

# Joint order J1–J7. The feedback budget uses the measured peak lag of each
# axis, one encoder count and 100 ms plus half the 0.25 s braking ramp.
VR_SLOW_PERCENT = 10
VR_FAST_PERCENT = 100
VR_ARM_FULL_SPEED_DEG_S = (2.9, 4.0, 4.4, 1.9, 3.7, 2.7, 3.0)
VR_ARM_RAMP_S = 0.25
VR_ARM_MAX_LEAD_RAD = 0.02 - 25.0 / 65535
VR_ARM_FEEDBACK_S = 0.100
VR_ARM_BUDGET_S = VR_ARM_FEEDBACK_S + VR_ARM_RAMP_S / 2
