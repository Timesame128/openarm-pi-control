"""Initialize left-arm VR kinematics at the captured handover posture."""
import numpy as np
from dora_openarm_kinematics.ik import (
    Kinematics, ik_params_from_args,
    register_common_args, register_ik_args, setup_from_args,
)
from teleop_limits import session_limits


def session_kinematics(args, captured, limits):
    setup = setup_from_args(args)
    # The solver takes its redundant-posture reference at construction.
    setup.joint_resolver.set_qpos(setup.data.qpos, captured, "left")
    arm_indices = setup.joint_resolver.arm_qpos_indices("left")
    bounds = session_limits(limits, captured, margin_deg=.5)
    for axis, index in enumerate(arm_indices):
        joint, = np.flatnonzero(setup.model.jnt_qposadr == index)
        lower, upper = setup.model.jnt_range[joint]
        setup.model.jnt_range[joint] = max(lower, bounds[axis, 0]), min(upper, bounds[axis, 1])
    return Kinematics(setup, ik_params_from_args(args))
