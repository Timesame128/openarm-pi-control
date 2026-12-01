"""One left-arm differential IK step, seeded from measured joints in radians."""
import numpy as np


def solve_waypoint(kin, measured, waypoint, jaw_rad=None):
    solver = kin._require_ik()
    model_q = solver._config.data.qpos.copy()
    solver._joint_resolver.set_qpos(model_q, measured, "left")
    solver._config.update(q=model_q)
    kin.set_target("left", waypoint)
    if jaw_rad is not None:
        kin.set_gripper("left", jaw_rad)
    solved = kin.solve() if kin.ready() else None
    if solved is None or solved.shape != (16,) or not np.isfinite(solved).all():
        return None
    return solved[8:16]
