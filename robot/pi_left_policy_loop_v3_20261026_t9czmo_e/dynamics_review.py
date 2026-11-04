"""Saved-reference inverse dynamics on CPU, never a claim of measured torque."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from load_limits import ARM_BUDGET_NM,STATIC_RESERVE_FRACTION


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path)
    p.add_argument('--plan-run',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    m=mujoco.MjModel.from_xml_path(str(a.root/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml'))
    d=mujoco.MjData(m)
    arm=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_joint{i}') for i in range(1,8)]
    fingers=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_finger_joint{i}') for i in (1,2)]
    if min(arm+fingers)<0:raise ValueError('Required peer-model joints missing')
    qa=[int(m.jnt_qposadr[i]) for i in arm+fingers];va=[int(m.jnt_dofadr[i]) for i in arm+fingers]
    peak=np.zeros(7);peak_dynamic_delta=np.zeros(7)
    with np.load(a.plan_run/'initialization_trajectory.npz',allow_pickle=False) as z:
        positions,velocities,accelerations=z['positions'],z['velocities'],z['accelerations']
    from scene import make_geometry
    g=make_geometry(a.root,a.plan_run/'geometry',a.plan_run/'assembly')
    if not np.allclose([g.calibration.arm_q(raw) for raw in positions],positions[:,:7],atol=1e-12,rtol=0):
        raise ValueError('Inverse dynamics requires the currently reviewed identity joint mapping')
    for raw,velocity,acceleration in zip(positions,velocities,accelerations):
        # The registered mapping currently has all signs +1 and zero offsets;
        # refuse a changed calibration instead of silently using raw angles.
        d.qpos[:]=0;d.qpos[qa]=np.r_[raw[:7],raw[7],raw[7]]
        d.qvel[:]=0;d.qvel[va]=np.r_[velocity[:7],velocity[7],velocity[7]]
        mujoco.mj_forward(m,d)
        dense=np.zeros((m.nv,m.nv));mujoco.mj_fullM(m,d,dense)
        qacc=np.zeros(m.nv);qacc[va]=np.r_[acceleration[:7],acceleration[7],acceleration[7]]
        torque=(dense@qacc+d.qfrc_bias-d.qfrc_passive)[va[:7]]
        peak=np.maximum(peak,np.abs(torque))
        peak_dynamic_delta=np.maximum(peak_dynamic_delta,np.abs((dense@qacc-d.qfrc_passive)[va[:7]]))
    ceiling=ARM_BUDGET_NM*(1-STATIC_RESERVE_FRACTION)
    report=dict(passed=bool(np.all(peak<=ceiling)),samples=len(positions),maximum_required_model_torque_abs_nm=peak.tolist(),
        model_acceleration_and_passive_delta_abs_nm=peak_dynamic_delta.tolist(),
        reserved_model_ceiling_nm=ceiling.tolist(),nominal_budget_nm=ARM_BUDGET_NM.tolist(),
        hardware_control=False,actions_executed=0,execution_eligible=False,physical_validation_complete=False,
        scope='sampled unconstrained rigid-model inverse dynamics; includes model inertia, Coriolis, gravity and passive force',
        physical_friction_and_model_accuracy_validated=False,continuous_torque_certified=False)
    with a.output.open('x') as f:json.dump(report,f,indent=2)
    print(json.dumps(report),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
