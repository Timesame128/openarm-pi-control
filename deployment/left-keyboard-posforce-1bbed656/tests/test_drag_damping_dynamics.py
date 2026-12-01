"""Frozen-pose dynamics regression for the observed sampled-damping failure.

This exercises the bundled MuJoCo inertia and actual generated MIT fields.
It checks this control mechanism, not hardware stability or CAN reliability.
"""
from pathlib import Path

import numpy as np
import pytest
import yaml

from test_drag_teaching import drag_owner


def test_wrist_perturbation_with_sampled_host_damping_and_motor_side_pd():
    mujoco = pytest.importorskip("mujoco")
    from scipy.linalg import expm
    import openarm_can as sdk

    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root/"configs/left-safe-native.yaml").read_text())
    kp = np.asarray(config["control_gains"]["kps"][:7])
    kd = np.asarray(config["control_gains"]["kds"][:7])
    caps = np.asarray(config["keyboard_support_plan"]["torque_limits"][:7])
    model = mujoco.MjModel.from_xml_path(str(root/"lib/openarm_mujoco/v2/openarm_bimanual.xml"))
    data = mujoco.MjData(model)
    # The second trial's recorded starting pose. No dataset file is required.
    pose = np.deg2rad([-1.10, .64, -5.26, 5.69, 79.48, -6.92, .62])
    indices = []
    for i in range(7):
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"openarm_left_joint{i+1}")
        data.qpos[model.jnt_qposadr[joint]] = pose[i]
        indices.append(model.jnt_dofadr[joint])
    mujoco.mj_forward(model, data)
    mass = np.empty((model.nv, model.nv))
    if hasattr(data, "qM"):
        mujoco.mj_fullM(model, mass, data.qM)
    else:
        mujoco.mj_fullM(model, data, mass)
    mass = mass[np.ix_(indices, indices)]
    damping = np.diag(model.dof_damping[indices])
    zero, identity = np.zeros((7, 7)), np.eye(7)
    force = np.vstack((zero, np.linalg.inv(mass)))
    free = np.block([[zero, identity], [zero, -np.linalg.solve(mass, damping)]])
    augmented = np.block([[free, force], [np.zeros((7, 21))]])
    held = expm(augmented*.02)
    ad, bd = held[:14, :14], held[:14, 14:]
    initial = np.zeros(14)
    initial[-1] = .1  # Small external J7 velocity perturbation, rad/s.
    initial_energy = .5*initial[7:]@mass@initial[7:]

    # Previously, the host held a delayed -Kd*v request for a whole 20 ms.
    old, previous = initial.copy(), initial.copy()
    old_energy = []
    for _ in range(150):
        effort = np.clip(-kd*previous[7:], -caps, caps)
        previous, old = old.copy(), ad@old+bd@effort
        old_energy.append(.5*old[7:]@mass@old[7:])
    assert max(old_energy) > 2*initial_energy

    with drag_owner() as owner:
        arm = owner.arm
        arm.start(); arm.tick(); arm.tick()
        arm.kps[:7], arm.kds[:7] = kp, kd
        for p, d in [(np.zeros(7), np.zeros(7)), (kp, kd)]:
            # With ideal gravity cancelled, leave the actual wire quantization
            # residual. PD is represented in the continuous motor-side plant.
            arm._send_reference(arm.latest_state["qpos"], p, d, np.zeros(7))
            params = owner.can.arm.sends[-1]
            p_wire, d_wire, torque = [], [], []
            for motor, param in zip(arm.openarm.get_arm().get_motors(), params):
                packet = sdk.CanPacketEncoder.create_mit_control_command(motor, param)
                b = bytes(packet.data)
                p_wire.append((((b[3]&15)<<8)|b[4])*500/4095)
                d_wire.append(((b[5]<<4)|(b[6]>>4))*5/4095)
                maximum = float(sdk.Motor.get_limit_param(motor.get_motor_type()).tMax)
                torque.append((((b[6]&15)<<8)|b[7])*2*maximum/4095-maximum)
            spring = np.diag(p_wire)
            local = np.block([[zero, identity], [-np.linalg.solve(mass, spring),
                -np.linalg.solve(mass, damping+np.diag(d_wire))]])
            step = expm(np.block([[local, force], [np.zeros((7, 21))]])*.02)
            state, energy = initial.copy(), []
            for _ in range(150):
                state = step[:14, :14]@state+step[:14, 14:]@torque
                energy.append(.5*state[7:]@mass@state[7:]+.5*state[:7]@spring@state[:7])
            assert max(energy) <= initial_energy*1.01
            assert energy[-1] < initial_energy*.2
