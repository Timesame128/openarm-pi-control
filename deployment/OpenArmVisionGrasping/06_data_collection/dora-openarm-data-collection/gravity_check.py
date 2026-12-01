import math
import numpy as np
import mujoco


MODEL_PATH = "lib/openarm_mujoco/v2/openarm_bimanual.xml"

# ============================================================
# Real robot steady-state pose measured in the previous HOLD test
# J1 ... J7, degrees
# ============================================================

REAL_Q_DEG = np.array(
    [
        -2.07,    # J1
        -0.21,    # J2
        -0.05,    # J3
        100.51,   # J4
        -0.49,    # J5
        2.26,     # J6
        -0.34,    # J7
    ],
    dtype=np.float64,
)

# Real qtorque measured during HOLD
REAL_QTORQUE = np.array(
    [
        3.705,    # J1
        -0.066,   # J2
        -0.048,   # J3
        5.586,    # J4
        0.017,    # J5
        -0.520,   # J6
        0.012,    # J7
    ],
    dtype=np.float64,
)

# The real gripper was around -23 deg.
# MuJoCo right finger joints both have range [-0.7854, 0].
GRIPPER_DEG = -22.98


def main():
    model = mujoco.MjModel.from_xml_path(
        MODEL_PATH
    )
    data = mujoco.MjData(model)

    # --------------------------------------------------------
    # Start from zero state
    # --------------------------------------------------------

    data.qpos[:] = 0.0
    data.qvel[:] = 0.0

    real_q_rad = np.deg2rad(
        REAL_Q_DEG
    )

    # --------------------------------------------------------
    # Right-arm J1 ... J7
    #
    # From model inspection:
    # qpos/dof addresses = 9 ... 15
    # --------------------------------------------------------

    for i in range(7):
        data.qpos[9 + i] = (
            real_q_rad[i]
        )

    # --------------------------------------------------------
    # Right gripper
    #
    # One real gripper position is mapped approximately
    # to the two MuJoCo finger coordinates for this check.
    # --------------------------------------------------------

    gripper_rad = math.radians(
        GRIPPER_DEG
    )

    data.qpos[16] = gripper_rad
    data.qpos[17] = gripper_rad

    # Zero velocity means qfrc_bias is dominated by gravity.
    data.qvel[:] = 0.0

    # Update MuJoCo kinematics and dynamics.
    mujoco.mj_forward(
        model,
        data,
    )

    # Right-arm bias forces, J1 ... J7
    model_bias = np.array(
        data.qfrc_bias[9:16],
        dtype=np.float64,
    )

    print()
    print(
        "=============================================="
    )
    print(
        " OpenArm v2.0 offline gravity comparison"
    )
    print(
        "=============================================="
    )

    print()
    print(
        "Model:",
        MODEL_PATH,
    )

    print()
    print(
        "Real pose [deg]:"
    )

    for i in range(7):
        print(
            f"J{i + 1}: "
            f"{REAL_Q_DEG[i]:+8.3f}"
        )

    print()
    print(
        "--------------------------------------------------------------"
    )

    print(
        "Joint | model qfrc_bias | real qtorque | difference"
    )

    print(
        "--------------------------------------------------------------"
    )

    for i in range(7):

        difference = (
            model_bias[i]
            - REAL_QTORQUE[i]
        )

        print(
            f"J{i + 1:1d}    | "
            f"{model_bias[i]:+12.4f} | "
            f"{REAL_QTORQUE[i]:+11.4f} | "
            f"{difference:+10.4f}"
        )

    print(
        "--------------------------------------------------------------"
    )

    print()

    print(
        "Model gravity/bias vector:"
    )

    print(
        np.array2string(
            model_bias,
            precision=4,
            suppress_small=True,
        )
    )

    print()

    print(
        "Real qtorque vector:"
    )

    print(
        np.array2string(
            REAL_QTORQUE,
            precision=4,
            suppress_small=True,
        )
    )

    print()

    print(
        "Absolute values:"
    )

    for i in range(7):
        print(
            f"J{i + 1}: "
            f"|model|={abs(model_bias[i]):.4f}, "
            f"|real|={abs(REAL_QTORQUE[i]):.4f}"
        )

    print()

    print(
        "IMPORTANT:"
    )

    print(
        "This program is OFFLINE only."
    )

    print(
        "It sends no command to the real robot."
    )

    print()


if __name__ == "__main__":
    main()
