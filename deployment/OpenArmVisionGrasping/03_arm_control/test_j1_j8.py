import time
import numpy as np
import openarm_driver


# ============================================================
# OpenArm 2.0 J1-J8 Sequential Test
#
# J1     : 5°
# J2-J5  : 20°
# J6-J7  : 5°
# J8     : gripper small movement
#
# 每个关节：
# 当前姿态 -> 正方向运动 -> 回原位 -> 测下一个关节
# ============================================================


# 防止 start()/stop() 自动移动到官方预设姿态
class DirectDriver(openarm_driver.SingleArmDriver):
    def _on_start(self):
        return True

    def _on_stop(self):
        return True


# ------------------------------------------------------------
# OpenArm 配置
# ------------------------------------------------------------

config = openarm_driver.Config("openarm_pedestal")

arm = DirectDriver(
    "right_arm",
    config=config,
    can_interface="can0"
)


# ------------------------------------------------------------
# J1-J7 测试幅度
# 单位：度
# ------------------------------------------------------------

JOINT_STEPS_DEG = [
    5,     # J1
    20,    # J2
    20,    # J3
    20,    # J4
    20,    # J5
    5,     # J6
    5,     # J7
]


# ------------------------------------------------------------
# J8 夹爪参数
# ------------------------------------------------------------

GRIPPER_STEP = 0.10

GRIPPER_MIN = -0.70
GRIPPER_MAX = 0.30


# ------------------------------------------------------------
# 运动参数
# ------------------------------------------------------------

MOVE_TIME = 1.0
PAUSE_TIME = 0.5


try:
    print("======================================")
    print(" OpenArm J1-J8 Sequential Test")
    print(" right_arm / can0")
    print("======================================")

    print("\n[1] Enabling motors...")

    arm.start()

    # --------------------------------------------------------
    # 获取程序启动前的真实姿态
    # --------------------------------------------------------

    q0 = arm.fetch_position().copy()

    print("\nInitial joint positions:")
    print(q0)

    print("\nJ1-J7 test amplitudes:")
    print(JOINT_STEPS_DEG)

    # ========================================================
    # J1 ~ J7
    # ========================================================

    for i in range(7):

        joint_name = f"J{i + 1}"

        step_deg = JOINT_STEPS_DEG[i]
        step_rad = np.deg2rad(step_deg)

        print("\n======================================")
        print(f" Testing {joint_name}")
        print(f" Amplitude: +{step_deg} deg")
        print("======================================")

        # 从初始姿态复制
        q_test = q0.copy()

        # 只修改当前关节
        q_test[i] += step_rad

        # ----------------------------------------------------
        # 正方向运动
        # ----------------------------------------------------

        print(f"{joint_name}: moving +{step_deg} deg")

        success = arm.smooth_move(
            q_test,
            hz=50,
            duration=MOVE_TIME
        )

        if not success:
            raise RuntimeError(
                f"{joint_name} motion rejected: "
                f"{arm.safety_stop_reason}"
            )

        time.sleep(PAUSE_TIME)

        # ----------------------------------------------------
        # 回到原位置
        # ----------------------------------------------------

        print(f"{joint_name}: returning to original position")

        success = arm.smooth_move(
            q0,
            hz=50,
            duration=MOVE_TIME
        )

        if not success:
            raise RuntimeError(
                f"{joint_name} return rejected: "
                f"{arm.safety_stop_reason}"
            )

        time.sleep(PAUSE_TIME)


    # ========================================================
    # J8：夹爪
    # ========================================================

    print("\n======================================")
    print(" Testing J8 Gripper")
    print("======================================")

    print("Original J8 position:")
    print(q0[7])

    q_gripper = q0.copy()

    # 在当前位置基础上小幅张开
    q_gripper[7] = min(
        GRIPPER_MAX,
        q0[7] + GRIPPER_STEP
    )

    print("J8 target position:")
    print(q_gripper[7])

    # --------------------------------------------------------
    # J8运动
    # --------------------------------------------------------

    print("J8: moving gripper")

    success = arm.smooth_move(
        q_gripper,
        hz=50,
        duration=MOVE_TIME
    )

    if not success:
        raise RuntimeError(
            f"J8 motion rejected: "
            f"{arm.safety_stop_reason}"
        )

    time.sleep(PAUSE_TIME)

    # --------------------------------------------------------
    # J8回原位置
    # --------------------------------------------------------

    print("J8: returning to original position")

    success = arm.smooth_move(
        q0,
        hz=50,
        duration=MOVE_TIME
    )

    if not success:
        raise RuntimeError(
            f"J8 return rejected: "
            f"{arm.safety_stop_reason}"
        )

    time.sleep(PAUSE_TIME)


    print("\n======================================")
    print(" J1-J8 test completed successfully.")
    print("======================================")


except KeyboardInterrupt:

    print("\nCtrl+C detected.")


except Exception as e:

    print("\nERROR:")
    print(e)


finally:

    print("\nDisarming all motors...")

    arm.stop()

    print("All motors DISARMED.")
