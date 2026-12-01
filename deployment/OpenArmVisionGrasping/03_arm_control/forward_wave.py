import time
import numpy as np
import openarm_driver

# ============================================================
# OpenArm V2.0 右臂：向前抬手 + 挥手
#
# can0:
# J1~J7 = 机械臂
# J8    = 夹爪
#
# 动作：
# 当前姿态
# ↓
# 肩 + 肘协调抬起
# ↓
# 腕部左右挥动 3 次
# ↓
# 回到抬手姿态
# ↓
# 回到原始姿态
# ↓
# DISARM
# ============================================================

# 防止官方 start()/stop() 自动跑到预设姿态
class DirectDriver(openarm_driver.SingleArmDriver):
    def _on_start(self):
        return True

    def _on_stop(self):
        return True


# -----------------------------
# 可调参数
# -----------------------------

# 肩关节向前抬
SHOULDER_DEG = 30

# 肘关节弯曲
ELBOW_DEG = 40

# 腕部稍微抬起
WRIST_PITCH_DEG = 10

# 挥手幅度
WAVE_DEG = 20

# 挥手次数
WAVE_TIMES = 3

# 抬手时间
RAISE_TIME = 2.5

# 每次挥手时间
WAVE_TIME = 0.55

# 放下时间
RETURN_TIME = 2.5


# -----------------------------
# 创建 can0 右臂
# -----------------------------

config = openarm_driver.Config("openarm_pedestal")

arm = DirectDriver(
    "right_arm",
    config=config,
    can_interface="can0"
)

try:
    print("======================================")
    print(" OpenArm Forward Wave")
    print(" right_arm / can0")
    print("======================================")

    print("\n[1] Enabling motors...")

    arm.start()

    # 获取真实当前姿态
    q0 = arm.fetch_position().copy()

    print("\nCurrent joint position:")
    print(q0)

    # ========================================================
    # 1. 构造向前抬手姿态
    # ========================================================

    q_raise = q0.copy()

    # J2：肩部抬臂
    q_raise[1] += np.deg2rad(SHOULDER_DEG)

    # J4：肘部弯曲
    q_raise[3] += np.deg2rad(ELBOW_DEG)

    # J6：调整手腕俯仰
    q_raise[5] += np.deg2rad(WRIST_PITCH_DEG)

    # J8夹爪保持不动
    q_raise[7] = q0[7]

    print("\n[2] Raising arm forward...")

    success = arm.smooth_move(
        q_raise,
        hz=50,
        duration=RAISE_TIME
    )

    if not success:
        raise RuntimeError(
            f"Raise motion rejected: {arm.safety_stop_reason}"
        )

    time.sleep(0.5)

    # ========================================================
    # 2. 构造挥手姿态
    # ========================================================

    q_wave_left = q_raise.copy()
    q_wave_right = q_raise.copy()

    # J7负责左右挥腕
    q_wave_left[6] -= np.deg2rad(WAVE_DEG)
    q_wave_right[6] += np.deg2rad(WAVE_DEG)

    print("\n[3] Waving...")

    for i in range(WAVE_TIMES):

        print(f"Wave {i + 1}/{WAVE_TIMES} -> left")

        if not arm.smooth_move(
            q_wave_left,
            hz=50,
            duration=WAVE_TIME
        ):
            raise RuntimeError(
                f"Wave rejected: {arm.safety_stop_reason}"
            )

        print(f"Wave {i + 1}/{WAVE_TIMES} -> right")

        if not arm.smooth_move(
            q_wave_right,
            hz=50,
            duration=WAVE_TIME
        ):
            raise RuntimeError(
                f"Wave rejected: {arm.safety_stop_reason}"
            )

    # ========================================================
    # 3. 回抬手中央姿态
    # ========================================================

    print("\n[4] Returning wrist to center...")

    arm.smooth_move(
        q_raise,
        hz=50,
        duration=0.8
    )

    time.sleep(0.4)

    # ========================================================
    # 4. 整条手臂放回启动前姿态
    # ========================================================

    print("\n[5] Returning arm to original pose...")

    arm.smooth_move(
        q0,
        hz=50,
        duration=RETURN_TIME
    )

    print("\nMotion completed.")

except KeyboardInterrupt:
    print("\nCtrl+C detected.")

except Exception as e:
    print("\nERROR:")
    print(e)

finally:
    print("\n[6] Disarming motors...")

    arm.stop()

    print("All motors DISARMED.")
