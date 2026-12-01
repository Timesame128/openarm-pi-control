import time
import numpy as np
import openarm_driver

# 禁止 start() / stop() 自动运动到 OpenArm 预设姿态

# start() 只负责使能电机

# stop() 只负责 DISARM

class DirectDriver(openarm_driver.SingleArmDriver):
    def _on_start(self):
        return True

    def _on_stop(self):
        return True


# 使用 OpenArm 2.0 pedestal 配置

config = openarm_driver.Config("openarm_pedestal")

# 只控制右臂，并明确指定 can0

arm = DirectDriver(
    "right_arm",
    config=config,
    can_interface="can0"
)

try:
    print("Enabling right arm on can0...")

    # 使能右臂
    arm.start()

    # 读取机械臂当前真实位置
    q0 = arm.fetch_position().copy()

    print("Current joint positions:")
    print(q0)

    # =========================
    # 挥手幅度
    # =========================

    angle = np.deg2rad(15)   # 15°

    # 向一个方向
    q_left = q0.copy()
    q_left[6] -= angle       # J7

    # 向另一个方向
    q_right = q0.copy()
    q_right[6] += angle      # J7

    print("Wave 1: left")
    arm.smooth_move(
        q_left,
        hz=50,
        duration=1.0
    )

    time.sleep(0.2)

    print("Wave 1: right")
    arm.smooth_move(
        q_right,
        hz=50,
        duration=1.0
    )

    time.sleep(0.2)

    print("Wave 2: left")
    arm.smooth_move(
        q_left,
        hz=50,
        duration=1.0
    )

    time.sleep(0.2)

    print("Wave 2: right")
    arm.smooth_move(
        q_right,
        hz=50,
        duration=1.0
    )

    time.sleep(0.2)

    # 回到运行程序之前的位置
    print("Returning to original position...")
    arm.smooth_move(
        q0,
        hz=50,
        duration=1.0
    )

    print("Wave finished.")

finally:
    print("Disarming motors...")

    # 无论正常结束还是 Ctrl+C，
    # 都会执行 DISARM
    arm.stop()

    print("All motors DISARMED.")
