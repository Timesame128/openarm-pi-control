import time
import numpy as np
import openarm_driver

# 你现在是单独的 OpenArm 2.0 右臂台架

config = openarm_driver.Config("openarm_pedestal")
arm = openarm_driver.SingleArmDriver("right_arm", config)

try:
    arm.start()

    # 读取当前姿态，不让机械臂突然回零
    q0 = np.array(arm.fetch_position(), dtype=float)

    print("Current q:", q0)
    print("Start small waving motion...")

    # 只小幅摆动第7关节
    for delta in [0.12, -0.12, 0.12, -0.12, 0.0]:
        q = q0.copy()
        q[6] = q0[6] + delta
        arm.smooth_move(q, hz=50, duration=0.7)
        time.sleep(0.15)

finally:
    # 最后安全停止
    arm.stop()
