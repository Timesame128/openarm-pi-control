import time
import numpy as np
import openarm_driver

# 不让 start/stop 自动把机械臂带到预设姿态

class DirectDriver(openarm_driver.SingleArmDriver):
    def _on_start(self):
        return True

    def _on_stop(self):
        return True


config = openarm_driver.Config("openarm_pedestal")

arm = DirectDriver(
    "right_arm",
    config=config,
    can_interface="can0"
)

try:
    print("=== OpenArm J8 Gripper Test ===")

    # 使能
    arm.start()

    # 当前8个关节位置
    q0 = arm.fetch_position().copy()

    print("Current position:")
    print(q0)

    print("Current J8 =", q0[7])

    # -------------------------
    # 夹爪目标位置
    # -------------------------

    q_open = q0.copy()
    q_close = q0.copy()

    # J8
    q_open[7] = 0.30
    q_close[7] = -0.70

    # -------------------------
    # 张开
    # -------------------------

    print("\nOpening gripper...")

    arm.smooth_move(
        q_open,
        hz=50,
        duration=1.2
    )

    time.sleep(1.0)

    # -------------------------
    # 闭合
    # -------------------------

    print("Closing gripper...")

    arm.smooth_move(
        q_close,
        hz=50,
        duration=1.2
    )

    time.sleep(1.0)

    # -------------------------
    # 再张开一次
    # -------------------------

    print("Opening gripper again...")

    arm.smooth_move(
        q_open,
        hz=50,
        duration=1.2
    )

    time.sleep(1.0)

    print("Gripper test finished.")

except KeyboardInterrupt:
    print("\nCtrl+C detected.")

except Exception as e:
    print("\nERROR:")
    print(e)

finally:
    print("\nDisarming motors...")
    arm.stop()
    print("All motors DISARMED.")
