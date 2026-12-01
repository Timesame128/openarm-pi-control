import openarm_driver

# 覆盖默认启动/停止姿态运动：
# start() 只使能并建立驱动状态，不自动移动到预设姿态
# stop() 最终负责关闭电机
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
    print("Starting right-arm driver on can0...")
    arm.start()

    print("Reading current joint positions...")
    q = arm.fetch_position()

    print("Current joint positions (rad):")
    print(q)

finally:
    print("Stopping and disabling motors...")
    arm.stop()
    print("Done.")
