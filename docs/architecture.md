# 左臂控制链与目录

现场策略入口是 `tools/field-policy.sh`。它使用 `runtime/site/` 中的 Python 加载 `openarm_control/`，将现场数据目录作为工作目录。PICO VR 示教和训练数据导出由 `teaching/` 提供。[策略启动脚本](../tools/field-policy.sh) · [示教工作区](../teaching/README.md)

## 一拍策略动作如何闭环

| 顺序 | 模块与入口 | 输入与输出 |
| --- | --- | --- |
| 1 | `sensing` 的 `OwnerCameraSource`、`publish_snapshot` | 主相机和腕相机 RGB、同一所有者的八轴实测状态，组成带原始时间戳的观测。 |
| 2 | `policy` 的 `ActivePolicyPipeline`、`FreshRollingShadow` | 观测和任务提示送入策略，返回 10 × 7 的动作块。每行动作保留批次、行号及观测时间。 |
| 3 | `motion` 的 `ContinuousReference` | 结合目标动作、实测状态、坐标变换、IK 和约束，算出关节位置、速度及 100 ms 前向参考。 |
| 4 | `servo` 的 `RuntimeActuationCore` | 结合参考、反馈和承载模型，检查输出预算并编码 MIT 包。 |
| 5 | `hardware` 的 `NativeLeftDevice` | 唯一 CAN 所有者发包，接收八轴位置、速度、力矩、状态码和逐轴时间戳。新反馈进入下一拍。 |

`runtime` 中的 `RuntimeOwner` 管理会话、准备和授权，`PickBottleTask` 管理接近、夹持、抬升等任务阶段。`runtime/bundle.py` 负责装配，`simulation/` 提供假设备和离线装配。`recording/` 保存事件、录像及参考回放。[控制包](../openarm_control/) · [任务装配](../openarm_control/runtime/bundle.py)

策略来源有效期为 900 ms，本地反馈和控制周期使用 100 ms 检查。观测保留模型状态和原始电机角度，执行器保留原坐标与工具变换。示教和策略共用 `runtime/state/can1-control.lock`。[策略时限](../openarm_control/policy/limits.py) · [硬件与标定](../hardware/硬件说明.md)

## 配置、结果与证据

- `config/` 存放任务、标定、模型和基线定义；`vendor/frozen_robot/` 保留按哈希核对的底层文件。安装后的基线清单位于 `runtime/pi-control/baseline_manifest.json`。[配置目录](../config/) · [现场运行环境](../runtime/运行说明.md)
- Ubuntu 示教原始数据写在现场工程的 `数据与回放/原始数据集/`。策略录像覆盖 `数据与回放/videos/latest/`，需要保留某一轮时使用 `save-videos`。[采集、归档与导出](data_collection.md)
- 历轮实机结果与软件验证按试验分别记录。[抓取和键盘试验记录](status.md)
