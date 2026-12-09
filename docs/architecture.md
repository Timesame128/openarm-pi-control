# 模块接口与分工

目前的遥操输入来自 [PICO VR 示教](../teaching/README.md)，键盘与手拖控制已停用。

| 模块 | 主要入口 | 输入 → 输出 |
|---|---|---|
| sensing | OwnerCameraSource、publish_snapshot | 双路RGB、实测状态 → 不可变观测、源时间戳 |
| policy | ActivePolicyPipeline、FreshRollingShadow | 观测和提示 → 10×7动作块、逐行动作和来源 |
| motion | ContinuousReference、CausalReferenceCandidate | 末端动作、实测状态 → 连续关节q/v及100ms多项式参考 |
| servo | RuntimeActuationCore | 参考、反馈、承载模型 → MIT编码与预算检查 |
| hardware | NativeLeftDevice | 编码包 → CAN；反馈帧 → 八轴实测状态与内核时间戳 |
| runtime | RuntimeOwner、PickBottleTask | 准备和授权 → 定位、接近、夹持、抬升及停机状态 |
| recording | BoundedRecorder、MainVideoRecorder | 原始事件和图像 → 日志、录像、参考回放 |

runtime/bundle.py从旧离线验证脚本中抽出运行所需的装配函数；运行模块不再导入测试运行器。simulation提供假设备及离线装配。

观测分别保存模型状态与原始八轴角度。π动作保留原始七维定义、序号、行号、观测和接收时间；执行层使用原坐标与工具变换。参考包含关节q/v、加速度或多项式窗口、来源及有效期。反馈包含八轴q、速度、力矩、状态码、逐轴时间戳、会话和世代。

策略有效期900ms，前向参考窗及本地反馈/控制检查沿用100ms，几何距离和输出参数沿用原实现。CAN由唯一所有者发送。接口变更连同上下游及相应测试一起提交。

配置集中在config，视频位于仓库工作目录videos/latest。每轮覆盖latest，单独副本使用save-videos保存。包内源码快照按新路径绑定；vendor保留原字节。

历史分析和旧验收工具可从首个提交恢复。当前结构调整未部署到机器人，未启动电机。
