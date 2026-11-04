# OpenArm π Control

π0.5视觉策略到OpenArm真机执行的控制模块与协作源码。

## 模块

| 模块 | 当前源码（robot/pi_left_continuous_policy） |
|---|---|
| 观测与状态 | camera_source.py、observations.py |
| π推理与动作调度 | active_policy.py、async_worker.py、fresh_buffer.py |
| IK与连续轨迹 | cartesian_reference.py、p1_reference.py、scoped_references.py |
| 伺服与承载补偿 | runtime_core.py、continuous_support.py、encode_only.py |
| CAN与实时反馈 | native_can.py、feedback_receive.py、native_watchdog.py |
| 任务与运行管理 | grasp_task.py、active_runtime.py、runtime_owner.py |
| 记录与回放 | execution_journal.py、video_recording.py、render_recorded_pi_pose.py |

当前保留源码原目录和导入关系，模块划分用于分工导航。底层冻结依赖放在robot下的原相对路径，95项文件已按baseline_manifest.json逐项核对哈希。

## 当前进展

截至2026-11-03最新带电运行，定位完成，π接近运行30.896秒、132次响应、581拍动作。随后MIT反馈未收齐触发停用，八轴停用确认；夹持、抬升尚未开始。原始策略目标与IK参考均有回退，连续运行反馈与时序问题仍在处理。

本仓库初始内容来自Windows本地源码副本。2026-11-04整理时机器人SSH及AutoDL不可用，未做新的远端部署验证。IMPORT_STATUS.json记录依赖核对结果。docs/history保留历史记录，其中本机绝对链接仅用于来源追溯。

## 部署依赖

现有运行入口仍使用Ubuntu部署路径、外部机器人模型/场景资源、CAN SDK、相机依赖及独立策略客户端环境。baseline_manifest.json中的robot_root指向原部署。该源码导入保留原控制方法和参数；新机器部署需提供这些资源并核对运行配置。模型训练和GPU推理在AutoDL OpenPI项目执行；此仓库存放机器人侧控制模块。

## 协作约定

- 每项工作使用独立分支，通过PR说明行为变化和验证结果。
- Issue记录负责人、目标、当前证据与完成条件。
- 接口约定包括坐标系、单位、关节顺序、来源时间戳、有效期及停止/保持语义；修改时同步上下游。
- CAN保持唯一发送所有者。离线测试与真机运行入口分别使用。
- 日常视频覆盖latest；训练示教独立保存。权重、数据集、运行日志、录像及访问凭据不纳入源码仓库。

测试文件以test_*.py、verify_*.py组织，部分需要原部署依赖；源码语法检查已通过。真机运行沿用已有准备、授权及现场操作流程。
