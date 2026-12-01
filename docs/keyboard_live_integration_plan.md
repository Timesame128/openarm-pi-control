# 实时键盘接入现有左臂控制链方案

日期：2026-11-11。状态：源码检查后的实施方案，尚未实现真实键盘控制。

## 当前边界

- 目标是固定台面的键盘抓放，不使用主臂、手柄或 AutoDL 推理；尽量复用已提取的 Dora 纯代码。
- 当前 KeyboardTeacher / Dora 回放是离线链路；实时键盘诊断仅用于停用态，不提供运动授权。
- 本次停用态反馈及传感采集仍为 generation=0、状态码全 0，未执行 MIT 使能或停用。新包尚未部署到 Ubuntu，现场仍是旧 `pi_left_continuous_policy` 部署。
- 本方案只检查源码，没有运行硬件、部署或执行测试。后续准备必须使用新鲜实测姿态，不能沿用旧 home 或旧准备文件。

## 最小接线

保留唯一 `RuntimeOwner`、`ScopedNativeProvider`、`RuntimeActuationCore`、现有 CAN 驱动、约束及故障处理。新增输入源，不新增硬件所有者。

1. 在 `runtime/active_runtime.py` 的准备内容中固定 `policy` 或 `keyboard` 来源；运行时不能临时换源。
2. 新增轻量键盘管线，向 runner 提供 `prepare(refresh_owner)`、`start()`、`fault()`、`suspend()`、`close()` 和 `row_source(now, state)`。
3. 通过 `ScopedNativeProvider(..., event_factory=keyboard_pipeline.row_source)` 接入。`RuntimeOwner.step()` 保持原路径，同一 owner 不替换 provider。
4. 复用 `OwnerCameraSource` 和 owner 的 `FeedbackMailbox`。传感线程只读已发布反馈，不另开 CAN reader。
5. 旧 `ActivePolicyPipeline` 分支保持原行为。它的 `prepare()` 会启动模型 worker，拍摄又由模型请求驱动，不能只替换 `row_source` 就声称取消 AutoDL。

相关源码：`runtime/active_runtime.py`、`runtime/runtime_owner.py`、`motion/scoped_references.py`、`policy/active_policy.py`、`sensing/camera_source.py`。

## 输入与时序契约

- 复用 `compat/dora_collection.py` 的 `CARTESIAN_KEY_MAP`、`sensing/dora_collection.py` 的 `dora_keyboard_profile()` 及 `sensing/keyboard_input.py` 的 `KeyIntentState`。
- Dora 布局对应 X/Y/Z、Yaw 和夹爪意图。现有映射是按住期间的目标偏移，不是每次按键固定走一步，也不是直接速度或第八关节命令。现场幅度、deadman 和超时必须明确提供。
- 停用准备时打开输入与相机并创建停放线程；READY 后绑定真实 session/正 generation，清空旧输入，才开放控制。不能把 generation=0 资料提升为活动来源。
- 内部兼容事件仍使用 `action_shadow` / `hold`，包含实际 `tick_ns`、session、generation、sequence、row、原 observation 时间、received 时间、七维 `original_action` 和 `native_action_scale=1.0`。`hardware_control`、`execution_eligible` 必须仍为 false，授权由 owner 管理。
- 外部记录明确标记 keyboard、profile hash、输入来源 epoch、command ID 和 observation identity，不伪装成模型输出。来源 epoch 的检查属于待实现项，不能假定现有 provider 已检查。
- 按键采样与相机发布分开。控制线程不读写文件、不等待图像或网络；重复使用尚新鲜的 observation 时保留原时间和 identity，另记控制采样身份及单调 row。
- 不直接在每轮控制调用 `KeyboardTeacher.sample()`：它要求每次新 observation，并读取文件校验 hash。实时适配器还须维护 `KeyIntentState.last_sample`，`intent()` 本身不会更新它。
- 保留现有控制周期 50–100 ms、实际调度约 50.5 ms、反馈 100 ms、传感快照 150 ms、来源 900 ms 及整段 100 ms 前向覆盖检查，不改时间戳补齐迟到帧。键盘超时是另外的明确配置。
- 若输入来自 Windows，received 时间在机器人主机实际接收时生成；还需连接 epoch、积压丢弃和重连清空。只重盖接收时间不能证明旧按键仍有效。机器人侧输入窗口可减少这一适配范围。

## 任务模式与停止风险

### 首轮使用 `hold_current` 的范围

`task_configuration.validate_task()` / `task_episode()` 中的 `hold_current` 只锁住夹爪。它不实例化 `GraspTask` / `PickBottleTask`，也不允许初始 arm waypoints，可用于先验证真实键盘手臂控制。它仍有 preload、enable 和承载 ramp，不能称为完全无动作。

必须使用 task scope，不能退回无 task_configuration 的 commissioning 分支。保持当前机器人工作范围及原控制参数，不恢复旧微动限制。

现有唯一 `finish_behavior` 是 `return_to_start`。输入故障或运行到期会主动返回本次准备起点，不是停在松键位置。

### 必须显式处理的三处接口

1. **松键、回程、停用不同。** `hold` 由原参考生成器有界制动；`request_return()` 主动回起点；普通 `request_stop()` 最终 disable。不要把 deadman 释放、失焦或输入超时直接映射为异常/撤扭矩。停止请求应在 runner 调用 `owner.step()` 前接入，避免在 event_factory 内才发现 stop 而越过本轮开头的检查。
2. **普通 hold 不停止既有夹爪端点事务。** `PersistentGripper._admit()` 收到 hold 直接返回。后续开放夹爪时必须通过现有 owner 的局部停持/恢复或接触监督处理；不能照搬离线预览的全零转 hold 并宣称夹爪已停止。
3. **键盘 hold 需要承载语义接线。** `RuntimeActuationCore.encode()` 的 `local_hold_context` 只识别部分现有原因。需加入明确键盘原因并保持原承载前提，不冒充预测缺行或抓取状态。

几何故障继续走原 `GEOMETRY_BRAKING/GEOMETRY_HOLD`，停止输入且不自动恢复。普通 stop 不释放该保持；释放仍需 `release_geometry_hold(session, externally_supported=True)`。通信、执行及其他故障保持现有处理。

## 准备、授权与证据

- `prepare_active_runtime()` / `load_preparation()` 继续绑定 query-only 起点、task、scope、plan、scene、源码及外部依赖 hash。
- 准备时加入键盘来源和操作 profile；运行 session 在 owner 创建后绑定。新增适配器及实际使用的键盘/Dora 依赖加入 `PROGRAM_FILES` 或等效明确源码绑定，当前列表尚未覆盖这些模块。
- 源码或 profile 变化后重新准备。真实运行仍由 `NativePermit` 和 scope 校验 preparation/plan/scene/runtime_scope 及授权期限，不复用旧授权覆盖新来源。
- 记录输入、参考提案、真实 dispatch 与结果之间的关联，不能把 teacher 值当成已执行动作。
- runner 当前成功判据依赖模型 responses/accepted/rows。键盘分支须建立独立输入及执行统计，不伪造模型计数；任务完成仍需实际执行和结束证据。

## 分阶段实施与验证

1. **停用态诊断。** 验证按键、释放、失焦、heartbeat、stop、真实时间和 generation=0，继续保持无控制权限。
2. **Fake owner 集成。** 实现无模型键盘管线、事件适配、来源固定及原 owner/provider 路径；模拟异步图像与输入。
3. **接线补齐。** 完成键盘 hold、停止优先级、准备/hash、日志与独立统计，之后才允许准备真实运行。
4. **真实手臂验证。** 新鲜姿态、新准备及对应授权；先用 hold_current，无 waypoint 或自动 grasp。既有现场支持、清场、急停确认在条件未变时沿用。
5. **手动抓放。** 单独接入人工触发的接触、持物和释放阶段，复用已有执行组件。`empty_endpoints` 不允许物体接触；`PickBottleTask` 含自动预张爪、工作位、lift/setdown，不能直接当纯手动模式。第一轮手臂接入不代表抓放已完成。

验收至少覆盖：

- 原 policy 分支默认行为及输入序列不变；键盘分支不启动模型 worker，唯一 owner/lease/driver 不变。
- generation=0、旧 session、错 generation、旧来源 epoch、重复及回溯事件拒绝；准备和授权篡改拒绝。
- 较慢图像与较快控制并行时不阻塞、不补帧、不改源时间；原反馈、控制、前向覆盖检查不变。
- 松键、失焦、超时及断连清空 held 状态；恢复需要新 deadman，不播放积压输入；stop 与运动同轮到达时优先。
- 夹爪端点运动遇松键/hold 的专项验证；几何保持及外部支持释放不变；原 q/v 连续性、回程起点和故障处理不变。
- 执行现有 `python -m unittest discover -s tests -p 'test_*.py'`。原 Ubuntu 环境另跑 scoped runtime、native CAN、gripper、grasp、feedback、video 集成套件；Windows 单元结果不能替代这些验证。

## 真机启用前仍需明确

- 首个操作 profile 的偏移幅度、deadman 键、输入超时；不使用测试夹具数值作现场默认。
- 键盘窗口位置；若远端输入，采用何种传输及断连策略。
- 是否接受当前到期/输入故障返回本次起点。若要求留在当前位置，应另行定义结束语义，不能暗改。
- 手动抓放使用的对象及已适配接触/持物监督流程。

以上均为待实施和待验证内容。本文不授予硬件执行权限，也不表示新包已经部署。
