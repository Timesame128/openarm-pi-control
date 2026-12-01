# 键盘教师离线适配

更新：2026-11-09。

## 已打通的部分

保存的按键事件 + 已发布观测 + 同一左臂所有者的反馈快照 → 七维教师指令 → 独立episode → 现有校验与双相机回放。

模块为 `sensing/keyboard_teacher.py`。没有实时键盘监听、CAN、相机或网络操作。既有 `RuntimeOwner`、`ScopedNativeProvider`、七维动作映射、运动参数和停用/保载流程均未改动。

`KeyboardTeacher` 检查保存的 owner/interface/session/generation，要求完整八轴时间戳且每轴反馈不旧于100ms，使用已发布观测的原始身份和150ms归档窗口。这是离线记录一致性检查，不是取得真实控制权。

## 输入与动作语义

配置必须显式提供 schema、session、generation、source、clock_domain、action_space、frame、deadman_key、input_timeout_ns 和 bindings；没有现场步幅默认值。

- action_space 为 `libero_delta_7`，frame 为 `policy_world`。
- 前六维是策略世界系中EEF目标的归一化位移/旋转向量。现有纯计算映射仍为0.05m/0.5rad，不额外乘dt。
- 最后一维是夹爪意图，正闭、负开、零保持，不是第七关节，也不是电机8的直接命令。
- 每次采样根据当前按住的键生成目标偏移，不因操作系统重复keydown累加步幅。它不是速度指令，也不是每次按键就必然移动一个固定距离。
- 多键按显式向量相加，相反方向抵消；超过[-1,1]则拒绝，不静默裁剪。
- 只有保持键按住且输入新鲜才产生非零教师值。松开保持键、失焦或超时清空按键；重新按保持键不会恢复旧运动键。
- stop锁定本次适配器，不在同一实例里重新启动。
- 保持键松开或超时在预览中转为原连续参考器的hold/有界制动，不代表真机急停、安全停住或支撑已确认。

事件行格式：

```json
{"event_id":"key-1","received_ns":1800000000000000000,"clock_domain":"robot_host_unix_ns","kind":"key_down","key":"d"}
```

kind支持 key_down、key_up、heartbeat、focus_lost、stop；后三种key必须为null。时间是机器人主机接收事件时的时间，不接受把Windows客户端时间改名后直接使用。事件ID唯一，时间不倒退，已经采样之后不能插入旧事件。

采样行格式：

```text
sequence: 对应 observation_N.json 的 N
sampled_ns: 本次教师采样时刻
phase: 显式任务阶段
feedback: 已保存的唯一所有者反馈
```

feedback至少包含 owner=openarm_left_runtime、interface=can1、匹配的session/generation、timestamp_ns、八个axis_timestamp_ns和qpos_rad[8]。采样器原样保留传入的其他反馈字段，例如速度、力矩、状态码；不会伪造缺失数据。

## 离线命令

```bash
python -m openarm_control replay-keyboard --observations <已保存快照目录> --events <事件JSONL> --samples <采样JSONL> --profile <配置JSON> --output <新目录> --episode-id <ID> --task "fixed-table pick and place"
python -m openarm_control verify-episode --episode <新目录>/episode
python -m openarm_control replay-episode --episode <新目录>/episode --output <新的HTML>
```

输出目录含：

- keyboard_profile.json、keyboard_events.jsonl、owner_samples.jsonl：输入原件。
- keyboard_inputs.jsonl：每次采样的原始事件、当前按键、原因、教师指令及owner反馈。
- teacher_actions.jsonl：与已有存档器兼容的显式教师指令。
- episode/：已有NPZ+JSONL格式；其校验覆盖episode索引和NPZ，不宣称覆盖外部按键审计文件。
- keyboard_replay.json：摘要，明确 live_owner_connected=false、reference_preview_generated=false、training_ready=false。

若最后一个采样之后仍有事件，命令会拒绝，避免静默丢失停止事件。需在停止后提供一个带新观测的终止采样。已有输出目录不会覆盖。

## 与既有控制算法的连接

`preview_reference(reference, sample)` 只接受现有纯计算 `ContinuousReference`，不接受真实provider或设备。它在内部适配原数学接口的事件格式，外部结果仍明确标记 keyboard_teacher、teacher_command_id、teacher_source，不能被称为模型预测。

预览复用现有坐标映射、IK、位置/速度/加速度约束和连续制动。不会生成夹爪电机命令，不运行碰撞/动力学或SDK派发，不改变执行授权。真实控制参数未被测试夹具替换。

测试用线性运动学oracle验证数学接口连接，不是真实OpenArm动力学验证。合成事件的20Hz只是夹具时序，不是相机或现场性能。

## 尚未接通的真实边界

1. **唯一控制权**：当前RuntimeOwner使用OwnerLease且不允许运行中更换provider。键盘来源必须在停用状态的准备阶段固定，与策略来源互斥。没有直接把这个离线对象传给真实RuntimeOwner。
2. **不同节拍**：现有参考周期50ms，腕相机配置10fps。实时控制与采集需要分开调度；不能为凑控制节拍复制图像并刷新时间戳。离线采集器要求每条指令关联新的观测。
3. **现场输入配置**：实际按键布局、归一化目标幅度、保持键、输入超时和心跳方式需明确；当前只有测试夹具，不附带现场默认值。
4. **真实状态和停止**：需验证主机时钟、按键焦点/丢连接处理、夹爪映射、工作区和停止/外部支撑流程。离线hold不能代替现有真机故障处理。
5. **完整执行记录**：实时接入后应保存准入后的reference与真实owner反馈，不能把teacher值当作已经执行。
6. **准备绑定**：任何后续真实接入都要纳入源码哈希和当次准备/授权；旧准备文件不能忽略源码变化继续使用。

本轮没有部署、启用、训练或修改控制阈值。

2026-11-10进展：已加入新解压Dora源码的纯组件复用和离线command/arm_command适配，详见[源码复用说明](dora_reuse.md)。真实GUI、Dora进程及左臂实时控制仍未接通。
