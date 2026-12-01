# 准备文件绑定的键盘执行入口

2026-11-11：已完成本地软件接入和离线假设备回归，未部署、未打开真实窗口/相机/CAN，未执行真机运动。先前 disabled keyboard 诊断是停用采集，不能用于证明运动能力。

## 路径与范围

在 `prepare-task-runtime` 时提供 `--keyboard-profile <明确配置.json>` 选择键盘；不提供时仍使用原 policy 路径。运行入口不接受临时切换动作源。准备文件、episode、plan 哈希、源文件哈希一起绑定配置，旧准备文件或旧授权不能代替新版本准备。

路径为 LocalKeyboardInput → ActiveKeyboardRows → 原 ScopedNativeProvider → 原 RuntimeOwner/RuntimeActuationCore。相机只读同一 owner 的反馈快照，不增加 CAN 读取者；键盘路径不创建模型 worker，也不调用推理服务。软件事件始终带 `hardware_control=false`、`execution_eligible=false`，真实输出仍需原生 permit 和 owner 的逐次检查。

首个任务只允许 `gripper_mode=hold_current`、`finish_behavior=return_to_start`，不能带旧定位路点，不含自动抓取。G/H 被拒绝并暂停输入，不改变夹爪。

## 必须明确的键盘配置

配置必须恰好包含以下字段，无运动参数默认值：

- `schema`: `active_keyboard_profile_v1`
- `input_location`: `robot_host_local_tk`
- `input_semantics`: `held_key_target_offset`
- `translation_m`: 明确选择的正平移目标偏移，最大 0.05 m
- `yaw_deg`: 明确选择的正偏航目标偏移，最大 degrees(0.5 rad)
- `deadman_key`: 不与方向/夹爪/Escape 重叠的按键；空格用 JSON 字面量 `" "`
- `input_timeout_ns`: 明确选择的正整数输入超时
- `gripper_mode`: `hold_current`
- `finish_behavior`: `return_to_start`

W/S 对应 X，A/D 对应 Y，R/F 对应 Z，J/L 对应 yaw，方向沿用 Dora 键位。平移先除以 0.05、角度转弧度后除以 0.5，交给原 native_targets 各恢复一次；不额外乘 dt。数值是每次采样相对当前 TCP 的目标偏移，不保证实际移动固定距离，也不是累计行程上限。

任务的持续时间/总预算仍由原 task 配置明确指定，不从键盘配置推断。准备入口形式：

```text
python -m openarm_control prepare-task-runtime --manifest <清单> --p1-review <审查> --pose-state <新停用姿态> --task <hold_current任务> --keyboard-profile <明确键盘配置> --output <新准备目录>
```

这里只说明软件接口；本次没有生成可用于真机的准备证据或授权。

## 采样、暂停和结束

- 每个键盘采样都检查 150 ms 观测时效，包括缓存快照；原 100 ms 反馈/周期检查、下游 900 ms 来源时限不变。
- 释放 deadman、失焦、输入超时、观测过期或拒绝夹爪输入后，清空当前意图。已物理按住的键不会因自动重复恢复；释放后需重新按 deadman 和方向键。旧 epoch 队列不重放。
- 恰在采样截止点后到达的键盘/相机数据留至下一采样；真正未来时间戳仍报错。延迟的 Tk key-up 单独保留原接收时间与本地投递时间，跨采样或晚于 heartbeat 不会误报为倒退事件。
- 命令 received_ns 是当前命令交付时间，观测接收、原始按键和 heartbeat 时间另存；按键允许早于后来更新的观测。输入消费/丢弃及 finish 原因记录由有界异步 recorder 落盘，控制采样不打开文件。
- Escape 或关闭窗口优先锁存 finish，先于 owner.step 请求原有受控回程，不调用 request_stop。若尚无第一条 provider 行，使用当前准备起点的有效 hold 作为回程种子。窗口在回程和清理中保持可见、禁止继续输入。
- 回程终点是本次准备起点，不是旧 frozen home。Escape/Close 不是急停；其他故障继续遵守原 owner 的故障与几何承载规则，本次未改安全阈值。

## 离线验证边界

`tests/test_active_keyboard.py` 使用显式 synthetic observation、内存键盘、fake camera 和 FakeLeftDevice。它驱动真实 RuntimeOwner/ScopedNativeProvider 分发和回程，编码器是测试专用实现，并复用正式 source admission；不冒充 SDK、物理模型或真机授权。

覆盖配置/episode/preparation 身份、hold/action 的 session/generation/epoch/profile 校验、单位映射、缓存时效、两种截止点竞争、延迟 key-up、释放重按、无积压重放、首次 Escape、结束审计、原停机故障状态、无模型 worker、CLI 和清理。真实 Tk/X11、双相机、原生 SDK/模型审查及运动效果仍需相应环境与新的明确执行范围。
