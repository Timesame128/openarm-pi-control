# 停用状态键盘意图诊断

更新：2026-11-11。

## 范围

独立入口 openarm_control.sensing.disabled_keyboard 只读取已经发布的观察文件和当前 owner 反馈，记录本机聚焦窗口收到的键盘意图。它不启动 owner、CAN、摄像头、Dora、模型、控制器或网络服务，不发送使能、停用、运动或夹爪命令。退出窗口只结束诊断日志，不操作机器人。

原 KeyboardTeacher 的正 generation 要求，以及 DoraOfflineCollection 的 READY/RUNNING、8 轴 status=1 要求不变。本诊断不伪造活跃 generation，也不调用 RuntimeOwner.start()。原教师的纯按键/保持键逻辑提取到 keyboard_input.KeyIntentState 后共用。键位直接复用已带许可证和来源哈希的 Dora CARTESIAN_KEY_MAP。

## 数据与时序

- 固定绑定 owner=openarm_left_runtime、interface=can1、明确的 session、generation=0。
- 当前反馈须为 phase=disabled_readonly、8 轴状态整数全 0、hardware_control=false、execution_eligible=false、正确 motor_1…motor_8 顺序和原生 can1 时间戳来源。
- qpos/qvel/qtorque 必须是完整有限 8 维数值，反馈与每轴时间戳均在 100ms 内；拒绝未来、回退或同一时间戳被改写的反馈。
- 观察沿用不可变发布格式，重新检查元数据、NPZ 哈希、RGB/状态形状、原始三源时间戳；最大源年龄 150ms。generation、session、来源不匹配时不接受。
- 实时读取在每次文件 I/O **完成之后**取得机器人主机 UNIX 纳秒时间，用于验证和记录收到时间。原 main/wrist/state 时间戳、observation_ns、created_ns 都不改写。
- current_owner_feedback 仅证明当前门控，不冒充旧观察的原始状态。观察单独保存 original_state_timestamp_ns 和原元数据。需要精确关联时，按原 state 时间戳找 archived owner 反馈，不能把较新的 feedback_latest 贴回旧图像。
- GUI 每个约 20ms 的 tick 都读取当前反馈并检查最新完整发布的观察，然后记录意图，不再额外等待 50ms 观察轮询周期。文件读取与完整校验可能延长 tick，这不是实时系统保证。两类记录独立，不因意图 tick重复写图像。新序号沿用旧图像源时间戳时，source_timestamp_first_seen=false，不算新图像。
- 仅初始尚未发布观察或有效观察超过 150ms 时暂停并清空意图，窗口保留并显示 PAUSED / Intent = ZERO。恢复后须实际松开再重新按下保持键和方向键，自动重复不能恢复旧意图。已发布的不可变文件消失、payload 损坏、身份/来源变化、未来或回退时间戳属于故障并结束 GUI；交互运行的 owner 反馈无效也结束。
- 外层可提供 source_fault 回调，返回故障文本即终止 GUI；读取和接受输入前均检查。本模块不创建或管理生产者。

## 键盘语义和当前 X11 限制

W/S：世界 X 正/负；A/D：世界 Y 正/负；R/F：世界 Z 正/负；J/L：yaw 正/负；G/H：夹爪关闭/打开的意图。位移幅度、yaw 幅度、保持键、输入超时和 session 必须明确填写。这里只记录偏移意图，不是速度积分或已经执行的关节/TCP目标。

松开保持键、失焦、超时、停止会清空意图。普通 key_down 重复不累加幅度。心跳只表示聚焦 GUI 还在处理事件，不代替新按键。Escape、关闭窗口和时长到期结束记录；停止与 terminal 记录不等待下一张图像。

为不延迟保持键释放，本版本立即处理 KeyRelease。X11 某些自动重复会产生相同事件时间的 release/press 对：第一次这样的 release 就清空相应意图，配对重复 press 不重新激活。因此**当前现场试验使用短按**。持续按住越过系统自动重复延迟的连续意图尚未验证，不能宣称连续键盘遥控完成。

暂停、失焦或超时后应完全松开再重按。没有关闭系统自动重复，也没有引入 80ms 延迟保持键释放。真实桌面焦点、键盘布局、X11/Wayland 重复事件仍须现场核对。

## 输出和失败

输出目录必须不存在，不覆盖已有运行记录。session.json 初始标记 complete=false。events.jsonl 追加并 flush，包含 gate、当前反馈、观察、键盘事件、意图、terminal。全部标记无硬件操作、非训练就绪；不产生 teacher_actions 或伪造的执行动作。

terminal 写入、flush、日志关闭与摘要写入全部成功后才发布 summary.json。complete=true **只表示日志正常结束**，不表示抓取成功、源一直新鲜、按键已实测或数据可训练。须同时检查观察/非零意图数量及 gate 记录。缺少 summary.json 或只有 summary.pending 的目录未完整结束。写入/关闭失败会清空意图并退出 GUI，不把残留文件标记成功。flush 不承诺断电后的磁盘持久性。

日志保存源文件路径和哈希，不再次复制每个 NPZ；分析时必须同时保留原发布目录，不删除或改写原证据。

## 未来现场启动条件

以下是待现场启动说明，不代表本次已经部署或启动：

1. 在产生观察和反馈的**同一台 Ubuntu 机器人主机**的桌面终端运行。不要把 Windows 时间当机器人收到时间，不转发或伪造 DISPLAY/Xauthority。
2. 外层已审查、独占硬件所有权的停用只读生产者须持续发布新文件。其启动/退出属于外层流程，本模块不启动它。历史保存目录不能充当实时来源。
3. profile 的 session 与本次生产者一致，generation=0。身份或使能状态变化时暂停，不改变原控制流程。
4. 用已有 Python 环境及 Tk。目标 Ubuntu 现有 Python 可导入 Tk9.0 已检查，但没有实际创建窗口；本阶段无需安装依赖。
5. 指定新输出目录和明确时长（0 < duration_s <= 3600）。现场核对短按、松开、保持键、失焦、源停止和关闭。窗口仅显示意图与门控，不显示相机图像。

profile 示意如下。替换 session，并明确本次幅度与超时；这些数值不是部署控制默认值：

~~~json
{
  "schema": "disabled_keyboard_diagnostic_v1",
  "clock_domain": "robot_host_unix_ns",
  "owner": "openarm_left_runtime",
  "interface": "can1",
  "session": "<本次停用只读生产者 session>",
  "generation": 0,
  "source_mode": "owner_frame_snapshot",
  "translation_m": 0.005,
  "yaw_deg": 1.0,
  "deadman_key": "space",
  "input_timeout_ns": 250000000
}
~~~

已激活环境并位于此仓库根目录时：

~~~bash
PYTHONPATH=src python -m openarm_control.sensing.disabled_keyboard run \
  --profile /absolute/path/profile.json \
  --observations /absolute/path/current_run/pipeline/observations \
  --feedback /absolute/path/current_run/owner/feedback_latest.json \
  --output /absolute/path/new_keyboard_diagnostic \
  --duration-s 60
~~~

源码尚未部署时先由外层完成核对和部署。本模块不带旧主臂、手柄、推理服务、旧右臂默认值或自启动能力。

## 离线验证

~~~bash
PYTHONPATH=src python -m unittest discover -s tests -p 'test_*.py'
PYTHONPATH=src python -m openarm_control verify-baseline --robot-root vendor/frozen_robot
PYTHONPATH=src python tests/smoke_disabled_keyboard.py --output runs/new_synthetic_keyboard_smoke
PYTHONPATH=src python -m openarm_control.sensing.disabled_keyboard validate-saved \
  --capture runs/sensor_capture_only_20261111T022013638537590Z \
  --output runs/new_saved_keyboard_validation
~~~

Windows PowerShell 先设置 $env:PYTHONPATH='src' 后运行相同 Python 命令。baseline 默认 manifest 指向 Ubuntu 原绝对路径；Windows 使用上述本地 frozen root 参数，不改 manifest。

新增 41 个离线回归覆盖停用/使能/身份/完整轴数据/时效，重复/释放/失焦/超时/停止，恢复后新按键，重复图像标识，写入/flush/关闭失败，读文件期间发布的时间竞争，慢读取过期，以及 fake Tk 的生产者故障、持久清理失败退出。fake Tk 不创建可见窗口；诊断测试禁止 socket。

原实测保存目录验证：47/47观察状态时间戳精确关联原 owner反馈，raw_motor_rad一致；32个主相机、22个腕相机、47个状态源时间戳。结果在 runs/disabled_keyboard_saved_validation_20261111/validation.json。没有键盘事件、没有改时间戳，不证明当前设备仍在线。合成 smoke 明确标记 synthetic_protocol_fixture，不混入实测证据。

真实 GUI 按键、实时双流联调和任何物理运动不包含在这些离线结果中。


## 运行中观察暂停修复（2026-11-11）

150ms 观察与 100ms 八轴反馈门槛不变；不修改共享 observations.py、camera_source.py 或原控制器。每次轮询仍执行原 read_published 的完整元数据、哈希、NPZ 内容和源时间戳校验，不按文件 mtime/大小信任缓存，也不修改时间戳。20ms 轮询减少额外消费者等待，但不宣称消除了磁盘或计算延迟。

窗口明确显示 SPACE 是否已被当前输入状态接受为 held。Tk 的 keysym='space' 走原保持键映射；方向键单独按下不会产生非零意图。恢复后先释放所有键，再按住 SPACE 并短按方向键。历史日志没有 space 事件只能说明该日志未记录到它，不证明监听器损坏或用户是否按过。

日志增加 observation_pause / observation_recovery 事件，summary 增加暂停次数、恢复次数、暂停纳秒数及结束时是否仍暂停。observation_freshness 只描述采样时看见的状态：pauses_observed、no_pause_observed 或 not_observed，不保证采样间隔内持续新鲜。陈旧候选不会计入可用观察记录，intent 的 observation_usable=false 且数值为零；它仍参与后续时间戳回退检查。关闭或期限到达时也重新检查门控，不能漏记首次在终止时发现的过期。

本地 58 项键盘诊断回归、39 项组合会话回归和全量 254 项单元测试通过，95 项冻结基线通过。新增覆盖精确 150ms 边界、短暂暂停及释放重按、Space+方向与释放、每 tick 读取新发布、暂停中终止、未来/回退/损坏/已发布文件消失以及真实来源故障。全部使用离线文件和 fake Tk/owner/camera，未打开真实窗口或设备，尚不是修复后的现场验收。
