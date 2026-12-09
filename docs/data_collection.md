# PICO VR 示教与离线采集

当前入口和数据位置见 [VR 示教](../teaching/README.md)。以下为原键盘采集记录，仅供历史复核。

更新：2026-11-09。首个任务为固定桌面拾取物品并放入指定区域；用户确认现场采用键盘，没有主臂或手柄。

## 当前已完成的链路

已保存的双RGB/状态观测 + 显式教师指令 JSONL → 独立 episode → 完整性检查 → 双相机 HTML 回放。

本轮新增的是不访问设备的归档与回放工具，不是实时键盘遥操作器。当前没有启动键盘监听、CAN、相机或策略服务器。现有真实执行入口和控制参数保持原样。

新增模块：`src/openarm_control/recording/demonstrations.py`。

## 确定的采集方式

采用键盘人工遥操作，后续把输入适配到当前左臂的执行器、IK、连续参考和唯一 CAN 所有者。键盘负责人工目标输入，现有控制链负责准入和执行。不要另启旧 Dora 右臂驱动与当前控制器争用 CAN。

依据在控制工作区的历史归档中：

- `旧版本/peer_projects_review_20261017_476bc84a/06_data_collection/dora-openarm-data-collection/dataflow-keyboard-real-collect-smooth.yaml`：已有键盘末端目标 → IK、关节目标 → smoother 的设计；记录的 action 是平滑后关节目标，observation 是实测 q；当时没有相机。
- 同目录 `nodes/dora-openarm-keyboard/src/dora_openarm_keyboard/main.py`：支持关节键控及 XYZ/yaw/夹爪输入。末端目标格式为 [xyz, qw, qx, qy, qz, gripper]，不是当前策略的七维动作。
- `旧版本/projects_review_20261014_085636/项目分析与部署复用.md`：历史右臂键盘冒烟测试记录了1,388条目标、339条实测状态，无图像。这些统计来自归档审核，不是本轮重新采集。

旧项目的右臂设备、夹爪方向、步长、限位和重力参数不能直接用于当前左臂。键盘离线配置已显式规定七维归一化动作、策略世界系和按住/松开语义，并有回归检查。现场按键布局、目标幅度和输入超时尚未指定，不使用测试夹具冒充设备配置。

## 需要区分的四层数据

1. **teacher**：人工原始输入及产生的目标，包含输入设备、模式、单位、坐标系、事件时间和指令 ID。
2. **reference**：通过准入、IK、平滑后真正交给执行器的 q/v，包含修改或拒绝原因。
3. **measured**：实测八轴 q、速度、力矩、状态码及各轴时间戳。
4. **policy**：模型预测如同时存在则独立保存，不标成人工示教。

基础episode保存显式 teacher 指令、双 RGB、raw_motor_rad[8] 和 model_state[8]，以及原始观测元数据。新增键盘离线适配器在外层保存原始按键事件及提供的owner反馈快照，并支持现有连续参考器的纯计算预览。实时执行参考及完整反馈采集尚未接入。因此文件通过校验不代表指令已执行，也不代表可以训练。

`model_state[8]` 不能等同于实测八轴关节角；其构造包含现有 LIBERO 旋转约定和夹爪行程代理。两者同时保存。

## 第一版存档格式

每段独立保存，不覆盖已有 episode：

```text
episode/
  episode.json
  steps.jsonl
  frames/
    000000.npz
    000001.npz
```

- NPZ 保留已发布快照的原始字节和哈希，含 main_rgb、wrist_rgb、model_state、raw_motor_rad。不缩小训练原图。
- steps.jsonl 一行一条显式教师指令，关联 session、sequence、generation、observation_ns；保存相机/状态三个原时间戳、快照发布时间、指令时间和阶段。
- episode.json 保存 schema、任务、episode ID、来源、动作空间、结果和索引哈希。最后才写入；不完整目录不能通过校验。
- 结果为 success / failure / aborted / unknown，由采集方显式提供；工具不从图像猜测成功。
- 当前每个 episode 只有一种来源、动作空间、时钟域和 generation。
- 始终标记 training_ready=false，语义为 declared_teacher_command_not_measured_or_proven_executed。

教师 JSONL 每行的字段必须明确：

```json
{
  "command_id": "command-0",
  "session": "fixture",
  "sequence": 0,
  "generation": 1,
  "observation_ns": 1799999999996000000,
  "action_timestamp_ns": 1800000000010000000,
  "clock_domain": "robot_host_unix_ns",
  "source": "synthetic_fixture",
  "action_space": "raw_joint_target_rad_8",
  "values": [0, 0, 0, 0, 0, 0, 0, 0],
  "phase": "approach"
}
```

以上仅为合成格式示例，不是机器人目标值。真实数据使用 human_teleoperation，并关联 owner_frame_snapshot；合成图像不能被重新标记为真实示教。

## 动作空间与训练接口

存档器支持两个显式且不可混用的空间：

- `raw_joint_target_rad_8`：七关节和夹爪的原始物理电机目标，单位 rad。保留真实输入数值，不声称是当前模型的训练标签。
- `libero_delta_7`：现有策略接口的七维数值。归档时不转换、不裁剪；实际执行仍由原控制代码处理。

当前 `motion/cartesian_reference.py` 对七维动作的含义为：前三维裁剪到 [-1,1] 后乘 0.05m；后三个旋转向量分量裁剪后乘 0.5rad，在策略世界系左乘；夹爪正闭、负开、零保持。不额外乘 dt。

八维关节目标、八维末端位姿和七维 LIBERO 动作不同。后续转换必须明确采样时间网格、基准姿态、坐标系、旋转和夹爪约定，并用重建回归证明；本轮没有 LeRobot/OpenPI 训练数据导出或模型训练。不能把策略自己输出的动作直接当作人工示范。

## 时间同步

- 先在机器人主机统一记录原始时间，当前格式为 robot_host_unix_ns。Windows 按键若经网络传输，应另存客户端时间，并在机器人主机接收时打戳；不能直接把两台主机的时间相减。
- 复用已有观测快照：主图、腕图、状态三个时间戳中最早者是 observation_ns，不能用归档时间或模型返回时间刷新它。
- 当前相机源使用主机读帧后的时间戳，不是相机硬件曝光时间，尚未验证曝光同步。
- 本轮拒绝早于快照发布时间的指令、超过最老观测150ms的指令、超过150ms的源时间跨度，以及重复/倒序的观测和动作。150ms是离线存档质量条件，沿用快照诊断窗口，不修改100ms执行反馈检查或900ms策略时效。
- 工具不补帧、不重采样。报告实际平均采样率、最大间隔、最大源时间跨度、观测到指令延迟，以及各源重复帧数。
- 现有主相机15fps、腕相机10fps，首轮可用10Hz作为采集调度候选，但必须实测。不能把合成夹具的10Hz结果当作硬件采集性能。
- 在进入训练前，还需明确暴露时间误差、输入处理延迟、执行参考延迟、丢帧规则和训练采样网格；具体阈值根据实测选择。

## 离线命令

以下命令只读已经保存的输入，输出新的存档或 HTML，不访问设备：

```bash
python -m openarm_control pack-episode --observations <快照目录> --actions <teacher_actions.jsonl> --output <新episode目录> --episode-id <唯一ID> --task "fixed-table pick and place" --outcome unknown
python -m openarm_control verify-episode --episode <episode目录>
python -m openarm_control replay-episode --episode <episode目录> --output <新的replay.html> --max-frames 200
```

快照目录为现有 `publish_snapshot` 生成的 `observation_N.json` 和 `request_N.npz`。动作必须显式关联其身份，不采用按文件顺序或最近时间猜测配对。

HTML 是本地双相机查看器，按保存的指令相对时间播放，显示原始关节反馈、模型状态和教师指令。仅预览图像缩小，默认最多200帧；若截断会明确标注。绝不执行机器人轨迹。纳秒时间戳在浏览器中以字符串显示以保留精度。

## 接下来的接入顺序

1. 已完成键盘输入适配器和离线事件回放：记录按下/松开和目标，明确坐标、单位、夹爪语义；不向电机发送。详见[键盘适配](keyboard_teacher.md)。
2. 把适配器接入唯一控制链的受控入口，补齐 reference、measured 和故障/停止记录，避免第二个 CAN 读取者。
3. 现场先核对键盘方向、相机角色、工作区、支持方式和停止流程，再按当次授权验证实时采集。
4. 保存少量完整、成功或失败都可追溯的拾取→移动→放置 episode，人工回放验收。
5. 明确并测试与当前模型一致的动作转换和训练格式，之后才进入 AutoDL 训练。

当前反馈收集故障仍需要真实原始日志定位；本轮不修改 CAN 超时、停用/保载逻辑或现有运动参数。

2026-11-10进展：已加入新解压Dora源码的纯组件复用和离线command/arm_command适配，详见[源码复用说明](dora_reuse.md)。真实GUI、Dora进程及左臂实时控制仍未接通。
