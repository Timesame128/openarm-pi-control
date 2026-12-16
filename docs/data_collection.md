# 示教采集、离线归档与回放

## 采集与训练导出

现场 [PICO VR 示教](../teaching/README.md) 使用 [VR 运行图](../teaching/dataflow-left-vr.yaml)，原始段写入 `数据与回放/原始数据集/<数据集名>/episodes/`。

训练导出从成功片段按 20 Hz 对齐双路 RGB、8 维状态、7 维动作、任务文本和来源时间戳，写到指定的新训练集目录。VR 控制、录制格式和导出参数由示教工作区维护。[导出实现](../teaching/collection/export_pi05.py) · [策略与导出说明](../policy-export/策略说明.md)

## 已保存输入的离线工具

以下命令操作已经保存的文件。从 Ubuntu 的 `source/` 运行 `./tools/field-policy.sh 子命令 --help` 可以查看必填参数。现场启动器以 `数据与回放/` 为工作目录，跨目录输入输出可传绝对路径。

| 手头已有的输入 | 命令 | 得到什么 |
| --- | --- | --- |
| 双相机观测和明确的教师指令 | `pack-episode` | 新建一段独立的归档，记录任务、结果和输入身份。 |
| 观测、按键事件、采样时刻、owner 反馈和键盘配置 | `replay-keyboard` | 生成七维教师指令、输入审计和 `episode/`。 |
| 观测、Dora 协议事件和键盘配置 | `replay-dora-collection` | 重放录制状态和输入门控，保存请求、拒绝原因及被接受的样本。 |
| 已归档的 episode | `verify-episode`、`replay-episode` | 核验索引和快照，生成带关节状态和教师指令的双相机 HTML。 |

例如，下列命令把一段已有观测封装成归档并查看结果。变量分别指向观测目录、教师 JSONL、新归档目录和新 HTML 文件。

~~~bash
./tools/field-policy.sh pack-episode --observations "$OBS" --actions "$ACTIONS" --output "$EPISODE" --episode-id demo-01 --task "拾取并放置" --outcome unknown
./tools/field-policy.sh verify-episode --episode "$EPISODE"
./tools/field-policy.sh replay-episode --episode "$EPISODE" --output "$HTML"
~~~

## 归档里保存什么

| 内容 | 文件与关联方式 |
| --- | --- |
| 教师指令 | `steps.jsonl` 记录 `command_id`、`source`、`action_space`、动作值、任务阶段和动作时间。按 `session`、`sequence`、`generation`、`observation_ns` 关联已发布观测。 |
| 图像和状态 | `frames/*.npz` 保留 `main_rgb`、`wrist_rgb`、`raw_motor_rad[8]` 和 `model_state[8]`。模型状态经过姿态和夹爪映射，实测八轴角度单独保存。 |
| 整段信息 | `episode.json` 在最后写入，包含任务、索引哈希和显式结果 `success / failure / aborted / unknown`。已有输出目录受保护。 |

归档使用机器人主机时钟 `robot_host_unix_ns`。`observation_ns` 取主图、腕图、状态三个原时间的最早值。指令在快照发布后生成，距最早来源最多 150 ms。这个工具保留原图像、延迟和重复帧信息，建档时不补帧。相机时间戳取自主机读帧，曝光同步精度需另行测量。[归档与回放实现](../openarm_control/recording/demonstrations.py)

每段只接受一种动作空间。`raw_joint_target_rad_8` 表示八个电机的目标弧度，`libero_delta_7` 表示末端平移、旋转和夹爪意图。原始教师目标、准入后的执行参考、实测反馈、模型预测分别标识。上述离线归档标记 `training_ready=false`；动作是否执行要查派发和反馈，训练格式由前述导出器生成。

## 离线键盘与 Dora 协议

- `replay-keyboard` 使用 `--events`、`--samples`、`--observations`、`--profile` 读取同一会话的文件。按键事件保留 `event_id`、`received_ns` 和机器人主机时钟，支持按下、释放、心跳、失焦和停止。采样含 `sequence`、`sampled_ns`、`phase` 和原 owner 反馈。保持键释放、失焦或超时清空意图，恢复需要重新按键。最后一条事件也须有后续采样接收。[键盘教师](../openarm_control/sensing/keyboard_teacher.py)
- 在 `policy_world` 中，W/S 对应 ±X，A/D 对应 ±Y，R/F 对应 ±Z，J/L 对应偏航，G/H 表示夹爪闭/开意图。幅度和超时由配置明确给出。键位产生相对当前末端的目标偏移；系统重复按键不会累加步长。离线预览可交给 `ContinuousReference` 计算关节参考。[输入状态](../openarm_control/sensing/keyboard_input.py)
- `replay-dora-collection` 读取 `command`、`keyboard` 和 `sample` 三类记录。录制的 `start / success / fail / cancel / quit` 与输入门控的 `arm_command=start/stop` 各自记账。恢复要求边界之后的新观测、新八轴反馈和新按键。取消段保留审计，空段不能标成功。七维教师值单存 `teacher_actions.jsonl`，协议事件写入 `protocol_audit.jsonl`。[协议适配](../openarm_control/sensing/dora_collection.py)
- 兼容层复用上游的 `CARTESIAN_KEY_MAP`、`_extract_list`、`extract_qpos`、`Episode` 和 `State` 五个定义。可按文件、行号和 SHA-256 追溯来源。[兼容实现](../openarm_control/compat/dora_collection.py) · [来源清单](../vendor/dora_collection/sources.json) · [Apache-2.0 许可](../vendor/dora_collection/LICENSE)
