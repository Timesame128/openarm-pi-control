# 控制器中的主动键盘输入

这是接入 `RuntimeOwner` 的键盘动作源，用来驱动已准备的手臂任务。日常手拖、键盘录制和方块入盒使用[示教工作区](../teaching/README.md)；只想检查按键和新鲜观测时使用[停用态诊断](disabled_keyboard_diagnostic.md)。

## 动作如何进入控制器

在 `prepare-task-runtime` 阶段用 `--keyboard-profile` 选择键盘来源，缺省来源为策略。准备记录绑定起点、任务、动作源、profile、计划和源码哈希。进入运行后沿用同一个 provider 和 CAN 所有者，原生输出仍由本次准备对应的授权约束。[准备与运行入口](../openarm_control/runtime/active_runtime.py)

本机 Tk 输入 → `ActiveKeyboardRows` → `ScopedNativeProvider` → `RuntimeOwner` → `RuntimeActuationCore`。相机读取同一 owner 的反馈快照，键盘分支无需模型推理。事件保留会话、generation、输入批次、观测身份及时间；依据实际派发与反馈判断是否发生运动。[输入管线](../openarm_control/sensing/active_keyboard.py) · [执行所有者](../openarm_control/runtime/runtime_owner.py)

## 输入配置

| profile 字段 | 允许值或意义 |
| --- | --- |
| `schema`、`input_location`、`input_semantics` | 分别为 `active_keyboard_profile_v1`、`robot_host_local_tk`、`held_key_target_offset`。 |
| `translation_m`、`yaw_deg` | 显式正数，平移上限 0.05 m，偏航角上限为 0.5 rad 对应的角度。每次采样相对当前 TCP 产生目标偏移。 |
| `deadman_key`、`input_timeout_ns` | 保持键与方向键、夹爪键、Escape 分开。空格写作 JSON 字符串 `" "`，超时填正整数纳秒。 |
| `gripper_mode`、`finish_behavior` | 只接受 `hold_current` 和 `return_to_start`，任务中不得带初始手臂路点。 |

W/S 为机身前方/后方，A/D 为左/右，R/F 为上/下，J/L 为绕注册世界 Z 轴的正/负偏航。平移和旋转分别按 0.05 m、0.5 rad 归一化，原执行层恢复单位。键值表达目标偏移，实际位移还受姿态、IK 和约束影响。该模式保持夹爪，G/H 会暂停输入。具体幅度和任务时长来自本次配置。[配置校验与键位映射](../openarm_control/sensing/active_keyboard_profile.py)

在 `source/` 目录执行 `./tools/field-policy.sh prepare-task-runtime --help` 可查看准备参数。现场使用的姿态、审查、任务和 profile 须与本次准备相符；原试验的参数和授权只对应当次试验。

## 松键、结束与故障

| 发生的事件 | 控制器行为 |
| --- | --- |
| 松开保持键、失焦、输入超时或观测超过 150 ms | 清空当前意图，沿原参考器制动或保持。恢复需要释放并重新按键，旧事件不重放。八轴反馈与本地周期仍按 100 ms 检查。 |
| Escape、关闭窗口或正常任务期限到达 | 走原有受控回程，目标为本次准备起点。窗口在回程与清理期间关闭输入。现场急停是独立的停止路径。 |
| 几何故障或通信故障 | 几何故障沿用制动和承载保持，释放需要匹配会话并确认外部支撑。通信和驱动异常沿用原停用处理。 |

启动时先完成窗口首次显示，再进入 owner 预检。相机慢初始化前后允许在停用预检阶段重新握手、获取新鲜八轴反馈，进入 preload/enable 后禁止这条重握手路径。Tk 资源在创建它的线程中释放。故障过程、修复验证及仍未验证的实物行为见[主动键盘启动记录](status.md#主动键盘启动)。
