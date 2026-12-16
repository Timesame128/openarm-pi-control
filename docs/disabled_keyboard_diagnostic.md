# 停用状态下检查键盘输入

用这个诊断可以核对保持键和方向键是否同时被收到、意图能否关联到新鲜的双相机观测和八轴反馈，以及松键或失焦后是否归零。试验期间八轴保持停用。要录制现场示教，使用[示教工作区](../teaching/README.md)。

## 按现有输入选择入口

| 入口 | 数据来源 | 输出 |
| --- | --- | --- |
| `openarm_control.sensing.disabled_keyboard run` | 本机聚焦窗口读取输入，消费外部 owner 已经发布的观测和 `feedback_latest.json`。该入口只读文件，不启动设备。 | `events.jsonl` 保存按键、门控、意图和终止事件，`summary.json` 记录是否完整结束。 |
| `openarm_control.sensing.disabled_keyboard validate-saved` | 已保存的采集目录。按观测的原始状态时间戳匹配归档的 owner 反馈。 | 关联统计及校验结果，可在没有设备时复核。 |
| `openarm_control.sensing.disabled_live_session` | 组合入口协调一个只读 CAN 所有者、双相机和窗口。现场模式会发送查询帧，不发送使能、运动或停用命令。 | 根目录的组合摘要、owner 帧审计、观测与键盘日志、逐帧关联结果。 |

下面的帮助命令可在 Ubuntu 的 `source/` 目录运行。

~~~bash
./runtime/site/bin/python -m openarm_control.sensing.disabled_keyboard run --help
./runtime/site/bin/python -m openarm_control.sensing.disabled_keyboard validate-saved --help
./runtime/site/bin/python -m openarm_control.sensing.disabled_live_session --help
~~~

独立窗口需要同机正在更新的 `--observations`、`--feedback`，以及与生产者会话匹配的 `--profile`、新的 `--output` 和 `--duration-s`。该窗口支持最多 3600 秒。profile 使用 `disabled_keyboard_diagnostic_v1`，明确填写来源、会话、位移和偏航幅度、保持键与输入超时。[独立窗口与校验器](../openarm_control/sensing/disabled_keyboard.py)

组合入口使用另一组参数。`--legacy-directory` 必须和 manifest 记录的原 owner 目录相符；manifest、geometry 及各自的 SHA-256 要与这次输入一致。`--verify-only` 只核对依赖身份。启动现场模式时先准备 Tk，再启动 owner 和相机，启动和采集共用 1–30 秒的软期限，清理另计。旧部署目录已移除，11 月隔离副本的启动命令仅见于当次记录。[组合入口](../openarm_control/sensing/disabled_live_session.py) · [依赖身份检查](../openarm_control/sensing/disabled_live_sources.py)

## 门控与窗口行为

- 只接受 `owner=openarm_left_runtime`、`interface=can1`、本次 `session`、`generation=0`、`phase=disabled_readonly` 和状态码全 0 的完整八轴反馈。逐轴反馈限 100 ms，观测限 150 ms。文件读取结束后核对机器人主机时间，保留原主图、腕图和状态时间戳。
- 窗口约每 20 ms 检查来源。缺少首个新鲜观测或观测过期时显示暂停并清空意图。恢复后先释放，再按保持键和方向键。身份改变、时间倒退、数据损坏、无效反馈或生产者故障会结束会话。
- 保持键与方向键要同时处于按下状态。原 X11 短按试验立即处理释放事件，系统自动重复可能产生释放/按下对。持续长按的结果须看实际事件。Escape、关闭窗口和时长到期结束记录。

## 怎么读一次结果

先看组合根目录 `summary.json` 中的 `passed`、`complete`、`termination`、`error`，再看 `keyboard/events.jsonl` 中的保持键、方向键、暂停恢复和 `nonzero_intent_records`。在 `owner/summary.json` 核对实际查询及控制帧计数；缺少成功的帧审计时，控制帧数为未知。最后用 `saved_validation/validation.json` 核对观测原始状态时间和 NPZ 中的八轴位置。当前门控使用的最新反馈与拍摄时刻的原状态分别记录。

2026-11-11 第三轮正常到期，499 份观测校验通过，但空格与 W 的按下时间没有重叠，非零意图为 0。同一会话中“记录完整”和“测到了组合键”要从不同字段判断。[三轮现场结果](status.md#停用态键盘的三轮试验)
