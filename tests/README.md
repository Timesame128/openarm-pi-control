# 测试

## 单元测试

```bash
python -m unittest discover -s tests -p 'test_*.py'
```

10个文件、157项检查，覆盖观测快照、连续参考、预测期限、任务状态机、门控、离线协议、执行记录和分阶段准入，以及离线示教存档/回放。使用内存图像、数学模型和本地子进程，不打开CAN；可读取vendor冻结依赖检查哈希。

## 集成测试

integration集中8份需要原部署SDK、机器人资源或OpenCV的回归文件，覆盖原生CAN替身、启动反馈、夹爪/抓取、录像及承载。test_controller.py、test_scoped_runtime.py也提供复用的原控制装配夹具。

这些套件需要原Ubuntu环境、基线清单所指向的资源和旧记录。本次Windows目录整理未重新运行集成测试；上方单元测试命令不执行这些文件。

2026-11-06新增test_feedback_snapshot.py：使用虚拟时钟与内存反馈覆盖八轴全缺失、一次补查、旧缓存及部分恢复拒绝、完整恢复和解析/时效错误；不加载CAN SDK，不打开socket。完整单元套件86项通过。

2026-11-09新增test_demonstrations.py：19项合成数据检查覆盖观测与教师指令身份关联、来源/动作空间、时间顺序和时效、拒绝损坏或不完整存档、不覆盖已有episode，以及CLI和HTML双相机回放。测试显式禁止socket创建。全部单元套件105项通过；95项冻结依赖校验通过。未运行真实设备集成测试。

2026-11-09新增test_keyboard_teacher.py：25项检查覆盖按键重复/释放、保持键、失焦/超时/停止、显式动作语义、唯一所有者身份与逐轴时效、观测身份、现有连续参考器预览及事件文件到episode的CLI链路。测试不创建socket，使用线性运动学oracle和合成图像；全套130项通过，95项冻结依赖哈希通过。

2026-11-10新增test_dora_collection.py：27项检查覆盖五个复制定义的来源哈希、原布局/字段解析、独立录制与输入状态、重复/乱序命令、暂停恢复后的旧目标清除、逐轴时效与generation、空成功拒绝、取消保留审计、导出哈希及完整CLI链路。审查发现的null字段回退和混合布尔值强转已修正并加入回归。全套157项通过，95项冻结哈希通过。未运行Dora服务、GUI或设备集成测试。

## 停用状态键盘诊断（2026-11-11）

`test_disabled_keyboard.py` 新增41项离线测试：只读停用owner身份与时效、8轴完整性、键盘重复/释放/失焦/超时/停止、暂停后重新按键、图像源时间戳去重、独立事件落盘、输出排他、写入与关闭失败、读文件后的收到时间，以及fake Tk生产者故障和清理退出。fake Tk不创建窗口，诊断测试禁止socket；持续X11按住行为未实测，当前现场方案只使用短按。

`smoke_disabled_keyboard.py --output <新目录>` 是明确标记synthetic_protocol_fixture的最小文件输入冒烟，不表示真人输入或实测传感器。完整启动条件和历史实测47快照验证见 [停用态键盘诊断](../docs/disabled_keyboard_diagnostic.md)。本地95项基线使用 `python -m openarm_control verify-baseline --robot-root vendor/frozen_robot`。

## 现场诊断启动顺序回归（2026-11-11）

启动修复当时，`test_disabled_keyboard.py` 为 47 项，`test_disabled_live_session.py` 为 35 项。新增回归覆盖先完成 Tk 初始化再启动只读来源、732 ms 启动延迟、启动积压的握持/方向键拒绝、重复键拒绝与释放重按恢复、来源启动前/期间 Escape、Tk 失败不启动设备，以及启动不重置总期限。该历史版本运行中陈旧观察仍立即失败；当前行为见下面的运行中暂停修复。150 ms 观测和 100 ms 反馈限制不变。

启动修复当时，Windows 全部 239 项单元测试与 95 项冻结基线通过；独立复核重复通过同一套检查。测试使用 fake Tk、fake owner 和 fake camera，不打开窗口、CAN 或摄像头；不能据此判定现场采集已经通过。

## 运行中短暂过期暂停回归（2026-11-11）

当前键盘诊断 58 项、组合会话 39 项，共 97 项 focused 测试通过；Windows 全量 254 项单元测试及 95 项冻结基线通过。新增 15 项覆盖原 150ms 边界、future 与 stale 区分、陈旧候选不掩盖时间回退、已发布 payload/metadata 消失报错、按键回调中即时暂停、释放重按才能恢复、终止时新发现过期、未读观察不宣称新鲜、Tk keysym='space' 和方向键/释放，以及每 tick 观察刷新。

组合测试区分观察年龄过期和真实 owner/producer 故障，验证保存期间才过期的样本不能成为 startup-ready，原始证据仍精确关联，暂停结果进入组合摘要。使用 fake Tk、fake owner、fake camera 和临时文件，禁止 socket 与旧模块导入，不打开设备或真实窗口。

## 主动键盘动作源离线回归（2026-11-11）

`test_active_keyboard.py` 新增29项，使用 synthetic 观测、fake camera/键盘及 FakeLeftDevice，实际驱动 RuntimeOwner/ScopedNativeProvider 分发和回程；测试编码器复用正式来源校验，不替代 SDK/物理模型验证。覆盖准备期 CLI、配置/episode/hash、hold/action 身份、单位、释放重按、150ms缓存检查、键盘/相机采样竞争、延迟 key-up、首次 Escape、结束审计、无模型 worker 和线程清理。故意过期反馈用例确认 STOP_UNCONFIRMED、停用未确认且租约保留，之后仅清理测试自身的假设备租约。

Windows运行时设置 `PYTHONPATH=.`、`PYTHONIOENCODING=utf-8`，使用 Python3.10 的 `-B` 选项。完整顶层套件不包含 tests/integration 的8份原生/历史证据回归，也不打开真实窗口或设备。MuJoCo依赖延迟到实际准备/运行步骤载入，纯软件入口测试不需要安装或模拟它。

本次最终运行：Windows Python3.10 顶层283项全部通过（原254项加主动键盘29项）；95项冻结文件校验通过，can_opened=false、actions_executed=0。`git diff --check`通过，仅有Git行尾转换提示。未运行原生/历史证据集成套件。


## 准备源码缺失拒绝回归（2026-11-11）

`test_preparation.py` 新增7项离线检查：旧flat路径或当前源码缺失时，在bundle/native加载前以 `ValueError: Prepared program changed: <name>` 拒绝；源码哈希、准备身份、plan、外部源码和pose篡改仍拒绝，权限/目录等非缺失读取错误保持原类型。当前63项源码哈希加载使用明确的合成bundle/model/scope，不构造设备。

Windows Python3.10 `-B` 全量顶层290/290通过，冻结文件95/95通过，`git diff --check`通过（仅行尾转换提示）。新证据：`runs/preparation_rejection_20261111T071229Z_e4ef573f/`。原Ubuntu集成测试记录和历史准备未改。

## 主动键盘慢启动与 Tk 清理回归（2026-11-11）

新增 test_active_keyboard_startup.py 18 项和 test_active_keyboard_tk_cleanup.py 9 项；完整顶层317/317通过（22.761秒），冻结基线95/95通过，git diff --check通过。覆盖637/732ms初始化、显式停用握手边界、原100ms拒绝、启动姿态、取消及错误、GC禁用时同线程析构、首次显示ready与20次真实Tcl-only子进程会话。没有打开真实窗口、CAN或相机；没有部署Ubuntu或重跑8份原生集成套件。源码哈希及日志见 runs/keyboard_startup_fix_20261111T083628Z_8ebb9f87/，故障与修复范围见 [主动键盘启动记录](../docs/status.md#主动键盘启动)。此前历史通过不等同于修复后的真机验证。
