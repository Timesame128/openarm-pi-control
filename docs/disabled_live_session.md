# 停用态现场键盘诊断入口

本入口把既有 `ReadonlyOwnerProcess`、既有 `OwnerCameraSource` 和本地聚焦 Tk 键盘窗口串起来。它只记录七维方向意图，不生成执行动作，不做推理，不使能/停用电机，不接管已有 owner，不做自动重试。真正 CAN 查询只由旧 owner 进行，仍使用原 `can1-control.lock`。检测到非全零状态立即失败，不尝试改变状态。

代码和本说明属于待批准的隔离诊断阶段。离线测试不是现场接通结果。部署位置和现场操作计划确认前不运行下面的 live 命令，不覆盖原部署、准备记录、历史日志或录像。

## 输入与来源

- `--legacy-directory` 必须精确对应 manifest 的 `robot_root/pi_left_continuous_policy`。
- 导入旧 owner 之前检查 16 个本地递归依赖文件的已审阅 SHA256；相机/标定的 10 个源文件与配置同样检查。清单在 `disabled_live_sources.py`，不复制 SDK/驱动实现。
- manifest 与 geometry 必须显式提供已核实的 SHA256。沿用原冻结 baseline 检查；任一不匹配即失败，不自动更新清单以通过检查。
- `--output` 必须是新目录。session 由入口新建并同时传给真实 owner、相机和键盘；不修改反馈的 generation、状态或源时间戳。
- `--verify-only` 仅校验文件和导入无启动副作用的模块，不创建输出，不启动 owner/相机/Tk，也不验证显示服务器、设备可用性或当前停用状态。

## 现场命令模板

仅在 Ubuntu 桌面终端中使用。SSH 未配置 DISPLAY 不能证明 GUI 可用；不要自动设置 DISPLAY 或修改 xhost 权限。先在已批准的新隔离副本中设置其 `src` 为 PYTHONPATH，保持旧部署不变。以下输入身份已于 2026-11-11 只读核对，运行时仍重新校验：

```bash
export PYTHONPATH=/已批准的隔离副本/src
/home/timesame/openarm_reproduce_20261017/.venv/bin/python \
  -m openarm_control.sensing.disabled_live_session \
  --legacy-directory /home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy \
  --manifest /home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy/baseline_manifest.json \
  --manifest-sha256 9b938414d6e93c9f97aafee958eab2ffd9cee089ae09835291a66a4cd30e1537 \
  --geometry /home/timesame/openarm_reproduce_20261017/pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/geometry/geometry.urdf \
  --geometry-sha256 42bf4d97d523cc1a2770b46696297279d6d0d663350db25bdaf0af3d44a017c5 \
  --output /已批准的新诊断输出目录 \
  --duration-s 30 --translation-m 0.01 --yaw-deg 1 \
  --deadman-key space --input-timeout-ms 100 \
  --prompt 'Disabled keyboard intent diagnostic only' \
  --verify-only
```

纯软件校验通过后仍需按现场批准方案启动。删除 `--verify-only` 才会启动读状态 owner、相机和本地窗口。translation/yaw 只是日志中的请求幅度，不是发给机器人的位移。

聚焦窗口后按住空格，再短按 W/S、A/D、R/F、J/L 或 G/H；松开方向键与空格，检查意图回零。失焦会清空输入；恢复需重新按键。Escape 或关闭窗口结束。只由现场操作者输入，不生成自动按键或伪造操作事件。

## 时限与失败

1–30 秒是包含 Tk、owner 和相机启动的采集与 GUI **软期限**。原 owner 启动等待最多 15 秒；新入口等首个新鲜相机观测最多 5 秒且不得超过剩余时间。GUI只得到剩余时间。定时器仅设置原查询停止事件和采集停止事件，不发电机命令。

原 owner 固定 75 秒查询上限保持原样。清理不算在30秒内：相机生产线程有限等待7秒；原 owner 的 close 保持原3秒 join，必要时终止进程再等2秒并报错。阻塞线程、错误退出、无快照、无效身份/来源、未来或回退时间戳、损坏的发布文件、GUI异常或任何清理失败，均不能得到完整会话成功结论。仅观察年龄超过原 150ms 时由 GUI 暂停并清空意图，来源仍在原期限内采集；不会自动重启。

## 结果判读

以输出根目录 `summary.json` 的 `passed/complete` 为组合结果，不以 `keyboard/summary.json` 单独判断。文件包括：

- `dependencies.json`：实际路径、SHA256、冻结校验、Python/包版本信息。
- `profile.json`、`keyboard/events.jsonl`：会话和实际键盘接收时间/意图。非训练 episode。
- `owner/readonly_events.jsonl`、`owner/summary.json`：原 owner 的真实反馈和帧审计。
- `pipeline/observations/`：双相机及原始八轴状态快照。
- `saved_validation/validation.json`：逐观测按 `source_timestamps_ns[2]` 精确关联原 owner 状态，并核对原始 qpos 与 NPZ 一致。当前门控反馈不能替代观测的原始状态。

“零 MIT/使能/停用帧”只能来自成功的原 owner `frame_audit.counts`。缺少或失败的审计为未知，不填零。所有原始 query summary 原样保留，即便其中有非零或失败信息。相机时间戳是 cv2 读取后的主机时间，非曝光时间；标定仍是诊断映射，未声明物理精度。

一次会话 `passed` 说明采集、GUI退出、证据关联和清理完成，不等于每个按键已测到；看 `keyboard_events`、`nonzero_intent_records` 和实际日志。不会把空操作或离线 fixture 当成现场键盘验收。

## 离线测试

```bash
python -m unittest discover -s tests -p test_disabled_live_session.py
python -m unittest discover -s tests -p 'test_*.py'
```

测试注入 fake owner、fake camera、fake GUI，禁止 socket 和旧模块导入；不访问设备、不创建窗口。包含启动失败清理、停止/故障/GUI异常、时限、来源与哈希、精确原状态关联及缺失/非零审计拒绝。输出显式标记 `dependency_injected=true`，不代表真实硬件结果。

## 启动顺序修复（2026-11-11）

现场首次运行在首个 GUI 检查时报缓存观测过期：第一份观测的最早源时间距错误约 731 ms，而第二份已保存观测的最早源时间距错误约 28.5 ms。两份保存观测均可精确关联原 owner 状态。证据支持旧流程“先取首帧，再构造 Tk”造成启动间隔和生产者缓存交接竞争；日志没有直接测量 Tk 耗时，不据此断言相机硬件故障。

现在先在主线程创建并完成 Tk 初次事件处理，再启动原只读 owner 和相机。启动期间不轮询、不接受方向或握持输入。来源就绪后仍在未就绪门控下处理启动期间积压的事件，保留已按下键的物理状态；已按住键和自动重复不能变成新输入，必须释放后重新按下。Escape/关闭始终可以结束日志；在来源启动前结束不会创建 owner 或相机。

Tk 初始化也计入原总时限，来源启动完成不重置 GUI 预算。150 ms 观测、100 ms 八轴反馈、运行中来源故障退出和原始时间戳保持不变。新增离线回归用 732 ms 的 fake Tk 构造延迟验证来源在其后才启动，并覆盖积压按键、重复键、释放重按、提前关闭、启动失败和共享期限。实际设备运行结果仍需现场另行验证。

## 运行中短暂过期处理（2026-11-11）

组合入口只对明确的 ObservationStaleError 放行到 GUI 门控，不再把它误分类成生产线程故障。GUI 仍按原 150ms 门槛拒绝陈旧观察并置零意图，显示暂停；收到新鲜、完整校验的观察后恢复就绪，但必须实际释放并重新按键。新快照在保存完成时才超过门槛的，计入 stale_publications 和已保存证据数量，不成为首次启动就绪样本。首次新鲜快照等待仍有原 5 秒/剩余会话期限。

owner 死亡/错误、相机线程异常、无效身份/来源、未来或回退时间、payload 损坏仍结束并走原清理路径。共享 30 秒采集时限、独立查询停止定时器、清理超时、禁止自动重启、零执行命令边界不变。真实故障保留原错误到终端和组合 summary，不额外保留一个会阻塞清理的窗口。

组合 summary 的 observation_readiness 转录键盘摘要的暂停/恢复次数、暂停持续时间、结束时是否暂停和所观察到的新鲜度标签。passed/complete 仍表示会话正常收尾及原始证据校验通过，不表示从未暂停、每次输入均有效或已完成现场按键验收。暂停期间保存的陈旧帧不会被当作有效输入，原始源时间和精确状态关联验证保留。

本地全量 254 项离线单元测试及 95 项冻结基线通过；97 项 focused 诊断/组合测试覆盖本次行为边界。未进行新的部署、真实窗口、CAN、摄像头或运动测试。
