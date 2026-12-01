# 主动键盘启动与窗口清理修复（2026-11-11）

## 本次现场失败事实

Ubuntu 试验目录：`/home/timesame/openarm_reproduce_20261017/field_trial_keyboard_20261111T081130Z`。

08:23:18 UTC 进入 LOCKED / PREFLIGHT；08:23:19 UTC 因本地反馈年龄约 636–637 ms 拒绝继续。许可与 63 项源码校验已通过。本次仅发送 mode_query 8、state_query 24，共 32 个查询帧，0 使能、停用和运动控制帧，未到 READY、没有键盘动作或相机帧。总线错误为 0，完整反馈接收最长约 3.434 ms，请求间隔却达到 637.17 ms。

终态 STOP_UNCONFIRMED，disabled_confirmed=false。最后状态码全 0，但已经过期，不能代表当前停用确认。08:24:08 UTC 只读检查没有控制进程或 OpenArm 锁，只有等待 Enter 的结果终端。失败摘要打印后另发生 Tcl_AsyncDelete wrong-thread 与退出码 132。原始 launcher.log、runtime/summary.json、runtime_events.jsonl 等均保留。

## 修复范围

- `runtime/active_runtime.py`：真实键盘窗口先完成初始化和首次显示，然后才进入 owner.start，仍位于原 try/finally 清理边界内。新增停用启动快照接口，仅允许 PREFLIGHT、generation=0、无可能使能、无控制帧的 owner；原 NativeLeftDevice 限制继续约束 preload/enable 后禁止重握手。
- `sensing/active_keyboard.py`：相机启动前后两个显式慢初始化边界使用已有停用握手，获取新的真实八轴反馈。相机打开前仍要求当前唯一 owner 的新鲜快照。正常帧等待继续使用普通快照，真实陈旧反馈仍失败。
- 增加 keyboard_ui、disabled_before_camera、camera_start、disabled_after_camera、camera_frames、camera_worker_park 阶段起止时间、耗时、异常和结果，写入 keyboard_events.jsonl 及 pipeline summary。诊断时间不修改反馈的核时间戳。
- `sensing/active_keyboard_input.py`：在 Tk 创建线程内销毁窗口并清空回调、显示及 widget/interpreter 引用；避免默认回调异常处理把 traceback 留在其他线程。首次成功显示后才报告 ready，清理故障通过 fault/close 传播。

实际失败日志缺少阶段计时，因此还不能证明这次 637 ms 精确耗在哪一个 Tk 或相机初始化调用。源码中的阻塞区间与闭包引用循环已经确认，修复不把推测写成实测结论。

## 保持不变

100 ms 八轴反馈门槛、150 ms 观察门槛、唯一 CAN owner、真实时间戳、使能前最终 .003 rad 姿态检查、启动按键丢弃与释放重按、deadman、运行期故障退出、回程和安全阈值均不放宽。没有修改原控制器或既有机器人配置。

## 离线验证

Windows Python3.10，PYTHONPATH=src，使用 -B：

- 新增 test_active_keyboard_startup.py：18 项，覆盖 637/732 ms 初始化延迟、边界新反馈、缺失反馈、陈旧反馈、100 ms 边界、启动取消/超时/失败、preload/enable 后拒绝重握手，以及真实 RuntimeOwner 最终姿态检查。
- 新增 test_active_keyboard_tk_cleanup.py：9 项，覆盖 GC 禁用期间创建线程析构、重复/提前关闭、回调/构造/销毁故障、待处理释放事件和 ready 时机。独立子进程完成 20 个真实 Tcl-only 会话，没有加载 Tk 或打开窗口；移除清理的内存变体会重新暴露引用残留。
- 完整顶层 317/317 通过，22.761 秒；冻结基线 95/95 通过；git diff --check 通过，仅既有行尾提示。
- 验证证据及五个源码/测试文件 SHA256：`runs/keyboard_startup_fix_20261111T083628Z_8ebb9f87/verification.json`，同目录含 unit_tests.log、baseline.log 和 diff_check.log。

## 未执行及下一边界

本轮没有硬件访问、CAN 查询、相机操作、GUI 打开、Ubuntu 部署、许可续签或现场重启。Ubuntu 旧包仍为旧版本，不能以本次 Windows 测试结果重试旧启动器。Ubuntu SDK/MuJoCo 的 167 项历史通过属于修复前版本，本次没有重跑。实际 Tk/X11、相机启动时序和物理跟踪/回程仍待隔离软件验证及另行现场验证。

下一步应先复制到新的隔离 Ubuntu 软件目录并验证，不覆盖原控制器或失败证据；后续现场准备需重新获取当前状态、绑定新的源码与准备文件，不沿用旧许可。

## 后续 Ubuntu 隔离软件验证

修复后的源文件已复制并验证到 `/home/timesame/openarm_reproduce_20261017/keyboard_startup_fixed_20261111T084335Z_02e64b04`。213 个 payload 文件哈希一致；原控制器 3201 个 Python 文件与原快照一致，没有覆盖原部署。Python3.12.15、MuJoCo3.13.0、openarm-can1.4.0、NumPy2.5.3、SciPy1.18.1、OpenCV5.0.0.93。

本次新版本：顶层317/317、8份集成套件167/167（0失败/错误/跳过）、vendor及installed基线各95/95通过。集成套件仍明确使用test-only20Hz假启动节拍，生产代码与断言未改。真实MuJoCo及SDK三步键盘编码通过，发送0帧；prepare/load63项源码绑定往返通过，临时准备已清除。没有现场许可、CAN查询、相机打开或真机执行；未通过此步骤重新确认电机状态。

独立Ubuntu Tcl-only测试完成35个真实Tcl会话、3个有界子进程，均exit0且stderr为空。GC禁用时均在创建线程释放，主线程随后GC正常。普通启动ready中位4.064ms、最大34.292ms，关闭中位21.860ms、最大22.843ms。其按键通过Tcl回调模拟，不是物理键盘/X11自动重复验证。

Xvfb/xvfb-run未安装，SSH DISPLAY未设置，因此实际Tk/X11窗口未验证。没有安装软件或修改显示权限。独立桌面辅助脚本已准备但未执行：`software_verification/test_tk_desktop_only.py`，SHA256 `640c838c8133b9525b0b37ef4139eebf032e9ab67b19413132b4b44875454716`。脚本只开输入窗口、最多等待ready3秒后观察5秒，Escape/Close只结束本脚本，不控制机械臂或执行回程。无DISPLAY时明确退出；400次heartbeat及40次按键fake回归验证其持续排空队列，原capacity128不变，无溢出。生产runtime/servo/硬件模块导入及Python socket被阻止。

证据回传至本地 `runs/keyboard_startup_fixed_20261111T084335Z_02e64b04/software_verification/`。真实桌面输入、相机/反馈并行时序、物理跟踪和回程仍待验证，旧现场启动器不可作为修复版入口。
