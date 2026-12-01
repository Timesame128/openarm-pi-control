# 键盘执行入口：Ubuntu 隔离验证

时间：2026-11-11 14:58（Asia/Shanghai）。本轮仅复制软件和运行离线检查，没有执行机器人状态查询、使能、停用或运动。

## 隔离副本与完整性

Ubuntu：`/home/timesame/openarm_reproduce_20261017/keyboard_active_20261111T064716Z_3fd19b18`

使用原环境：`/home/timesame/openarm_reproduce_20261017/.venv/bin/python3.12`。没有安装依赖，原 `pi_left_continuous_policy` 未覆盖。207个打包文件传输及测试后哈希均一致；原控制器目录3201个Python文件前后哈希不变。

包SHA256：`735e23b8238f93a3a1356af16edc98cf771319c9eb8a9c31e993768d8d62d7f5`。

实际依赖：NumPy2.5.3、SciPy1.18.1、OpenCV5.0.0.93、MuJoCo3.13.0、openarm-can1.4.0。

## 测试结果

- 顶层283/283单元测试通过。默认manifest对Ubuntu原依赖、vendor冻结副本分别95/95通过。
- 原8套集成测试首轮167项：164通过、3错误、0跳过。controller17/17、scoped_runtime24/26、native_can43/43、persistent_gripper21/21、grasp_task16/16、startup_feedback_epoch14/15、video_recording5/5、continuous_execution_fix24/24。
- scoped_runtime两项错误发生在加速的假启动循环：每50ms虚拟步只等待1ms，而真实异步记录线程需要落盘。只将测试夹具等待改为50ms，未改生产队列、阈值或断言，完整26项复查通过；队列峰值7/64。原错误保留。
- 合并这一明确标注的复查，166/167项覆盖通过。剩余旧准备文件测试仍报错：旧flat路径 `active_policy.py` 在新包变为 `policy/active_policy.py`，实际抛出FileNotFoundError而非测试期待的ValueError。旧证据与断言未改；这不是无条件167/167全通过。
- 新键盘真实接口检查通过：profile → ActiveKeyboardRows → ScopedNativeProvider → RuntimeActuationCore/RuntimeModelGuard → 已安装SDK编码。真实MuJoCo模型9q/9v/33geom。初始hold、空格+W动作、松W后hold共3向量24个8字节包，发送0。观测、状态、时间与代次明确为模拟fixture；历史姿态只作离线模型输入。
- 新版prepare_active_runtime → load_preparation通过，绑定63个PROGRAM_FILES并加载当前包源码。临时任务/profile/历史姿态准备目录已自动清理；没有保留可用于现场执行的准备文件或授权。

测试模块来自新隔离副本，仅在内存中将旧证据相对路径映射到真实、只读原件。SDK硬件构造和socket边界有禁止访问检查，假所有者租约仅在测试临时目录，视频测试只读写合成MP4。新键盘真实编码与prepare/load检查不构造RuntimeOwner或NativePermit、不获取锁。

测试前后CAN1 TX/RX均20,648，错误0。14:58只读核查无控制进程、规范控制锁或相机占用。此检查没有重新读取当前八轴状态，不能据此宣称电机当前姿态或状态。

## 下一次现场操作的具体范围

本次没有启动命令可直接交给现场运行：缺少实际参数、新姿态准备和对应授权。旧disabled诊断入口仍不会运动，不应再用它验证运动。

下一阶段建议分为以下动作，执行前明确对应范围：

1. 选定首个实际键盘profile与任务时长：平移目标偏移、yaw目标偏移、deadman键、输入超时、键盘控制时段与总预算。测试fixture及先前诊断里的数字不是现场默认值。
2. 进行新的停用态八轴/双相机核查，确认唯一控制权、当前起点及场景一致。只有现场条件较先前确认发生变化时再核实变化；不使用旧home、历史姿态或旧准备文件。
3. 用新查询结果、hold_current任务和明确profile生成本次准备，再绑定对应授权。此时需说明启动会使能并建立承载，不是无运动诊断。
4. 首测只验证手臂单方向输入、释放及回程，不动夹爪、不接触物体、不调用模型。可用空格+W检查注册坐标X方向：先按住deadman再短按方向键；松键后停止新增目标偏移并按既有控制器制动/保持。偏移不是固定一次行程或累计移动上限，不能凭profile数字承诺机械臂实际走过多少毫米。
5. Escape/关闭窗口或任务期限走受控回程到本次准备起点，窗口在回程/清理时保持可见，不能把它当急停。实际硬件/几何故障继续遵守原停机或承载规则，不能保证所有故障都能回程；需要急停时使用现场急停措施。

现场Tk/X11按住组合、真实相机时序、启动承载、实际跟踪、停止/回程效果仍未通过此次软件检查验收。首轮范围仅手臂键盘控制；G/H被拒绝，手动抓放与最终抓取采集另需完成。

## 证据与复现

Windows证据：`runs/keyboard_active_20261111T064716Z_3fd19b18/software_verification/`，与Ubuntu隔离目录的同名目录一致。

关键文件：`unit.stderr.txt`、`baseline.json`、`baseline_installed.json`、`integration/report.json`、`integration_paced/report.json`、`keyboard_real_sdk/report.json`、`prepare_load_keyboard_report.json`、`final_integrity.json`。

验证报告归档SHA256：`b854513219f1823f718f4f249e196e680cdf10d249455036ed16585fbda8b6a0`。

在隔离根目录，用原Python并设置 `PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1`，四个纯软件runner分别为 `software_verification/run_offline_integration.py`、`run_scoped_paced.py`、`run_keyboard_real_sdk.py`、`run_prepare_load_keyboard.py`。历史原始结果和新结果应分开保留，不能将重跑覆盖成原先全通过。
