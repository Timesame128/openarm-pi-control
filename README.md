# OpenArm π Control

π0.5视觉策略到OpenArm真机运动的控制模块。

```text
src/openarm_control/
├── sensing/       # 双相机、观测快照和状态
├── policy/        # π客户端、动作缓冲和预测时效
├── motion/        # 坐标变换、IK、连续轨迹和几何检查
├── servo/         # 伺服计算、重力补偿和MIT编码
├── hardware/      # CAN、反馈接收和独立看门狗
├── runtime/       # 抓取任务、运行所有者和生命周期
├── recording/     # 日志、录像和MuJoCo回放
├── simulation/    # 假设备与离线装配
└── validation/    # 冻结依赖校验
config/            # 任务配置、基线清单和实时配置
tests/            # 单元测试（另含integration子目录）
vendor/            # 保留原字节及哈希的冻结底层依赖
docs/              # 当前状态和模块接口
```

协作从对应模块目录进入。测试与运行源码分开；历史分析、测量、一次性许可和旧验收脚本已从当前版本移除，首版文件仍保留在Git历史中。

## 开发与检查

```bash
python -m pip install -e .
python -m unittest discover -s tests -p 'test_*.py'
python -m openarm_control --help
python -m openarm_control verify-baseline --robot-root vendor/frozen_robot
```

2026-11-10：10份单元测试文件中的157项检查通过，95项冻结依赖校验通过。单元测试使用数学模型、内存图像和本地协议夹具，不访问CAN。集成测试说明见[tests/README.md](tests/README.md)。

## 运行入口

统一入口为openarm-control或python -m openarm_control：

- verify-baseline：冻结源码与历史验收校验。
- preflight-can-readonly：只读CAN状态查询。
- prepare-task-runtime：绑定任务、姿态和模型审查结果。
- run-task-runtime：凭具体准备和授权执行一次任务。
- save-videos：单独保存当前视频。

重组后的准备过程按新路径绑定全部包内源码。部署本版本时重新生成准备文件；原部署及旧准备记录保留在原位置。控制算法、坐标映射、增益、输出预算和时效参数沿用原实现。

## 当前状态与部署依赖

最新真机记录为2026-11-03：定位完成，π接近30.896秒、132次响应、581拍动作，随后MIT反馈未收齐停用，八轴停用确认；抓取和抬升未完成。方向适配、反馈与时序仍在处理，见[当前状态](docs/status.md)。

机器人运行环境为Ubuntu，仍需原CAN SDK、相机接口、机器人模型/场景及独立π客户端环境。config/baseline_manifest.json保留原robot_root；vendor提供95项冻结文件用于校验和追溯，完整现场资源由部署环境提供。GPU推理与训练在AutoDL OpenPI项目执行。

模块接口与分工见[架构说明](docs/architecture.md)。权重、数据集、现场授权、运行日志和录像不提交到源码仓库。

固定桌面抓取与放置的任务契约、阶段完成条件和最新反馈故障离线回归见[第一阶段计划](docs/pick_and_place_plan.md)。该计划尚未接入真机执行。

## 键盘示教与数据采集

已确定采用键盘人工示教。本轮提供已有观测和教师指令的离线归档、校验与双相机HTML回放：pack-episode、verify-episode、replay-episode。文件驱动的键盘适配已接入，实时设备与训练格式转换尚未接入。数据契约、命令及后续接入顺序见[采集说明](docs/data_collection.md)。

键盘按下/松开事件可通过replay-keyboard离线生成教师指令与episode，原始按键及owner反馈独立保留。输入约定、保持键语义和真实接入边界见[键盘适配](docs/keyboard_teacher.md)。

已从新解压的Dora采集项目实际复用键盘布局、解析函数及Episode/State容器，新增replay-dora-collection离线协议适配。暂停/恢复要求新观测和新owner反馈，不重放旧输入。来源、许可和阶段范围见[源码复用说明](docs/dora_reuse.md)。

### 停用状态键盘意图诊断

独立只读入口和未来现场启动条件见 [停用状态键盘诊断](docs/disabled_keyboard_diagnostic.md)。它只读取既有发布流并记录短按意图，不启动设备、不执行运动，也不放宽原教师/owner的启用门槛。

### 准备文件绑定的键盘动作源

`prepare-task-runtime --keyboard-profile <配置.json>` 可选择无模型键盘动作源，沿用原 owner/provider 和原生授权；默认 policy 路径不变。首阶段夹爪保持当前、无旧路点、结束回本次准备起点。当前仅完成本地离线软件验证，未部署或真机运动；配置和范围见 [键盘执行入口](docs/active_keyboard_runtime.md)。
