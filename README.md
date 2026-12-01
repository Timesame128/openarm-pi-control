# OpenArm 左臂控制与示教

从这里开发键盘示教、手拖和回放、双相机采集、训练数据导出及 π0.5 抓取控制。日常代码在 `main`。Ubuntu 原部署各阶段的源码保存在 Git 标签 `ubuntu-source-20261201`。

| 要做的事 | 入口 | 实现 |
| --- | --- | --- |
| 手拖示教、保存轨迹、回放 | `teaching/teach.sh`，桌面入口 `teaching/run-drag-desktop.sh` | `drag_task.py` 选任务，`drag_follower.py` 驱动会话，`drag_driver.py` 与 `drag_trajectory.py` 记录和回放关节轨迹 |
| 键盘示教或方块入盒 | `teaching/keyboard.sh`、`teaching/block-to-box.sh` | 对应的 Dora 运行图连接输入、控制、相机和记录器 |
| 录制的双相机数据转训练集 | `teaching/export.sh 原始数据集 新输出目录` | `collection/export_pi05.py` 按时间戳配对，`pi05_kinematics.py` 编码位姿与动作，`pi05_lerobot.py` 写 Parquet |
| π 观测、推理和执行反馈 | `python -m openarm_control --help` | `src/openarm_control/` 内的感知、策略、运动、伺服与硬件模块 |
| 查旧实现 | `git ls-tree --name-only ubuntu-source-20261201:deployment` | 旧版闭环、J2、ROS 2 试验和代码备份保留原部署路径 |

```mermaid
flowchart LR
  T[键盘或手拖示教] --> C[参考、驱动与编码器]
  C -->|实测反馈| T
  C -->|实测关节与教师动作| R[recorder.py]
  V[主相机与腕相机] -->|带时间戳的 RGB| R
  R --> E[episode]
  E --> X[export_pi05.py]
  X --> L[LeRobot 训练集]
  V --> O[π 观测]
  C -->|当前关节状态| O
  O --> P[AutoDL 上的 π 服务]
  P --> A[动作缓冲、坐标变换与 IK]
  A --> S[伺服与 CAN 执行]
  S -->|新一拍反馈| O
```

手拖与键盘的环境、运行图和离线检查见[示教工作区](teaching/README.md)。采集数据和训练集由目录或命令行参数传入；模型网格、标定和控制测试与代码一起版本化。GPU 训练和推理使用独立的 AutoDL OpenPI 项目。

## π 控制模块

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

## π 控制器中的键盘离线适配

本节记录 2026-11-10 的文件驱动适配，提供 pack-episode、verify-episode、replay-episode 三个离线入口。现行 Dora 双相机示教与训练格式转换见上方的示教工作区。数据契约、命令及后续接入顺序见[采集说明](docs/data_collection.md)。

键盘按下/松开事件可通过replay-keyboard离线生成教师指令与episode，原始按键及owner反馈独立保留。输入约定、保持键语义和真实接入边界见[键盘适配](docs/keyboard_teacher.md)。

已从新解压的Dora采集项目实际复用键盘布局、解析函数及Episode/State容器，新增replay-dora-collection离线协议适配。暂停/恢复要求新观测和新owner反馈，不重放旧输入。来源、许可和阶段范围见[源码复用说明](docs/dora_reuse.md)。

### 停用状态键盘意图诊断

独立只读入口和未来现场启动条件见 [停用状态键盘诊断](docs/disabled_keyboard_diagnostic.md)。它只读取既有发布流并记录短按意图，不启动设备、不执行运动，也不放宽原教师/owner的启用门槛。

### 准备文件绑定的键盘动作源

`prepare-task-runtime --keyboard-profile <配置.json>` 可选择无模型键盘动作源，沿用原 owner/provider 和原生授权；默认 policy 路径不变。首阶段夹爪保持当前、无旧路点、结束回本次准备起点。当前仅完成本地离线软件验证，未部署或真机运动；配置和范围见 [键盘执行入口](docs/active_keyboard_runtime.md)。
