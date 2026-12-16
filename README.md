# OpenArm 左臂控制与示教

本仓库包含 Ubuntu 端的 PICO VR 示教、双相机采录、手眼标定、LeRobot 数据导出和 π0.5 控制代码。首次使用先做下方离线检查，无需连接机械臂、头显或相机。

## 在 Ubuntu 上首次安装

使用有仓库读取权限的 GitHub 账号。以下命令适用于新的工作目录。现场验证环境为 Ubuntu 22.04 x86_64、Python 3.12 和 `uv`。预先安装 Git、C++ 编译工具、CMake 和 OpenArm CAN 开发库（现场使用 `libopenarm-can-dev` 1.4.0）。如果没有 Python 3.12，`uv` 可按需下载。使用 Git 克隆以保留符号链接和现场安装器所需的标签。

```sh
git clone https://github.com/Timesame128/openarm-pi-control.git "$HOME/openarm-pi-control"
cd "$HOME/openarm-pi-control"
mkdir -p "$HOME/openarm-field/数据与回放/原始数据集"
uv sync --project teaching --python 3.12 --extra hand-eye
python3 -B tools/install_field_can_lock.py
python3 -B tools/install_field_can_lock.py --check
sh teaching/vr.sh --check --input pico
sh teaching/hand-eye.sh --help
sh teaching/export.sh --help
```

三个入口均应正常退出。启动脚本优先使用 `teaching/.venv`。同一账号下的示教和策略共用 `~/openarm-pi-control/runtime/state/can1-control.lock`，请沿用上面的克隆位置。采集数据存放在 `~/openarm-field/数据与回放/`。现有现场的 `~/openarm-field/source` 是指向仓库的快捷方式。

- **预览手柄**　按 [PICO 连接说明](teaching/README.md) 设置本机和头显地址，运行 `sh teaching/vr.sh --preview --input pico`。双手预览使用虚拟起点。
- **接入设备**　先核对[硬件与标定](hardware/硬件说明.md)以及[左臂配置](teaching/configs/left-safe-native.yaml)中的接口、方向、零位、相机和承托条件。仓库配置来自原现场。换机需重新核验，实机需当次授权。当前仅开放左臂实机示教。
- **导出或运行策略**　数据格式见[策略与导出](policy-export/策略说明.md)。下方给出独立的 π 控制环境。实机 π 任务另需本机校验输入、客户端和模型服务。

### 离线检查 π 控制代码

在仓库根目录执行。示教 SDK 与 π 控制代码均使用 `openarm_control` 这个导入名，两者分别安装在各自的虚拟环境中。

```sh
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -e '.[video]'
.venv/bin/python -B -m openarm_control --help
.venv/bin/python -B -m openarm_control verify-baseline --robot-root vendor/frozen_robot
.venv/bin/python -B -m unittest discover -s tests -p 'test_*.py'
```

基线检查应返回 `passed: true` 和 `files_checked: 95`。控制测试使用模拟设备。示教回归步骤见[源码与检查](teaching/README.md#源码与检查)。

## 常用入口

| 要做的事 | 入口 | 实现 |
| --- | --- | --- |
| PICO VR 示教 | `teaching/vr.sh`，桌面入口 `teaching/pico-desktop.sh` | 手柄相对位姿、夹爪、双相机、成功与失败段采录 |
| 录制的双相机数据转训练集 | `teaching/export.sh 原始数据集 新输出目录` | [LeRobot 导出](src/openarm_vla/openarm_lerobot/)按时间戳配对，编码位姿与动作并写入 Parquet |
| π 观测、推理和执行反馈 | `python -m openarm_control --help` | `openarm_control/` 内的感知、策略、运动、伺服与硬件模块 |
| 查旧实现 | `git ls-tree --name-only ubuntu-source-20261201:deployment` | 旧版闭环、J2、ROS 2 试验和代码备份保留原部署路径 |

## 按功能找源码

本仓库使用 `openarm` 作为本地包名前缀，业务源码按[官方目录结构](http://docs.openarmx.com/软件/软件简介/#_3)放在 `src/`。VR 和数据导出参照官方 [VR](https://github.com/openarmx/openarmx_teleop_vr) 与 [VLA](https://github.com/openarmx/openarmx_vla) 仓库分开。

| 模块 | 本机实现 |
| --- | --- |
| [openarm_description](src/openarm_description/) | IK 和重力补偿共用的模型路径和坐标系。网格与 XML 保留在 [MuJoCo 模型库](teaching/lib/openarm_mujoco/v2/) |
| [openarm_motor_manager](src/openarm_motor_manager/) | [CAN FD 连接](src/openarm_motor_manager/scripts/start-left-can-fd.sh)、[速度与标定参数](src/openarm_motor_manager/config/left.py)及[行程计算](src/openarm_motor_manager/utils/teleop_limits.py)。现场配置仍由 [left-safe-native.yaml](teaching/configs/left-safe-native.yaml) 提供 |
| [openarm_ros2](src/openarm_ros2/) | `openarm` 计算关节参考，`openarm_bringup` 启动示教，`openarm_hardware` 提供夹爪协议和 ROS 2 只读反馈，`openarm_gravity_comp` 负责重力补偿 |
| [openarm_teleop_vr](src/openarm_teleop_vr/) | [桥接](src/openarm_teleop_vr/openarm_teleop_bridge_vr/)负责 Windows 转发、PICO UDP 和 WebXR。[遥操](src/openarm_teleop_vr/openarm_teleop_vr/)负责手柄映射、逆解、会话和界面 |
| [openarm_tools](src/openarm_tools/openarm_teach/) | 主相机、腕相机和示教记录器 |
| [openarm_vla](src/openarm_vla/openarm_lerobot/) | 样本对齐、位姿编码和 LeRobot 导出。π 任务执行保留独立的 `openarm_control` 包 |

这套代码使用 Dora 运行示教，ROS 2 发布器只读反馈。现场只启动一个 CAN 控制进程。当前没有部署 MoveIt、同构主从臂遥操或官方 GUI 面板。双手预览与左臂实机的范围见 [PICO 说明](teaching/README.md)。

从仓库根目录运行以下任一命令可离线核对 VR 配置。两个入口加载同一套现场环境。

```sh
sh src/openarm_ros2/openarm_bringup/vr.sh --check --input pico
sh teaching/vr.sh --check --input pico
```

[运行图](teaching/dataflow-left-vr.yaml)、数据集模板、WebXR 页面、SDK 和现场配置继续由 `teaching/` 管理。迁移过的旧脚本转到上表中的实现。修改算法时直接编辑对应的 `src/openarm_*` 模块。

```mermaid
flowchart LR
  T[PICO VR 示教] --> C[参考、驱动与编码器]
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

PICO 连接、现场环境、运行图和离线检查见[示教工作区](teaching/README.md)。采集数据和训练集由目录或命令行参数传入；模型网格、标定和控制测试与代码一起版本化。GPU 训练和推理使用独立的 AutoDL OpenPI 项目。

## π 控制模块

```text
openarm_control/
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

## 已部署的现场环境

初次安装使用上方命令。原现场另外维护了 `runtime/site/`、`runtime/policy-client/` 和 `runtime/python/`。Git 忽略整套 `runtime/`。独立 π 客户端使用与现场控制不同的 NumPy 版本。安装器从 Git 标签 `ubuntu-source-20261201` 读取冻结模块，场景和相机配置来自 `config/`。集成测试见 [tests/README.md](tests/README.md)。

## 运行入口

Ubuntu 的中文策略入口调用仓库的 `tools/field-policy.sh`，在已安装的现场环境中运行 `python -m openarm_control`。VR 示教和数据导出使用 `teaching/` 中的启动器和运行图。常用 π 子命令如下。

- verify-baseline：冻结源码与历史验收校验。
- preflight-can-readonly：只读CAN状态查询。
- prepare-task-runtime：绑定任务、姿态和模型审查结果。
- run-task-runtime：凭具体准备和授权执行一次任务。
- save-videos：单独保存当前视频。

下列命令仅供已有现场标定、四份 P1 输入、`runtime/site/`、`runtime/policy-client/` 和本机 Git 标签的 Ubuntu 使用。新检出做离线检查可跳过此节。

~~~sh
python3 -B tools/install_field_policy_resources.py
python3 -B tools/install_field_diagnostics.py
sh tools/field-policy.sh verify-baseline
~~~

原来的 18 个现场子命令继续可用。老诊断实现从本机 Git 标签安装。依赖回放的诊断需要调用者提供对应的记录。当前现场以 `数据与回放/` 为策略工作目录，相对输入输出从这里解析。录像默认覆盖 `数据与回放/videos/latest/`。真机任务在现行源码下重新生成准备文件并使用匹配的现场授权。

### 现场启动依赖的文件

以下路径都从仓库根目录开始。现场程序和几何模型从这里加载。

| 资源 | 在源码中的位置 | 用途 |
| --- | --- | --- |
| 场景原件（7 个文件） | `config/export-runtime/pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/` | `combined_scene.xml` 是组合场景。`geometry/geometry.urdf` 描述左臂，`assembly/assembly.urdf` 描述整机装配，各自的 `*_provenance.json` 记录来源和哈希。`task_scene.json` 定义任务场景，`selected_initialization.json` 记录选定的初始配置。 |
| 网格与重力模型 | `teaching/lib/openarm_mujoco/v2/assets/collision/`、`config/field-model/meshes/`、`config/field-model/peer_inertial.xml` | 11 个碰撞 STL 中有 8 个与示教共用，另外 3 个及 11 个外观 DAE 存在 `config/field-model/meshes/`。重力计算单独读取 `peer_inertial.xml`。 |
| 准备校验（4 个现场文件） | `runtime/preparation-inputs/p1_review_20261028_v4/` | 顶层 `summary.json` 是审查摘要。`inputs/summary.json`、`inputs/owner/readonly_events.jsonl`、`inputs/pipeline/buffer/ingress_trace.jsonl` 是摘要绑定的三个原始输入。任务准备按 `config/p1_review_inputs.json` 把摘要里的 24 个旧路径映射到源码内，并逐项核对 SHA-256。 |
| 示教现场标定 | [七轴标定及尺量记录](config/field-calibration/)、[夹爪全行程标定](config/export-runtime/pi_left_libero_contract_20261020/gripper_fullstroke.json) | 示教配置引用七轴零位及方向依据，夹爪曲线记录六个实测点。 |
| CAN 控制锁 | `runtime/state/can1-control.lock` | π 控制与示教通过同一文件互斥使用 CAN1。示教与冻结控制器使用同一个锁文件。 |

安装器把当前源码内的网格路径写入 `runtime/pi-control/modules/pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/`。场景原件在上表列出的 `config/export-runtime/` 中。迁移到另一台机器时，要随现场环境带上上表中的 4 个准备校验文件。

## 现场依赖与项目文档

Ubuntu 现场环境提供 CAN SDK、相机接口和独立 π 客户端。机器人模型与场景随源码提供。`config/baseline_manifest.json` 保存原部署基线，安装器生成的 `runtime/pi-control/baseline_manifest.json` 指向本仓库的 `vendor/frozen_robot/`，用于校验 95 个冻结文件。GPU 推理和训练在 AutoDL OpenPI 项目执行。权重、数据集、现场授权、运行日志和录像单独保存。

| 要查的内容 | 从这里开始 |
| --- | --- |
| 图像、模型动作、关节参考和 CAN 反馈怎样形成闭环 | [控制架构](docs/architecture.md) |
| 去哪里采集示教，如何归档教师动作、核验数据和回放 | [采集与回放](docs/data_collection.md) |
| 八轴停用时，如何检查按键、双相机和反馈记录 | [停用态键盘诊断](docs/disabled_keyboard_diagnostic.md) |
| PICO 连接、手柄操作和采录 | [VR 示教](teaching/README.md) |
| 抓取与放置的完成条件、实测停止阶段、键盘试验与修复 | [项目进展与验证记录](docs/status.md) |
