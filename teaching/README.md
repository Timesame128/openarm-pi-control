# 示教、回放和导出

`teaching/` 包含 Ubuntu 实际使用的 Dora 节点、运行图、驱动适配、MuJoCo 模型和测试。在仓库根目录打开终端。现有 Ubuntu 机器可复用原实验环境；新环境按本目录的 `pyproject.toml` 安装 Python 3.12 和已声明的本地包，例如 `cd teaching && uv sync`。桌面对话框使用系统 Python 的 GTK 3，示教界面使用 Tk。Dora 的上游运动学库和仓库顶层的 π 控制包都使用 Python 名称 `openarm_control`，分别使用各自的环境。

| 入口 | 对应文件 | 数据去向 |
| --- | --- | --- |
| `./teaching/teach.sh --dataset "我的任务" --task "把方块放入盒中" --check` | `collection/drag_task.py` 解析名称、已有任务和元数据 | 打印本次数据目录和任务说明。去掉 `--check` 后启动手拖界面 |
| `./teaching/run-drag-desktop.sh` | `collection/drag_task_dialog.py` 选择新任务或续录，然后启动相同手拖流程 | 与命令行共用数据目录与任务元数据 |
| `./teaching/keyboard.sh` | `dataflow-left-collection.yaml` 连接键盘、FK/IK、平滑、执行、双相机和记录器 | 每个 episode 下保存关节状态、教师动作和两路相机帧 |
| `./teaching/block-to-box.sh` | `dataflow-block-to-box.yaml` 及 `collection/block_to_box_metadata.yaml` | 使用方块入盒任务和对应数据集名 |
| `./teaching/export.sh "/路径/原始数据集" "/路径/新训练集"` | `collection/export_pi05.py`、`pi05_kinematics.py`、`pi05_lerobot.py` | 成功片段按 20 Hz 对齐，输出双路 RGB、8 维状态、7 维动作、语言任务和来源时间戳 |

### 目录和现场配置

- `collection/` 是示教、记录和导出实现。`nodes/` 是 Dora 节点。`lib/` 是本地驱动、运动学和模型。`configs/` 是原实验控制模板。`tests/` 是离线回归。
- `OPENARM_DATASETS_DIR` 可指定原始数据集根目录。原机器人默认使用 `~/openarm_reproduce_20261017/数据与回放/原始数据集`。其他机器默认使用本检出的 `teaching/datasets/`。导出的训练集由第二个命令行参数指定。
- `OPENARM_TEACHING_VENV` 可指定示教 Python 环境。启动器依次查找显式环境、本目录的 `.venv`、已激活环境及原机环境。`OPENARM_LEFT_CONFIG` 选择本次运行配置。桌面上的现场配置选项读取已有 `OPENARM_FIELD_CONFIG` 或原部署的现场文件。
- 原机各程序共用 `/home/timesame/openarm_reproduce_20261017/left_arm_commissioning/can1-control.lock`。现场授权、承载记录和运行日志由现场部署管理。控制参数的物理含义见[手拖和回放](collection/DRAG_README.md)与[键盘和夹爪](collection/README.md)。
- 导出默认使用仓库的 `config/export-runtime/`，里面是原机编码器、夹爪映射、标定和左臂 URDF。导出其他配置录制的数据时，可传 `--native-config`、`--runtime-root` 或 `--surface-height-m`。

### 源码校验

在示教环境中验证导出入口和手拖任务选择：

```sh
./teaching/export.sh --help
./teaching/teach.sh --dataset "离线示例" --task "把方块放进盒子" --check
```

从仓库根目录运行下面的离线回归。各测试文件独立启动 Python，因为部分测试在导入时为 Dora、CAN SDK 或图形界面注册进程级替身。

```sh
(
  deploy=$(cd teaching && pwd)
  . "$deploy/runtime-env.sh"
  export OPENARM_PI05_RUNTIME="$(pwd)/config/export-runtime"
  cd "$deploy"
  for suite in tests/test_*.py; do
    python -m pytest -q "$suite" || exit $?
  done
)
```

原 Ubuntu 树的历史源码和第三方检出版本可以通过 `git show ubuntu-source-20261201:upstream-revisions.json`、`git ls-tree -r --name-only ubuntu-source-20261201` 查看。当前现场从原部署运行，软件检出与实际使能由原控制入口衔接。
