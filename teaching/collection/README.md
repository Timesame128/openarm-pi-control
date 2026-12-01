# 原生 Dora 左臂键盘示教与采集

独立的单臂拖动、轨迹保存和一次重放入口见 [拖动示教说明](DRAG_README.md)。

J8 使用独立 POS_FORCE 组，与七轴 MIT 共用唯一 can1 所有者。键盘和手拖模板的八轴请求上限依次为 20、20、9、9、3、3、3、2 N·m。驱动取 J8 现场请求预算与 `gripper_posforce_limits[1]` 的较小值，按本工程的换算除以 4.5 传给 SDK `set_position` 的 `torque_pu`。2 N·m 对应约 0.444 的电流标幺值。键盘、手拖和回放共用 J8 实测停机阈值，反馈力矩的绝对值超过 2.50 N·m 时触发。省略专用反馈阈值的旧计划仍走原来的 0.20 N·m 请求限制。夹住物体时，目标开度和实际开度分别写入动作表和观测表。

入口为项目根目录的 `dataflow-left-collection.yaml`。此图复用原生左臂 FK、IK 求解库、唯一 can1 所有者及原桌面项目的录制界面、B0495 相机和 OpenArm 数据写入器。旧的 `dataflow-left-cartesian.yaml` 是 5 mm 调试入口。采集使用完整版键盘。

示教活动期间，J1–J7 使用 SDK 的 arm 组，J8 使用独立的 POS_FORCE gripper 组。两组共用 can1 所有者。G/H 直接更新夹爪开度目标。两组各有 20 ms 调度，各自检查本组编码器回包。总线故障、持续失联和八轴停用确认仍由同一会话处理。

## 分层调试

| 层 | 实现 | 输入 → 输出 | 单独检查 |
| --- | --- | --- | --- |
| 操作目标 | `keyboard_targets.py` | 按键、编码器 FK、步长 → 线段起点、终点、固定姿态和夹爪开度 | `test_goal` 核对连续两次 W 的累计位移和途中 G 的开度 |
| 末端轨迹 | `cartesian_line.py` | 线段两端、当前 TCP → 当前参考点和横向偏差，单位 m | `test_trajectory` 核对横向偏差 0、0.8、3 mm 时的参考点 |
| 运动学 | `left_ik.py`，由 `ik.py` 调用 | 当前七轴角度和参考位姿 → 七个关节目标（桌面消息另保留模型夹爪槽位），单位 rad | `test_kinematics` 核对求解器的输入、左右臂输出顺序和无解返回 |
| 关节平滑 | `joint_reference.py`，由 `arm_smoother.py` 调用 | 最后确认的指令、实测关节、当前速度和目标 → 下一拍关节指令和速度 | `test_joint_reference` 核对一个 20 ms 步；`test_collection_smoother.py` 覆盖丢步重算与夹爪跟踪 |
| 驱动执行 | `split_control.py`、`gripper_mit.py` | 七轴角度、独立开度 → 七轴 MIT 和 J8 POS_FORCE 派发和各自反馈 | `test_split_control.py` 使用模拟 CAN 单独验证驱动 |

在项目目录 `dora-left-native-20261111` 下运行。第一条只调试插值层，可以把最后的筛选词换成表中的测试名。第二条通过实际的节点处理函数串起一次 W、插值、IK、平滑和驱动确认，使用替代运动学和模拟 CAN。第三条独立测试驱动。

```shell
python -m unittest discover -s tests -p test_control_layers.py -v -k test_trajectory
python -m unittest discover -s tests -p test_control_layers.py -v -k test_pipeline
python -m unittest discover -s tests -p test_collection_owner.py -v
```

定位一次 W 的问题时，先看目标层是否将终点延长 10 mm，再看轨迹层给当前拍的参考点。参考点正确后，检查 IK 输出的七轴目标、平滑器本拍提出的关节位置，最后比较驱动确认的 `qpos` 与编码器反馈。目标序号 `command_seq` 在平滑器输出中记为 `target_seq`；此处的 `command_seq` 转为逐拍派发序号。

## 操作

| 模式 | 按键 | 含义 |
| --- | --- | --- |
| 会话 | Enter | 请求当前左臂所有者开始会话，收到新反馈后才能给目标 |
| 笛卡尔 | Ctrl+1 / Ctrl+2 | 切换 1 cm / 5 cm 平移步长；默认 1 cm |
| 笛卡尔 | W/S、A/D、R/F | 在左侧模型 arm_origin 坐标系沿直线正反向平移。W/S 默认为 X，A/D 为 Y，R/F 为 Z。同方向按次累加，换方向从最新 FK 起算 |
| 笛卡尔 | U/O、I/K、J/L | 以最新 FK 为基准，分别绕 arm_origin 的 X、Y、Z 轴转 +5° / −5°，目标位置取当前实测 XYZ |
| 笛卡尔 | G/H | 夹爪闭合 / 打开，每次 0.05 rad |
| 关节 | Ctrl+0 | 从当前实测角进入关节模式 |
| 关节 | Q/A、W/S、E/D、R/F、T/G、Y/H、U/J、I/K | 依次调整 J1 至 J8，每次 ±0.5°。J8 为夹爪 |
| 会话 | Esc / 活动中请求关闭键盘窗口 | 请求七个臂关节回起点并保持，保留最后的夹爪开度目标。窗口继续显示回程及停用状态 |
| 交接 | Ctrl+Enter | 窗口显示「回程末帧已发送」和七轴实测偏差后，确认支架已托住左臂，再按此键。等候「八轴停用反馈已确认」后可关闭键盘窗口 |

W/S 的接近方向可由键盘节点环境变量 `OPENARM_APPROACH_DIRECTION` 给出。例如 `3,4,0` 沿 arm_origin 的 X、Y 正方向按 3∶4 接近，每按一次 W 默认延长 10 mm，其中 X 增加 6 mm、Y 增加 8 mm。线段以首次按键时的编码器 FK 为起点，沿线保持当时的夹爪朝向。G/H 可在途中调整开度。方向需由操作者给定。

每次有新鲜反馈时，IK 先把编码器 FK 位置投影到指定直线，再在线段上插出下一参考点。沿线前视距离最大 1 mm，横向偏差达到 1 mm 时取投影点纠偏。靠近线段两端时参考点限在线段内。窗口的 `Cross-track error` 是编码器 FK 到直线的垂距，实际偏差随机械臂跟踪而变化。

每个键需要松开后再次按下。网页的 Start 开始记录，Success / Fail 提交本段结果，Cancel 将该段排除出数据集索引。键盘窗口和网页各自接收输入。网页显示记录结果以及动作、观测和图像条数。若显示「停用未确认」，现场急停或隔离驱动电源。夹持物体后的实际开度由编码器记录。

左臂夹爪采用既有实测电机端点，闭合 0.024986648355840302 rad，张开 0.7814526588845663 rad。转换到原生关节坐标时扣除配置的 J8 零偏，再与配置限位取交集。腕爪的速度和加速度取既有左臂配置依据中的 0.025 rad/s、0.05 rad/s²。来源为控制工作区 `openarm-pi-control/vendor/frozen_robot/pi_left_policy_loop_v3_20261026_t9czmo_e/preparation/plan.json` 的 `gripper_execution`。七个臂关节沿用原生平滑算法和左臂速度，使用当前起点、左右臂镜像后的桌面软行程和配置的左臂绝对限位。按键步长是请求量，末端实际位移取决于 IK、行程和平滑器；动作表保存平滑目标。

## 接入现有环境

本图对 J1–J7 使用桌面重力驱动的同一套计算。以左侧关节和实际反馈计算 MuJoCo 重力，比例为 0.65。在原生驱动以当前姿态和零前馈启动后，先等待关节稳定，再用 2 秒逐步加入前馈并配套调整位置指令。交接完成才接受示教键。平滑器给出的物理目标与送往电机的重力修正目标分别保存，回程使用使能前捕获的位置。现场方案的启动前馈和保持前馈都须为零，交接后的七轴增益取桌面配置；各轴前馈还受现场方案的力矩预算约束。

J8 保持 MIT。所有者用实测电机位置和速度计算位置误差与阻尼产生的总扭矩。每个发送帧的电机端 Kp、Kd 均为零，实际编码的扭矩请求受左侧 0.20 N·m 和现场更低预算约束，实测扭矩超过 ±0.35 N·m 时程序报告故障。夹住物体时目标开度和实际开度可以不同，两个值分别写入动作表和观测表。

Esc 复用桌面停止轨迹的线性插值和 50 Hz、2 秒配置，从最后实际发送的电机目标回到本轮使能前测得的七轴起点。左臂在这 100 帧内把示教前馈逐步降到零，夹爪继续保持所选开度。末帧发送并取得反馈后，界面显示七轴的实测角减起点角，单位为度。随后驱动保持末帧位置，直到操作员确认支撑并请求停用。

在键盘示教阶段，J1–J7 从同门配置 `openarm_cell_higher_pd_zero_offset` 读取各轴的单包增量与指令速度。驱动按实际发包间隔检查重力修正后的电机目标。键盘平滑器以 50 Hz 生成目标，七轴的轨迹速度为 2°/秒、加速度为 8°/秒²。准备、回程与支撑停用使用左侧现场流程。驱动继续核验实测位置、跟踪误差、总线状态及反馈时效。

在 Ubuntu 上先激活装有本工程原生节点和 SDK 的 Python 3.12 环境。通过该环境的 `dora` 启动图，节点由 `/usr/bin/env` 在当前 `PATH` 中查找 `python` 和 `dora-openarm-fk`。新增 Python 依赖列在 `collection/requirements.txt`，原生项目的 pyproject 已声明 Dora、PyArrow 和运动学库。从项目根目录运行图时，数据目录相对于该根目录。

- `OPENARM_LEFT_CONFIG` 选择现场左臂配置文件。完整版优先采用现场提供的 `left_safe.support_plan`。该项为空时，使用 `configs/left-safe-native.yaml` 的 `keyboard_support_plan`。其中已填入桌面固定增益、零初始前馈和左侧预算；两次原生反馈检查期间使用相同参数，随后执行实测静止检测和 2 秒重力交接。七个臂轴的 `torque_limits` 约束模型前馈，第八轴的请求预算按桌面驱动的换算传给 POS_FORCE 的 torque_pu 参数。配置引用了左臂七关节官方标定记录。`loaded_support_reference` 和 `fault_handoff_reference` 留给覆盖本次左臂示教范围的现场核验记录。当前部署的硬件开关关闭。
- 执行器读取本次硬件授权环境变量 `OPENARM_LEFT_HARDWARE_AUTHORIZED`。该变量与现场配置的原有授权条件同时成立，且操作员按 Enter 后才会进入启动流程。当前代码和离线测试未设置现场授权。
- 现场环境已准备好时，图入口为 `dora run dataflow-left-collection.yaml`。记录界面为本机 `http://127.0.0.1:8000`。现场人员可在首次录制前填写 `collection/metadata.yaml` 中的 operator 和任务描述。
- 录制同时打开 RealSense 436 主彩色相机（640×480、15 Hz）和 Arducam B0495 左腕相机（960×600、10 Hz）。两路均用 Ubuntu 的 V4L2 by-id 路径和 YUYV 模式。

## 数据

桌面右臂真实第 3 段先手动启动手臂，再开始录制。首个关节按键比开始录制晚约 122 秒。左臂录制器同样从第一条示教目标开始保存平滑动作，按键之前的保持指令继续送往驱动，期间的编码器观测和腕部图像仍可记录。

本版双相机数据集位于 `datasets/left_arm_keyboard_rgb_dual_peer`。每个数字 ID 为独立 episode。原 50 Hz 观测的双相机片段保存在 `datasets/left_arm_keyboard_rgb_dual`。

~~~text
metadata.yaml
episodes/<id>/action/arms/left/state.parquet
episodes/<id>/obs/arms/left/state.parquet
episodes/<id>/cameras/main/<主机纳秒时间戳>.jpeg
episodes/<id>/cameras/wrist_left/<主机纳秒时间戳>.jpeg
~~~

桌面 OpenArm 0.4.0 的两张表均记录 `timestamp[ns]` 和八个 `float32` 弧度值（J1 至 J7 及夹爪）。两组独立派发。示教动作发出后，录制器按派发事件保存两组最近已发送的目标和该事件的 `command_time_ns`。丢弃的步不写入动作表。关节观测按 10 Hz 写入，取 follower 的 `observation_timestamp`。各相机分别保留主机读到该帧后的 `capture_time_ns`。

按下 Success 或 Fail 且含动作、观测、主图及腕图的片段进入 `metadata.yaml` 的 episodes 索引。实际运动以观测表为准。运行中断时可选择 Fail 保存为失败样本，或 Cancel 排除本段。直接退出录制、取消及缺模态的片段均保留文件并排除出索引。界面续编号时跳过已有数字目录，同名 episode 拒绝覆盖。

从项目根目录导出指定 episode 的同步 CSV 和训练数据块：

~~~bash
python collection/prepare_samples.py datasets/left_arm_keyboard_rgb_dual_peer --episode 0
~~~

默认输出在数据集的 `analysis` 子目录。采用桌面 `build_episode3_sync.py` 的匹配规则，保留图像时刻之前最近动作和对应先行观测，观测年龄至多 10 ms、动作年龄至多 20 ms。同一图像若匹配多条左臂观测，取时间最晚的一条。相邻图像间隔 70～130 ms 的连续窗口生成 `episode0_chunks_h10.npz`。状态为 `[N,8]`，未来从下一时刻开始的动作为 `[N,10,8]`，图片路径相对数据集根目录。有效同步数据不足十个后续步时仅生成 CSV。这里保留原桌面关节示教格式；π0.5 的七维策略动作有单独定义。

## 导出 π0.5 训练数据

在带有本机策略几何与标定文件的环境中，从工程根目录运行。命令默认转换所有已登记成功的示教，输出目录必须是新目录。可重复添加 `--episode ID` 选择本批次片段。任务语言取自各段的 `metadata.yaml`，也可用 `--task` 填写这些片段实际演示的任务。

~~~bash
python collection/export_pi05.py datasets/left_arm_keyboard_rgb_dual_peer datasets/pi05_left_lerobot
~~~

导出按 OpenPI LIBERO 接口写本地 LeRobot v2.1 数据集。每行含主图 `image`、腕图 `wrist_image`（RGB 224×224、等比例缩放加黑边）、`state`（8 维）、`actions`（7 维）以及指向自然语言任务的 `task_index`。两张 8 维原始关节表保留在桌面数据集中。

状态复用实际部署的左臂 FK、策略世界坐标、TCP、向下姿态旋转编码和双指开度代理。默认 `--surface-height-m 0.165` 对应已有 165 mm 木台瓶子任务。更换任务高度时，传入执行端使用的同一数值。`--runtime-root` 指向已有的策略标定资源根目录，`--native-config` 选择录制当时的关节零偏配置。

训练时间网格采用本机策略每个动作 50 ms 的节奏（20 Hz）。每一拍只取当时已到达的两张图及实测关节，较慢相机的上一帧可用于相邻拍。动作由当前实测末端到下一拍平滑目标的位姿差计算，平移按 0.05 m、世界系左乘的相对旋转向量按 0.5 rad 归一化。夹爪根据相邻平滑目标标为正闭、负开、零保持；接触导致的目标和实测开度差不作为开合指令。缺视角的旧段不能通过此双图导出。采样有缺口时分段保存，原始时间戳和源 episode 编号保存在 `meta/openarm_sources` 及 `meta/openarm_conversion.json`。公式超出模型动作域或现有姿态标定域时导出报错。

训练端将 LIBERO 数据配置的 `repo_id` 指向该数据集，由任务索引生成 prompt，保留十步动作窗口和 `extra_delta_transform=False`。原始 LeRobot 动作已经是七维增量。OpenPI 的官方固定读取器来自 [LeRobot 0cf8648](https://github.com/huggingface/lerobot/blob/0cf864870cf29f4738d3ade893e6fd13fbd7cdb5/lerobot/common/datasets/lerobot_dataset.py)。

在装有该版本 LeRobot 的训练环境中，可先读取一个样本：

~~~python
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

dataset = LeRobotDataset(
    "local/openarm-left", root="datasets/pi05_left_lerobot",
    delta_timestamps={"actions": [k / 20 for k in range(10)]},
)
sample = dataset[0]
print(sample["task"], sample["state"].shape, sample["actions"].shape)
print(sample["image"].shape, sample["wrist_image"].shape, sample["actions_is_pad"])
~~~

## 离线复核

在具备 NumPy、PyYAML、filelock、PyArrow、Pillow 的 Python 环境中，从项目根目录运行：

~~~bash
python -B -m unittest discover -s tests -p "test*.py"
~~~

测试使用模拟窗口、传输、求解器及 CAN。Parquet 写读、JPEG 解码、原生平滑计算和十步数据块为实际执行。另用桌面项目的原同步、分块脚本，仅调整臂侧、目录和 episode 编号，对同一段离线数据逐项核对。来源目录为 `06_data_collection/dora-openarm-data-collection` 及其同级 `datasets/keyboard_real_data/right_arm_rgb_smoke_v1/analysis`，原许可随附于 `collection/LICENSE`。
