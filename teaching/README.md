# PICO VR 同侧示教

**左手柄控制左臂，右手柄控制右臂。** 双手预览分别计算两臂的虚拟末端位姿和夹爪开度。本机尚未载入右臂标定，现场示教只开放左臂。右手柄不会接管左臂或触发左臂录制。

首次使用请先按[仓库安装说明](../README.md#在-ubuntu-上首次安装)建立示教环境。从仓库根目录执行以下命令，先检查配置，再连接头显做双手预览。预览不启动机械臂或相机。现有现场也可通过桌面入口「OpenArm PICO VR」打开窗口。

```sh
sh teaching/vr.sh --check --input pico
sh teaching/vr.sh --preview --input pico
```

## OpenArm 控制接口

示教脚本自动加载 [控制 API](../src/openarm_motor_manager/api.py)。单独检查 Python 能否导入时，在仓库根目录运行下列命令。

```sh
PYTHONPATH=src teaching/.venv/bin/python -B -c 'import openarm_motor_manager, openarm_can'
```

### 按职责查找实现

| 模块 | 职责和入口 |
| --- | --- |
| [CANManager](../src/openarm_motor_manager/can.py) | 发现、配对及读取 SocketCAN 统计。运行中由[唯一控制进程](nodes/dora-openarm/src/dora_openarm/left_safe_driver.py)检查链路和达妙 SDK 总线故障 |
| [Arm、LeftArm、RightArm](../src/openarm_motor_manager/arm.py) | 状态查询和单臂会话。现场会话复用[七轴 MIT、夹爪与反馈核验](collection/split_control.py)和[重力补偿](../src/openarm_ros2/openarm_gravity_comp/desktop_gravity.py) |
| [Robot](../src/openarm_motor_manager/robot.py) | 同批提交左右臂任务，各侧独立执行。按侧汇总完成状态与故障，保留各自的时间戳和序号。两个通道的实际发包时刻由各自控制器决定 |
| [异常](../src/openarm_motor_manager/errors.py) | 通信、电机、配置、运动限制和连接五类异常，保留原始原因与关节号 |
| [VR 遥操](../src/openarm_teleop_vr/) | PICO 桥接、同侧相对位姿、绝对开度、逆运动学和[状态监控](../src/openarm_motor_manager/telemetry.py) |
| [数据采集](../src/openarm_tools/openarm_teach/) | 双相机、带时间戳的实测关节与动作记录，使用 [LeRobot 导出](../src/openarm_vla/openarm_lerobot/) |
| [π0.5 策略](../policy-export/) | 保留 `openarm_control` 的观测、动作、伺服、录像与回放。Ubuntu 使用 `tools/field-policy.sh` 加载独立策略环境 |

示教和 π0.5 分别通过原执行器使用达妙 SDK，共用现场 CAN1 控制锁。采集器订阅已发布的观测和动作，不另建电机连接。

### 调用方式

```python
from openarm_motor_manager import CANManager, LeftArm, RightArm, Robot, errors

manager = CANManager()
channels = manager.discover()
print(manager.pair_can_channels(channels))
for channel in channels:
    print(channel.name, manager.communication_status(channel))
left, right = LeftArm(), RightArm()  # 只加载各侧配置
```

| 接口 | 用法与结果 |
| --- | --- |
| `CANManager` | `discover()` 枚举接口，`pair_can_channels(channels)` 按偶数右、奇数左给出完整物理接口对。配对仅供核对，现场通道仍由配置指定 |
| `manager.communication_status(channel)` | 每次读取该接口累计的收发包数、错误数和丢包数。缺失计数为 `None`，控制窗口中的实时频率另按成功派发和完整反馈统计 |
| `Arm("left")`、`Arm("right")` | 无会话时只查配置。关节编号为 1 至 8，`get_motor_config(8)` 查夹爪型号和 ID，`get_motor_limits(8)` 查标定后的开度范围（弧度） |
| `Arm("left", session)` | 在控制进程中绑定既有会话。原来的使能、七轴 MIT、独立夹爪、回程和外部承托确认仍交给同一个控制进程。运动指令沿用当前会话的时间戳和序号 |
| `arm.get_status(8)`、`arm.get_all_status()`、`arm.show_motor_status()` | 复用已核验的反馈，返回角度、速度、力矩、温度、状态码、内核接收时间和反馈年龄。臂和夹爪分别计时，过期或故障时 `fresh` 为假 |
| `Robot(left=left, right=right)` | 两臂各绑定独立的 CAN 接口和会话。双臂并行派发，每侧串行执行，同时到达的同侧请求在忙时直接拒绝。用 `result.ok`、`result.values`、`result.errors` 查看各侧结果、关节号和原始异常。单臂沿用调用方事件循环，结束时调用 `shutdown()` |

左臂读取 [左臂配置](configs/left-safe-native.yaml) 或 `OPENARM_LEFT_CONFIG`。右臂单独读取 [右臂配置](configs/right-safe-native.yaml) 或 `OPENARM_RIGHT_CONFIG`。右臂的 `can0` 为预留通道，独立标定和现场控制会话尚未接入，实机保持禁用。发现接口不代表通过标定或带载核验。

## 官方 PICO APK 无线连接（默认）

1. 在 PICO 上安装 [OpenArmX 官方应用 openarmx_vr_pico.apk](https://github.com/openarmx/openarmx_teleop_vr_apk/blob/6.0_basic/README_CN.md)。只需安装一次，运行时可以拔掉 USB。电脑与头显连接同一个允许设备互访的 Wi-Fi。
2. 在 Windows 双击 [PICO-WiFi.cmd](PICO-WiFi.cmd)，默认接收原现场头显 `172.20.66.57` 的数据。换机时用 `.\PICO-WiFi.cmd --headset 头显地址 --ubuntu 虚拟机地址` 指定两端的实际 IPv4 地址。保留转发窗口。如果头显地址变了，在 PICO 的 Wi-Fi 详情中查看新地址，在脚本所在目录用 PowerShell 运行 `.\PICO-WiFi.cmd --headset 新地址`。
3. 在 PICO 打开 `openarmx_vr_pico`，在 ROS 主机 IP 栏输入**转发窗口显示的电脑地址**并确认。端口为 UDP 5100。可使用夹爪模式（AIM），先松开两侧握把。
4. 在 Ubuntu 桌面打开「OpenArm PICO VR」，选「官方 PICO APK · 无线」，点「双手预览」。Ubuntu 终端应分别显示两只手的跟随状态、XYZ、夹爪开度和全局速度档。预览没有相机或电机访问。结束预览按 Ctrl+C。现场示教使用相同的无线输入，仍由 Ubuntu 窗口授权和使能。

当前 VMware NAT 路径是头显 → Windows 无线网卡 → VMnet8（192.168.142.1）→ Ubuntu（192.168.142.128）。电脑 Wi-Fi 地址变化时重新启动转发，在头显中更新 ROS 主机 IP。Windows 只接收指定头显的 UDP 包，Ubuntu 只接收指定来源。使用允许设备互通的可信局域网。若转发窗口一直没有收到手柄，检查两端地址、无线客户端隔离及 Windows 对该头显到本机 UDP 5100 的入站权限。无需 ADB 端口反向转发或 PICO 互联。

Ubuntu 默认命令为 `./teaching/vr.sh --preview --input pico`。若 Ubuntu 与头显直接处于同一个局域网，可跳过 Windows 转发，在 APK 中填 Ubuntu 的局域网地址，并在 Ubuntu 命令中加 `--pico-source 头显IPv4地址`。若虚拟机地址改变，Windows 命令可用 `PICO-WiFi.cmd --ubuntu 新虚拟机地址`。

接收端依据 [OpenArmX 桥接协议](https://github.com/openarmx/openarmx_teleop_vr/blob/78807e8a6d3c8c663fc3dd13351fde52637ed755/openarmx_teleop_bridge_vr/src/openarmx_teleop_bridge_vr_node.cpp) 读取有时间戳的左右手包。按同侧握把时建立相对起点，保持既有 1:1 映射。每一侧独立检查时间戳、乱序与超时，另一侧的包不会延长它的有效期。切换位姿来源后松开再握。UDP 只接收手柄输入，本入口没有向头显发送相机画面。相机采录沿用原有流程。

## WebXR 浏览器连接（可选）

Ubuntu 运行示教和设备驱动，PICO 浏览器采集六自由度手柄位姿。需要头显浏览器提供 WebXR、跟踪手柄和 `xr-standard` 按键映射。现场服务只监听 Ubuntu 回环地址的 8765 端口。

1. Ubuntu 桌面打开「OpenArm PICO VR」，选「WebXR 浏览器」，点「双手预览」。也可在 Ubuntu 运行下方预览命令。预览使用虚拟起点，不启动 Dora、相机或 CAN。
2. 如果头显 USB 接在 Windows，先在 Windows PowerShell 打开到 Ubuntu 的本地端口转发，保持该窗口运行。使用已有的 Ubuntu SSH 地址和密钥。
3. 在 PICO 开启开发者选项中的 USB 调试，用数据线连接并在头显中确认这台电脑。打开另一个 Windows 终端，在 Android Platform-Tools 目录运行下方 ADB 命令。如果头显直接接到 Ubuntu，可在 Ubuntu 运行同一组 ADB 命令并省略第 2 步。
4. 在头显浏览器访问 [本机预览](http://127.0.0.1:8765)，进入 VR。预览里可以核对手柄方向、扳机开度和面键。结束预览后再打开现场窗口，两者使用相同端口。

Ubuntu 预览与任务检查

```sh
cd ~/openarm-pi-control
./teaching/vr.sh --check --dataset "VR纸盒" --task "将纸盒放进箱子。"
./teaching/vr.sh --preview --input webxr
```

Windows 上连接本项目的 Ubuntu 虚拟机

```powershell
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 -i "$HOME\.ssh\openarm_vm_ed25519" timesame@192.168.142.128
```

头显 USB 连接在 Windows 时，从 Platform-Tools 目录运行

```powershell
.\adb.exe devices
.\adb.exe reverse tcp:8765 tcp:8765
```

连接依据见 [PICO 开发者模式](https://developer.picoxr.com/document/unreal/test-and-build/)、[PICO 浏览器](https://developer.picoxr.com/document/web/) 和 [Android 端口转发](https://developer.android.com/develop/ui/views/layout/webapps/access-local-server)。ADB 随 [Android Platform-Tools](https://developer.android.com/tools/releases/platform-tools) 提供。

## 操作

| 输入 | 作用 |
| --- | --- |
| 侧握键 | 先松开，再按住。以按下时的手柄和同侧末端为起点，平移和旋转控制同侧机械臂。松开后保持，可把手移回舒适位置再握住。 |
| 右 A | 全局切换机械臂速度档。默认 10%，按一次切到 100%，再按一次回到 10%。按住只切换一次。 |
| 食指扳机 | 按住侧握键时，扳机量线性映射到同侧夹爪的绝对目标开度。松开扳机为全开，扣一半为 50%，扣到底为全闭。松开侧握键保持当前开度，再握住时直接按当前扳机量设定目标。 |
| 左 X（现场） | 开始录制，再按保存为成功段。 |
| 左 Y（现场） | 将正在录制的片段保存为失败段。未录制时无动作。 |
| Ubuntu 现场窗口 | 单独负责使能、回程、外部承重确认及停用。也可以用窗口按钮标注成功或失败。 |

夹爪的 0% 到 100% 对应本机标定允许的闭合到张开行程。现场夹爪按原有速度和加速度限制跟随目标。夹持物体时，重新握住侧握键前先把扳机扣到要保持的开度，以免夹爪张开。

预览默认同时读取两只手柄。用 `--preview --hand left` 或 `--preview --hand right` 可单独查看一侧。预览显示速度档、未限速的虚拟末端目标和虚拟夹爪开度。任一侧丢失追踪后，另一侧仍可独立操作。恢复追踪的一侧须先松开侧握键，再重新握住。

以 Ubuntu 窗口的速度档为准，WebXR 也在头显中显示档位。按 [OpenArmX 网页的两档操作](http://docs.openarmx.com/摇操/VR摇操/VR摇操/#_7)，右手 A 是全局速度键。左臂现场只读取右手的 A 键。重连或右手追踪中断后回到 10%，恢复时先松开 A 再按下。

两档的末端目标均按手柄相对位移 1:1 生成。实物能否同步到达，取决于起姿、关节速度和反馈。只有使用默认空爪任务并在本次窗口确认了承托方案，才使用空爪速度。抓瓶及其他任务保留原有上限。下表单位为 °/秒。空爪数值为编码器已跟上参考时的上限，带载数值沿用装有腕相机和夹爪、按约 2 kg 抓取物的离线估算。

| 速度上限（°/秒） | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 确认空爪 10% | 0.390 | 0.438 | 0.452 | 0.332 | 0.426 | 0.380 | 0.395 |
| 确认空爪 100% | 3.901 | 4.377 | 4.523 | 3.321 | 4.259 | 3.799 | 3.950 |
| 带载 10% | 0.29 | 0.40 | 0.44 | 0.19 | 0.37 | 0.27 | 0.30 |
| 带载 100% | 2.9 | 4.0 | 4.4 | 1.9 | 3.7 | 2.7 | 3.0 |

两种负载沿用原各轴加速度，基准为原档位速度除以 0.25 秒。空爪时，每轴按编码器滞后量扣减可用行程，并为当前 20 毫秒控制步、100 毫秒反馈窗口及制动距离留出余量。收到的七轴反馈超过 100 毫秒时，空爪平滑器保持上次确认的位置。降档沿用快速档制动。MIT 目标速度仍受档位、实际参考增量和重力补偿后的力矩余量限制。松握、输入过期或保持时目标速度归零。

当前达妙 SDK 采用 12 位速度编码，控制器在力矩余量中预留半个速度分度。带载 10% 档下，J1、J2、J5、J6、J7 的目标速度与零速编码相同，这五轴仍按位置参考跟随。带载 100% 档上限七轴均可区分。

夹爪独立限速 0.017 rad/s，加速度上限 0.05 rad/s²。闭合时若实际开度不小于参考值且反馈力矩达到 −1.00 Nm 或更负，立即冻结参考。连续两次不同时间戳的反馈满足条件后显示接触，直到收到超过一个编码器分度的张开指令。接触判断不增加夹持力，原有 2.00 Nm 请求上限和 2.50 Nm 反馈保护保持有效。接触提示只表示闭合遇阻，无法判断物体是否抓稳。

现场逆运动学与七轴平滑器共用最新的关节实测反馈，每 20 毫秒检查一次，最高 50 Hz。跟随期间仅在收到新时间戳时求解，缺帧时跳过该次逆解。采录用的关节观测仍为 10 Hz。

确认空爪后，握住侧握键且已发布新关节目标的每一拍，都会在原有的 `teaching/out/<会话>/log_vr.jsonl` 中产生一条 `[VR FOLLOW]` 记录，无需点录制。用 `epoch` 和 `anchor_mono_ns` 区分会话与每一次握键。记录包含档位、原始手柄位姿、映射后的目标和编码器正解得到的末端位姿。后两者均在 `arm_origin` 下，位置单位为米，四元数顺序为 wxyz。比较时用 `hand_ns`（换算到 Ubuntu 时钟的输入时间）和 `encoder_ns`（编码器反馈时间）对齐。`hold` 标出保持原因，`dropped_before` 标出日志队列满时跳过的条数。日志异步写入，夹爪、回程和停用流程保持原样。

Ubuntu 示教窗口以 10 Hz 更新八轴角度、速度、力矩、反馈年龄和夹爪状态，不额外查询 CAN。七轴和夹爪各自统计最近一秒内完整更新的有效反馈组数与成功下发的控制批次。重复读取同一份反馈只计一次。面板超过 300 ms 未收到数据时提示监控中断。

手柄输入中断或逆解不可用时暂停跟随。某组反馈超过 100 ms 时暂停该组下发，另一组仍须通过自身检查。通信故障、心跳超时或超限沿用驱动故障处理，面板区分故障类型及涉及关节。`stop_unconfirmed` 表示尚未确认停用。

面朝与基座前方一致的方向校正头显。手柄向前、向左、向上依次对应 `arm_origin` 的 +X、+Y、+Z。平移采用 1:1 的相对位移，旋转使用相对四元数。按键依据 [PICO 4 WebXR 配置](https://github.com/immersive-web/webxr-input-profiles/blob/main/packages/registry/profiles/pico/pico-4.json)，具体机型可先在预览中核对。

丢失追踪、侧键松开、断连或手柄采样超过 150 ms 时，撤销未完成的遥操目标。控制器继续保持最近接受的臂和夹爪参考。重新跟随后从新起点计算，连接本身不会使能或回程。头显空间重置或会话退出后需重新进入 VR。独立硬件故障、反馈时效、重力补偿、原关节限位和单一 CAN 所有者继续由现场驱动处理。

## 现场与采录

在桌面选择数据集、指令和现场配置，点「左手柄 → 左臂 · 现场示教」。沿用左臂现有八轴标定和输出限值。配置模板为 [left-safe-native.yaml](configs/left-safe-native.yaml)，其中 `vr_support_plan.loaded_support_reference` 和 `vr_support_plan.fault_handoff_reference` 分别对应本次负载与行程的承载核验、故障与停用交接记录。模板中这两项留空。旧手拖会话的确认不自动转入 VR。

打开现场窗口需要操作员确认本次授权。命令行入口为 `./teaching/vr.sh --live`，沿用 `OPENARM_LEFT_CONFIG` 和 `OPENARM_LEFT_HARDWARE_AUTHORIZED`。现场窗口检查左手柄已连接、侧握键已松开，再由操作员单独点「现场使能」。结束时先保存本段，点「回到起点」，到位并确认外部支撑承重后再停用。头显退出不会关闭现场驱动。

采录写入 `~/openarm-field/数据与回放/原始数据集/<数据集名>/episodes/<段号>/`。默认名称 `left_arm_vr_rgb_dual`，元数据标识 `OpenArmVRCollection`。同名续录核对采录方式和任务指令。主相机、腕相机、实测关节和已派发目标沿用原时间戳和文件格式，成功段使用 [export.sh](export.sh) 导出到新的训练目录。

## 源码与检查

运行测试前，在仓库根目录执行 `uv pip install --python teaching/.venv/bin/python pytest`。

[运行图](dataflow-left-vr.yaml) 将 [PICO 与 WebXR 桥接](../src/openarm_teleop_vr/openarm_teleop_bridge_vr/)接入[手柄映射](../src/openarm_teleop_vr/openarm_teleop_vr/vr_pose.py)和[示教节点](../src/openarm_teleop_vr/openarm_teleop_vr/vr_node.py)。[头显页面](collection/vr.html)保留在部署目录。[双相机与记录器](../src/openarm_tools/openarm_teach/)采集数据，[LeRobot 导出模块](../src/openarm_vla/openarm_lerobot/)生成训练集。现场 Python 与 Dora 环境由 [runtime-env.sh](runtime-env.sh) 加载，共用 `runtime/state/can1-control.lock`。

```sh
cd ~/openarm-pi-control/teaching
deploy=$PWD
. ./runtime-env.sh
dora validate dataflow-left-vr.yaml
python -B -m pytest -q tests/test_vr.py
python -B -m pytest -q tests/test_vr_owner.py
```

可在装有 Node.js 的开发机上执行 `node --test teaching/tests/vr_webxr.test.cjs` 检查左右手柄采样。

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

原 Ubuntu 树的历史源码和上游版本保存在 Git 标签 `ubuntu-source-20261201` 中。
