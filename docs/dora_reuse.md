# 复用完整 Dora 采集代码：第一阶段离线适配

更新：2026-11-10。

来源：用户新解压的 `C:/Users/Timesame/Desktop/Projects_extracted/Projects/OpenArmVisionGrasping/06_data_collection/dora-openarm-data-collection`。

## 实际复制并使用的源码

`src/openarm_control/compat/dora_collection.py` 隔离复用五个原始定义，定义体保持原样：

- keyboard/main.py 的 CARTESIAN_KEY_MAP。
- keyboard/main.py 的 _extract_list、extract_qpos。
- dataset-recorder/main.py 的 Episode 数据容器。
- data-collection-ui/main.py 的 State 数据容器。

各源文件的完整相对路径、行号、SHA256及抽取片段哈希位于 `vendor/dora_collection/sources.json`；Apache-2.0许可证位于同目录 LICENSE。保留 Enactic 版权和改动说明，没有导入原 main.py。没有独立上游生命周期状态机可复制，本轮的状态适配是新代码。

运行依赖仍为本项目已有依赖。没有安装或导入 Dora、PyArrow、FastAPI、Tk，也没有复制旧机械臂驱动、相机启动、平滑器或数据写入器。

## 键盘布局与语义

`dora_keyboard_profile(base, translation_m=..., yaw_deg=...)` 复用原键位：

- W/S：世界X正/负。
- A/D：世界Y正/负。
- R/F：世界Z正/负。
- J/L：世界Z旋转正/负。
- G/H：夹爪闭/开意图。

translation_m、yaw_deg及base中的保持键、输入超时、session、generation必须显式指定，没有现场默认步幅。转换使用当前七维动作的0.05m/0.5rad尺度，超过原动作范围会拒绝。

这里使用当前左臂的 `policy_world` 约定，不把旧右臂FK坐标直接改名。G/H映射到当前夹爪正闭/负开意图，不复制旧右臂[-0.70,0.30]限位或原电机方向。

原键盘GUI每次新按键更新持久绝对目标；本适配沿用当前已测试的“按住键时产生目标偏移，松开保持键/失焦/超时清空输入”语义。复制的是布局与解析代码，不声称完整移植了原Tk遥操行为。既有键盘profile没有被替换。

## 录制与控制请求分离

`DoraOfflineCollection` 保留原协议拼写：

- command：start、success、fail、cancel、quit。
- start的metadata：episode_number、task_index。
- arm_command：start、stop。

这些都是保存的离线事件。arm_command仅改变输入门控，不会给任何机械臂发送启停命令。UI状态中的“请求”和“已保存反馈”不代表当前设备状态。

输入门控为 PAUSED → WAITING_FRESH_OWNER → READY：

1. command=start只开启一个episode，输入仍暂停。
2. arm_command=start清空旧键盘对象，设置新的恢复边界。
3. 接受的第一份观测必须来自恢复边界之后，所有者反馈及八轴时间戳也必须更新。
4. 仍检查owner=openarm_left_runtime、can1、固定session/generation、READY/RUNNING、八轴状态全1及100ms反馈时效。
5. 首次绑定只有零教师输入。绑定之前的按键不排队；必须之后再按保持键和运动键。
6. arm_command=stop保留正在录制的episode，但删除键盘对象和旧按键目标。
7. 反馈或观测错误会暂停输入，不能凭下一帧自动恢复。
8. 如果真实owner的session/generation改变，拒绝在旧episode里静默重绑定。需结束旧episode并用新身份准备新的适配器。

本轮不替换 RuntimeOwner、OwnerLease、ScopedNativeProvider、现有规划器或停止/保载流程。真实运行中禁止更换provider的约束保持。

## 数据完整性

- 重复start不能替换内存记录；空episode不能标成功；idle finish、重复ID、倒序事件会拒绝。
- 一个适配器只处理一个episode。完成后不能复用对象开始另一段，防止旧目标/旧列表带入。
- success/fail是协议显式结果标签，不是自动判定真机任务成功。
- cancel标为 aborted / discarded_preserved_for_audit，保留审计数据，不执行上游删除目录的操作。
- quit将未结束episode标为aborted，不声称已停机。
- 上游Episode容器保存左臂实测关节位置及其原时间戳；left_actions保持空，因为本轮没有已执行的八维关节目标。
- 七维teacher另存teacher_actions.jsonl，不塞进上游“已执行关节动作”的字段。
- 原始按键、控制请求、采样及拒绝原因保存于protocol_audit.jsonl；完整接受样本保存于keyboard_inputs.jsonl。
- qpos解析复用上游Struct/flat/nested格式，但在float转换前拒绝文本和布尔值，并检查有限八维数值。canonical qpos_rad与Dora payload同时存在且冲突时拒绝。
- 使用既有不可覆盖episode存档器，保留双RGB原始NPZ、来源时间戳和身份。collection.json在其他文件及episode完成后才写入，记录外层文件哈希。
- 空失败/取消段只保存审计，没有虚构图像和训练episode。所有结果仍为training_ready=false。
- 这是文件回放和结束后导出，不是已实现断电恢复的实时采集服务。

## 离线命令

```bash
python -m openarm_control replay-dora-collection --observations <已发布快照目录> --events <trace.jsonl> --profile <键盘profile.json> --output <新目录> --episode-id <ID> --task "fixed-table pick and place"
python -m openarm_control verify-episode --episode <新目录>/episode
python -m openarm_control replay-episode --episode <新目录>/episode --output <新HTML>
```

trace.jsonl的行type分为：

- command：event_id、channel、value、received_ns、metadata。
- keyboard：event字段为已有键盘事件格式。
- sample：sequence、sampled_ns、phase、feedback。

所有时间由同一机器人主机时钟产生；这里不会把旧Dora消息到达时间或Windows客户端时间当作真实曝光时间。sample可携带保存的dora_qpos_payload，用原解析器转为qpos_rad。它仍需完整的左臂所有者身份与反馈时间信息，不能把旧right/can0数据直接重命名成left/can1。

本地合成例子：`runs/dora_reuse_smoke_20261110/`。样例只证明软件流程，不代表真实传感器频率、动作或设备状态。

## 没有照搬的原运行逻辑

- manual RGB graph虽然设置UI_AUTO_START_ARM=0，但UI缺省允许启动机械臂，因此没有复用其启动入口。
- 原“Pause Arm”只发送arm stop，recorder没有录制pause/resume；不能将二者混同。
- 原smoother不消费机械臂启停状态，保留target并持续发送HOLD；新目标还会重置其速度。它没有被接入当前连续参考链。
- 原recorder允许重复start覆盖内存状态，空成功和idle finish缺少guard，部分文件直接写最终路径；继续使用当前存档器，不复制其writer。
- 原图像消息时间不等于曝光时间；50Hz动作、10Hz观测和20HzRGB不能按列表索引拼接。

下一阶段才处理实际GUI/事件传输、控制与相机双节拍、实时执行参考/反馈记录和当前左臂实机验证。现场幅度、方向、输入心跳及退出/故障处理仍需实测；本轮没有部署或操作设备。
