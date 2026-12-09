# 左臂安装姿态粗核对

本页记录 2026-10-19 当时的测量与判断。当前七轴零位确认、夹爪曲线及现场控制锁见 [硬件说明](../../硬件说明.md)。

本轮读取了真实左臂静止反馈，生成官方几何模型的姿态对照图。未使能电机、未写入零位、未执行 checkpoint 动作。它仍是部署前检查，不代表已经完成抓取任务或整机标定。

## 本次结果

- 该次复核保存的 [测量 JSON](/home/timesame/openarm_reproduce_20261017/数据与回放/姿态核查/runs/20261019T145327Z_1f602a15/measurement.json)。
- 8 电机反馈稳定，原始 CAN 审计通过且全部停用。各轴采样峰峰值最大约 0.000382 rad。
- 官方描述仓库：`/home/timesame/ros2_ws/src/openarm_description`，`main` 分支；检查时工作区干净。
- 展开模型 SHA256：`a73d05e312b4bd617284e99f9f61e90bebc3cdb7d5a870d7c90c888fdc8f0804`，与采集时相同。
- 结果保存在 [姿态复核报告](/home/timesame/openarm_reproduce_20261017/数据与回放/姿态核查/runs/20261019T145327Z_1f602a15/pose_review.json)。此前单独保存的 PNG 已清理。
- 绘图所用逐链接变换与原有 FK、采集记录的末端变换在 `1e-10` 容差内一致；全部网格解析成功。

图中左侧是 URDF 几何坐标 `q=0`；中间是假定“关节角等于电机反馈、方向和偏移暂取默认值”时的当前姿态。手指网格使用名义零角，仅作为外形示意，不能当作实测开度。右侧桌面高度也只是示意。

## 需要现场提供

保持同一姿态，测量相对于同一桌面的两个**垂直高度**，单位毫米：

- A：最上方靠近立柱的左臂 J1 电机轴心。
- B：两指最前端连线中点。

同时说明实际左臂是否像图中一样基本竖直下垂，桌面或立柱是否明显倾斜。B 处实际指尖与 CAD 名义工具点可能存在偏差，因此这只是粗核对；保持测量位置定义一致并记录估计精度。

当前暂定模型的 A 到名义 TCP 垂直落差为 **573.093 mm**。这个值由模型计算，不能当作现场尺寸填入。收到现场数据后，还需重新读取反馈并确认姿态未改变，才能配对保存。

两个高度只约束竖直几何关系，不能单独求完整的六自由度安装坐标、七轴零位/方向、工具姿态或 LIBERO 策略世界坐标。不会据此把这些项目自动改为“已验证”。

## 同门代码中的配置线索

只读检查了原有解包目录 `D:/Experiment/autodl-openpi-control/peer_projects_review_20261017_476bc84a/06_data_collection/dora-openarm-data-collection`：

- `dataflow-keyboard-real.yaml` 的右臂实机节点引用 `openarm_cell_higher_pd_zero_offset`。
- 对应 `lib/openarm_driver/src/openarm_driver/configs/openarm_cell_higher_pd_zero_offset.yaml` 中，左右臂 8 项 `joint_offsets` 均为零。
- `lib/openarm_driver/src/openarm_driver/driver.py` 读取时采用 `qpos_raw - joint_offsets`，发送目标时采用 `target + joint_offsets`。
- 同一源码另有非零偏移的 `openarm_cell.yaml`。没有把这些不同配置混用，也没有把其中参数写到电机。

这说明同门的一个实机流程**预期使用零偏移约定**，是本轮默认映射的来源线索；代码本身不证明该流程已在当前左臂运行，也不证明实物零位和方向已标定。仍需现场姿态、尺寸和后续方向核对。

## 当前姿态的另一条线索

按上述暂定映射计算，J4 为 `0.009346 rad`，约 `0.5355°`，接近模型下限；末端平移雅可比奇异值为 `[0.6878303, 0.5902622, 0.00420245]` m/rad，条件数约 `163.67`。这提示伸直附近部分运动方向的灵敏度较差，是后续分析逆运动学未通过时要考虑的因素，不能据此单独判定所有失败原因。尚未选择、规划或执行新的工作姿态。

## 零位参考的边界

[官方安装教程](https://docs.openarm.dev/tutorial/setup/)将重新设零放在校准夹具流程内；[夹具校准说明](https://docs.openarm.dev/hardware/openarm-cell/calibration-workflow/)要求按图将关节固定在夹具中。当时以教程内的夹具图作为流程参考。**夹具图中的物理姿态不应直接等同于本地 URDF 的 `q=0` 图。**本轮没有执行 `set_zero`，厂家零位状态仍待确认。

原部署中的绘图和影子核验命令记录的是当时使用的环境。其历史路径已删除，保留的核查输入和数值结果可从上面的本地 JSON 打开。
