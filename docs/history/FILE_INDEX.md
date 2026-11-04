# π0.5 文件与证据索引

**2026-11-03最新π实跑：** [真实执行与停用证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/idle_feedback_native_20261103.json)、[π实拍／模型对照](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)。定位完成，π段10.379秒／41次响应／195动作＋7保持；右臂保留区域模型下界21.793mm低于22mm要求而停用，八轴已停用。45.425ms模型检查尖峰通过，接收超时和CAN错误0。对照视频155帧，原录像2,254帧、记录丢帧0。

**2026-11-03空闲反馈预取：** [调度入口](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/active_runtime.py)、[同一所有者查询](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/native_can.py)、[192项回归及原尖峰故障注入](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/idle_feedback_spike_fix_20261103.json)。复用控制空闲段取得更新实测反馈，原100ms检查和900ms策略时限保持；模拟原6包中断场景中，新状态完成8包。本轮未驱动电机。

**2026-11-03最新实际测试：** [执行与停用证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/policy_age_900ms_native_20261103.json)、[定位实拍／模型对照](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)。实际定位51.046秒、7,926个MIT包后因派发反馈年龄超100ms停用，八轴已停用；π响应0，900ms策略窗口未进入带电π阶段。757帧原录像，748帧对照解码通过。

**2026-11-03当前预测时效900ms：** [统一参数](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/policy_limits.py)、[270项检查及600／900ms对照](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/policy_age_900ms_20261103.json)。100ms执行预留保持，同轮427拍离线重放的保持拍由252变为0；本轮未启动电机。

**2026-11-02预测续期修正：** [延迟监控与调速计算](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/prediction_timing.py)、[活动预测链路](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/active_policy.py)、[参考接续](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/p1_reference.py)、[210项检查与427拍重放结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/prediction_renewal_fix_20261102.json)。接近段提前减速／平滑停等，原时效及运动参数保持；本轮没有电机运动，局部跟踪器未部署。

**2026-11-02 MIT反馈修复：** [持续接收与等待窗口](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/feedback_receive.py)、[同一所有者补查接入](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/native_can.py)、[验证证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/mit_feedback_fix_20261102.json)。FIFO99／CPU3生效，91项回归及10秒停用查询通过，435组完整回复、CAN错误0。本次未运行带电MIT运动。

**最新视频固定位置（每轮覆盖）：** [同步并排版](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[RealSense实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[MuJoCo参考姿态](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/mujoco_reference.mp4)、[完整RealSense录像](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。用户要求单独保存时再另存副本。

**2026-11-02最新实物录像：** [RealSenseπ阶段](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/realsense_aligned.mp4)、[MuJoCo参考姿态](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/mujoco_reference.mp4)、[同步并排版](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/synchronized_comparison.mp4)、[完整RealSense录像](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/realsense_full.mp4)。[录像与停用证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/video_comparison_20261102.json)，[前两轮及事务期限修正](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/motor_reproduction_20261102.json)。新AutoDL端口15432，原checkpoint和服务源码保持。实录2328帧，记录丢帧0；π片段329帧／22.055秒，三视频解码通过。77次π响应、24,032个MIT包，最后因当前MIT反馈未收齐停用，八轴已停用。录像接入111项检查通过。以下为此前记录。

**2026-10-31最新运动幅度对照：** 用户确认同期静态姿态基本匹配，主要差别为运动中模型看起来幅度较大。[同轮相机／模型前视／侧视动画](D:/Experiment/autodl-openpi-control/output/joint_pose_alignment_20261031/motion_views/camera_encoder_views.gif)、[视频](D:/Experiment/autodl-openpi-control/output/joint_pose_alignment_20261031/motion_views/camera_encoder_views.mp4)、[幅度核验与来源](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/motion_view_consistency_20261031.json)。47份原始观测、11.010秒，两种模型逐帧使用同一组编码器角度，装载差0rad；未发现回放角度倍率。原参考与实测最大差0.386°，新动画关闭循环跳回。设备访问／控制帧／推理均0，当前仍停用。以下为此前记录。

**2026-10-31 20:33最新角度对照：** [同期照片、模型前视／侧视与角度表](D:/Experiment/autodl-openpi-control/output/joint_pose_alignment_20261031/same_time_pose_comparison.png)，[软件装载及现场差异定位证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/joint_pose_alignment_20261031.json)。当前停用J1／J4为9.475°／27.791°，旧回放起点为40.818°／90.608°；151个策略拍的MuJoCo七轴装载差0rad。实物具体角差待现场指出对应关节，标定和执行参数未修改。本轮控制帧0、π请求0，八轴停用。以下为此前记录。

**2026-10-31最新：** [本轮实际运行、肩部方向与MuJoCo位姿回放证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/wrist_support_and_mujoco_20261031.json)。用户要求先用仿真对照肩部后仰／夹爪原地的表现；当前八轴停用、抓取未完成。最新运行已完成J6目标−35°的定位并接入π，47次响应、22,208个MIT包；回放10.402秒，J1−2.732°、J2−0.306°，末端前移14.865mm／下移8.606mm。184项相关检查通过，最后的发包开始间隔修正尚未带电复测。[动画](D:/Experiment/autodl-openpi-control/output/pi05_mujoco_pose_20261031/deliverable/pi_pose_replay.gif)、[视频](D:/Experiment/autodl-openpi-control/output/pi05_mujoco_pose_20261031/deliverable/pi_pose_replay.mp4)、[开始／结束对照](D:/Experiment/autodl-openpi-control/output/pi05_mujoco_pose_20261031/deliverable/pose_start_end.png)、[渲染脚本](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/render_recorded_pi_pose.py)。以下为此前记录。

**2026-10-31最新J4修正：** [任务负载配置及SDK重放证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/j4_load_fix_20261031.json)。J4请求3.5→5.0 Nm，反馈停用3.6→5.1 Nm，实际DM4340厂家额定9 Nm；其余轴、J2参数及原两秒无进展规则保持。171项检查、2,368个100ms定位／回程窗口通过，原停滞向量新SDK请求4.996767 Nm，其余七轴包字节不变。本轮控制帧0、八轴停用；实际验证等待当前AutoDL SSH握手拒绝的问题恢复。以下为此前记录。

**2026-10-31最新实际定位：** [批准后执行及J4停滞证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/approved_workpose_execution_20261031.json)。100.697秒、15,616个MIT包，第一段抬肘已完成，第二段J4在约41.495°、3.412 Nm反馈下连续无进展而停用。现场未看到碰撞或卡线；八轴停用确认、CAN错误0。定位目标未到达，π接近、接触和抬升尚未开始。等价计算优化修复首轮发包超时，模型结果差0，100项相关检查通过；原输出预算及100ms检查保持。[停用后主图](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/transport_20261031_front_view/workpose_stop_main.jpg)。以下为此前记录。

**2026-10-31，最新完整抓取进展：** [两轮实测、已完成修正与可选定位路线](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/full_pick_workpose_plan_20261031.json)。目标已明确为抓起红色塑料瓶、抬离台面并稳定保持。首轮在张开阶段停用，续轮在π接近阶段因J1无持续进展停用；现场反馈“几乎原地没动”，两轮均确认八轴停用，尚未接触／抬升。已修正可用开口复用及J4任务模型误用2.0 Nm旧常量的问题，实际J4预算保持3.5 Nm。157项离线检查通过，可选定位和回程3,542个100ms窗口通过。179.45秒定位段及Z−165mm策略台面平移尚未启用，等待用户确认是否允许执行器定位准备；默认任务保持直接π接近。以下为此前记录。

**2026-10-31当前电机实测：** [新正面视角实际运动与J2起点绑定](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/front_view_motor_20261031.json)。原始π阶段19.992秒、95响应、8,864包，正常回程，最终八轴停用、CAN错误0；现场反馈“主要原地或幅度很小”。FK末端净变化X+15.298mm／Y+37.679mm／Z+6.595mm；实际采用362行动作的平均X目标仅+0.751mm。J2局部参考中心改为本轮实测姿态，原组件行程宽度、速度、增益及预算保留，标零写入0，129项离线检查通过。两份实际事件链核验通过；运行与回程通过，旧0.25°跟踪资格标记仍使汇总`passed=false`。以下为此前记录。

**2026-10-31当前方向验证：** [新正面视角下的原始π预测](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/front_view_verification_20261031.json)。同一checkpoint、原任务文字和无附加180°映射，5次实时请求共50行：88%正X、74%正Z，5个动作块首行X均为正；平均XYZ目标增量（+14.206、+17.138、+3.225）mm。记录范围为新视角与本轮当前姿态，两份只读事件链通过，电机控制帧0，最终八轴停用。[本轮主图](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/transport_20261031_front_view/main.png)。以下为此前记录。

**2026-10-31当前：** [昨日Ry180设置完整撤销记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/ry180_removal_20261031.json)。两端四个文件恢复候选前原文，动作旋转及配置入口移除，试验任务与两份授权退役；旧任务、旋转范围和两份准备文件拒绝。126项离线检查、12例带符号增量换算通过，活动源码候选标识残留0。原工具坐标与相机配置保持，本轮电机控制帧0、新推理0。以下为历史记录。

**2026-10-30历史运动调试（2026-10-31已撤销）：** [动作侧Ry180真实运行记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/ry180_motion_debug_20261030.json)。状态与相机注册保持，任务显式旋转π动作增量。113项离线检查通过；首轮4.889秒，现场反馈“靠近了，但是动作变化有点小”。续跑16.363秒、74次真实响应、3,792包，FK末端净变化X+115.1mm／Y+65.7mm／Z+39.7mm，现场反馈“向外伸出去了，偏离，但是继续靠近”。七个臂轴均参与，J2旧±0.25°参考范围仍保留，71.3%的策略参考接近其下边界；关节分配诊断见同一证据。J1反馈−3.01978Nm超过原3.0Nm停用值而结束。两轮夹爪保持开口，最终八轴停用，CAN错误0，四份事件链核验通过。抓取尚未完成。当前状态以[进展记录顶部](D:/Experiment/autodl-openpi-control/docs/pi05/NEXT_STEPS.md)为准；以下为此前记录。

**2026-10-30当前试验：** [Ry180修复候选](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/ry180_candidate_trial_20261030.json)。原基座位置和零位保持，统一旋转状态／动作后，265份姿态均被表示为工具朝上；代表姿态台面相对高度由103.8mm变为1244.2mm。候选未安装，原活动配置保留，电机／新推理0，抓取未完成。

**2026-10-30当前方向检查：** [180°坐标核对](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/frame_half_turn_audit_20261030.json)。265份状态、937个策略目标及正负轴检查未发现输出换算额外180°翻转；世界旋转为I，工具180°旋转单独核对。世界轴物理注册仍采用平行轴假设，尚无独立旋转拟合。本轮配置／推理／电机均未改动。

**2026-10-30当前：** [任务跟随窗口及参考误差停机删除记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/task_reference_window_removal_20261030.json)。任务规划相对实测窗口已设为`None`，任务下发的0.75°与J2的0.005 rad参考误差拒绝已删除；111项离线检查通过，本轮电机控制帧0。实测扭矩、关节范围、原J2组件执行范围、下发速度、无进展和时效保护保留。方向问题仍按上一轮现场反馈记录，抓取未完成。

**2026-10-30最新：** [阈值修正、真实续跑及方向核对](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/threshold_corrections_grasp_20261030.json)。任务模型预算比例100%、历史残差诊断、0.75°参考跟随窗口、固定关节刹停边界、MIT本批回复等待和补偿命令限位已接入；109项离线检查、203个旧向量字节重放通过。6轮真实续跑均在接近阶段停止、八轴停用，夹爪未闭合；最后100行预测95%负X、88%负Z，现场反馈“主要向下或远离瓶子”。10次无电机坐标／描述对照保留在Ubuntu v7目录，原坐标映射与任务文字保留，抓取未完成。逐轮原因和原始目录见证据，当前状态以[进展记录顶部](D:/Experiment/autodl-openpi-control/docs/pi05/NEXT_STEPS.md)为准。

**2026-10-30 14:50，最新抓取运行：** [本轮真实执行与负载触发证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/red_plastic_bottle_attempt_20261030.json)。π执行10.043秒、38响应、2,816个控制包，J3实际范围5.530°；J1模型加历史残差2.562609 Nm超过2.550000 Nm储备阈值而停用，最终八轴均停用。夹爪未闭合，抓取未完成。原始运行目录为Ubuntu的`pi_left_continuous_policy/runs/red_plastic_bottle_20261030_v1`。[接入的抓取流程](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/grasp_task.py)复用已有支持式接触组件；[相关检查](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/test_grasp_task.py)包含实际SDK输出预算、无进展保护与先释放后回程。

**2026-10-30：旧微动配置及前期文件已整理。** 任务入口删除额外0.25°/秒限速、0.1°／0.05°误差暂停调度和旧微动命令；参考采用既有下发上限，六个非J2轴1°/秒，J2组件0.25°/秒。独立9秒测试配置已删除，65项离线检查通过。58个旧源码传输包集中移至`retired_source_packages_20261030`保留，59个字节码缓存及13个空缓存目录已清理。[完整清单](D:/Experiment/autodl-openpi-control/docs/pi05/CLEANUP_20261030.json)。下方为历史记录。

**本轮电机测试已完成（2026-10-29 23:56，北京时间）。** 9秒实时π、43次真实响应、4,984包独立审计通过；最大臂轴跟踪误差0.139802°。28个控制向量的场景距离阈值不足保留为诊断，正常回位，23:56:27确认八轴停用，CAN错误0，夹爪保持开口。[精简结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/scene_distance_motor_test_20261029.json)；完整记录在Ubuntu现有工作目录的`runs/scene_distance_motor_test_20261029_v1`。以下职责修正段为本轮运行前完成的软件工作。

**2026-10-29职责修正：场景距离诊断与π视觉策略分开。** 场景模型只在执行器侧估计桌面、立柱及瓶子距离，checkpoint接收双RGB、机器人状态和任务文字。任务范围绑定`scene_distance_role=diagnostic_only`，外部场景距离和阈值差额保留为诊断记录；自碰、右臂保留区及原关节、负载、输出和时序检查继续执行。场景补量／外参精化不再作为π视觉接入前置。63项相关离线测试通过，本次未启动真实电机。当前实现：[距离检查](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/runtime_model_guard.py)、[任务范围](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/task_configuration.py)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/audit_active_runtime.py)、[相关测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/test_task_configuration.py)。以下为历史进度。

**当前第29步（2026-10-29）：已从当前姿态直接执行，现场反馈“没看到，原地颤抖”。** 约47.5秒真实策略、232响应、8,720控制包；桌面余量检查触发停用，八轴已确认关闭，回位未完成。最大臂轴跟踪误差0.148°；有效策略中91.4%要求X负向、86.2%要求Z负向，末端名义FK主要后退约30mm。固定工作姿态不再作为必做前置，控制程序与输出没有修改。下一项复用本轮记录核对checkpoint与真机观测／状态／动作约定，以及任务速度调度。见[本轮结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DIRECT_BOTTLE_TASK_RESULT_20261029.md)。

**当前第28步（2026-10-29）：瓶子观测与场景已接入通用任务入口。** 新视角可同时看到红盖瓶和夹爪；3次真实π响应、30行动作、3项新增用例及当前起点模型检查通过。木台／瓶子场景数据与33份运行源码已绑定，本轮电机控制帧0，最后查询八轴停用。当前TCP高107.8mm、台面高165mm，下一项为台面上方的工作姿态准备与策略接近。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/BOTTLE_SCENE_INPUT_RESULT_20261029.md)和[本步状态](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_28_bottle_scene_20261029.json)。

**当前第27步（2026-10-29）：通用任务入口软件与假设备整合通过。** 任务配置已接入同一观测、π缓冲、连续参考和CAN执行器；六个非J2轴参考范围读取注册模型，J2沿用组件操作范围。原6秒／±0.5°入口归入调试配置。10项新用例、6项受影响时序用例、9秒正常任务和输入中断回程通过；正常流程39次模拟响应、168行动作、6,168包，输入中断流程复核2,480包。当前瓶子配置为接近阶段、夹爪保持开口。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/TASK_ENTRY_RESULT_20261029.md)、[任务文件](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/task_bottle.json)和[本步记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_27_task_entry_20261029.json)。

**当前工作：把微动作验收入口改为可复用的任务执行入口，推进红盖空瓶任务。** 代码中的6秒、非J2轴±0.5°及J2原位附近范围来自早期调试；第26步15秒／±2°属于试验草案。它们归入调试配置，后续任务配置只管理任务描述、实际场景和结束行为。通用执行器统一管理动作映射、连续跟踪、速度、夹爪及故障处理。50mm探索扩张的离线结果保留为实验记录，撤回将该假设作为全部部署前置条件的安排。入口拆分已于第27步完成。

接续顺序见[当前待办](D:/Experiment/autodl-openpi-control/docs/pi05/NEXT_STEPS.md)，职责与复用范围见[执行层说明](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/README.md)。

以下为历史进度记录。

**当前第26步（2026-10-29）：已完成任务级离线规划、场景更新和独立审计。** 复用第25步24个动作块、117个策略周期，计算4组候选及完整回程；6项新增测试通过，1,624个未来窗口的连续性、关节边界和回程核验完成。按编码器计算的上轮末端名义FK最大位移为0.278mm，参考值为2.642mm。更新165mm台高及瓶位不确定区域后，4条候选均被原碰撞检查拒绝。下一轮15秒、±2°、0.25°/秒、固定夹爪、总60秒草案已形成，待场景对齐和任务合同接入。见[任务级报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/TASK_SCALE_REVIEW_20261029.md)及[本步记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_26_task_scale_20261029.json)。

接续顺序以[当前待办](D:/Experiment/autodl-openpi-control/docs/pi05/NEXT_STEPS.md)顶部为准；下方保留历史。

**当前第25步（2026-10-29）已结束：数值与独立审计通过，现场仍看不到明显动作。** 24份观测/24次真实π响应、91个有效拍（上轮19）、3,328个MIT包；J5同向变化约0.219°，最大臂部跟踪误差0.149°满足原0.25°，已回位并确认八轴停用。RTT平均203ms、观测到响应平均289ms。用户反馈“动作太小了，看不到”，因此不记为可见任务运动/抓瓶完成，现场完整资格也未确认。许可已消费，不自动重试。见[本轮结果与明确边界](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/SUPPLY_SCALE_HARDWARE_RESULT_20261029.md)和[范围/现场反馈记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_25_supply_scale_hardware_20261029.json)。

**下一项：任务级范围规划。** 复用本轮已存观测/动作，离线核对原始策略位移、任务参考包络/速度/窗口及负载、碰撞、启动与回程，形成可审阅方案后才扩大真机范围；不再重复同范围6秒、启动/J2/夹爪组件或标定测量。以下各步为保留历史，不作为当前待办。

**当前第24步：按需观测、无损减载和局部保持补偿已完成软件验证。** [实现/接续报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/SUPPLY_SCALE_FIX_20261029.md)、[44项相关检查](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/supply_scale_20261029/tests.log)、[压缩像素/字节一致性](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/supply_scale_20261029/payload_codec.json)、[原时钟候选](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/supply_scale_20261029/hold_replay.json)、[完整假联调](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/supply_scale_20261029/fake_lifecycle.json)、[状态/哈希](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_24_supply_scale_20261029.json)。新脚本为`benchmark_saved_payload_20261029.py`、`replay_supply_scale_20261029.py`、`test_supply_scale.py`。本步无新真实I/O，历史实机“几乎没动”保留。

**当前第23步：启动修复真机通过，整体跟随仍失败。** [本轮结果/待办](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/STARTUP_EPOCH_HARDWARE_RESULT_20261029.md)、[原运行](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/startup_epoch_hardware_20261029/hardware.json)、[位移/源龄/3,136包独立核对](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/startup_epoch_hardware_20261029/analysis.json)、[状态与哈希](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_23_startup_epoch_hardware_20261029.json)。只读分析入口`analyze_startup_epoch_hardware_20261029.py`；完整原事件/图像留在Ubuntu当次运行，不重复采集。下一项只处理有效动作供给和可执行位移，不再回头改启动或标定。

**当前第22步：启动旧帧交接软件修复完成。** [修复说明/接续点](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/STARTUP_FEEDBACK_EPOCH_FIX_20261029.md)、[22项检查](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/startup_epoch_fix_20261029/tests.log)、[对照结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/startup_epoch_fix_20261029/verification.json)、[本步哈希](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_22_startup_feedback_epoch_20261029.json)。实现仅改`native_can.py`，专项入口`test_startup_feedback_epoch.py`，对照入口`verify_startup_epoch_fix_20261029.py`；冻结解析器、所有者和看门狗未改。本步无真实硬件/模型I/O，真机仍待独立复验。

**当前第21步已结束：** [本轮使能前失败/接续点](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CONTINUOUS_FIX_HARDWARE_RESULT_20261029.md)、[原方案](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CONTINUOUS_FIX_HARDWARE_REVIEW_20261029.md)、[只读故障分析](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/continuous_fix_hardware_20261029/failure_analysis.json)、[独立八轴停用确认](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/continuous_fix_hardware_20261029/post_readonly.json)。使能/MIT均0，原100ms保护保留，未自动重试；下一项仅修使能前旧帧过滤。以下第20步为已完成的软件修复，不能据此认为第21步真机跟随通过。

**当前第20步（2026-10-29）：连续执行层修复和离线核验完成。** [修复报告/接续点](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CONTINUOUS_EXECUTION_FIX_20261029.md)、[范围与哈希](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_20_continuous_execution_fix_20261029.json)、[最终重放](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/continuous_fix_20261029/final_replay.json)、[独立解码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/continuous_fix_20261029/replay_audit.json)、[完整假运行](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/continuous_fix_20261029/lifecycle.json)、[48项最终回归](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/continuous_fix_20261029/final_regression.log)。源码注释与修复专项位于 `fresh_buffer.py`、`continuous_support.py`、`motion_evidence.py`、`test_continuous_execution_fix.py`；原28份执行源码已封存，历史实机失败不改写。真机跟随尚待核验，本步无硬件控制。

**当前第19步（2026-10-29）：本轮真实π/真实CAN已运行，但运动效果未通过。** [最终结果与下一项](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DIRECT_POLICY_RESULT_20261029.md)、[原运行](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/direct_policy_hardware_20261029.json)、[独立失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/direct_policy_hardware_audit_failed_20261029.json)、[几乎不动的逐层定位](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/direct_policy_motion_analysis_20261029.json)。源`analyze_direct_policy_motion_20261029.py`只读本轮记录；下一步不重做相机标定、单轴或同类6秒证明。

**当前第18步（2026-10-29）：基座固定参照、当前视角验证与策略必要项复核。** 入口：[本步报告/直接测试边界](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/BASE_REFERENCE_AND_POLICY_READINESS_20261029.md)、[未发布候选](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/base_reference_nominal_NOT_RELEASED_20261029.json)、[独立验证](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/base_reference_validation_20261029.json)、[当前姿态直接运行准备](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/direct_policy_preparation_20261029.json)。不再把D436精度或额外“能力评估”列为有界π电机测试的强制前置；任务接触/大范围依然未完成。下文均保留为历史。

**当前第17步（2026-10-29）：精化分析与三帧近距棋盘独立核对已完成。** 完整相机→左臂外参仍未通过；下一项只做已知基座固定参照和当前视角验证，不重复近距持板、旧组件或相同候选优化。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/REGISTRATION_REFINEMENT_REVIEW_20261029.md)、[近距分析](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/reference_near_analysis_20261029.json)、[留出独立核验](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/reference_near_audit_20261029.json)、[24交点画面](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/reference_near_corners_20261029.png)、[未采用候选审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/registration_refinement_audit_20261029.json)。棋盘检测入口为`charuco_reference_detection.py`；独立核验入口为`audit_near_reference_20261029.py`，均只读保存数据。下方第16步为保留历史。

**当前第16步（2026-10-28）：名义相机→左臂变换已建立，独立精度尚未通过。** 最终视角四个底板角真实可见，A/B/C求解、D留出误差4.135mm；图像求姿态重投影0.132–0.173px。三帧臂部核对及精确视觉三角网格中，腕部95分位仍约13.2mm，超过本次10mm诊断标准；29项CPU测试/独立审计通过不等于标定合格。候选明确`validated=false`，未装入活动控制器。最终286份查询确认八轴停用、控制/π0，原27份控制源未改。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CAMERA_REGISTRATION_REVIEW_20261028.md)和[范围记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_16_camera_registration_20261028.json)。下一项只复用保存数据精化和误差界验证；不重复电机验收、不要求水瓶XYZ。当前相机已改变，旧视角记录均保留为历史，不能混用外参。

本步主要文件：[坐标注册报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CAMERA_REGISTRATION_REVIEW_20261028.md)、[未发布的名义矩阵](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/registration_nominal_NOT_RELEASED_20261028.json)、[最终审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/registration_final_audit_20261028.json)、[真实四角画面](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/registration_final_actual_corners_20261028.png)。

代码接续只从`register_final_baseplate.py`、`camera_registration.py`、`audit_final_baseplate_registration.py`和`audit_visual_surface_difference.py`查看；`inspect_*`/`diagnose_*`及旧输出保留为探索记录，不是执行入口。参考[固定包README](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/README.md)。

更新日期：2026-10-28，北京时间。历史文件保留原位置，通过此索引组织，不做批量搬迁、重命名或清理。

## 当前入口

| 文件 | 用途 |
|---|---|
| [开始阅读](D:/Experiment/autodl-openpi-control/PI05_START_HERE.md) | 当前目标、进度边界与接续顺序 |
| [待办清单](D:/Experiment/autodl-openpi-control/docs/pi05/NEXT_STEPS.md) | 按优先级排列的工作、验收条件、现场参数和环境入口 |
| [深度环境本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DEPTH_ENVIRONMENT_REVIEW_20261028.md) | 当前最新：D436真实RGB-D/相机坐标环境与拒绝适配完成；缺外参，自动避碰未放行 |
| [第15步范围记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_15_p2b_depth_input_20261028.json) | 已完成P2b.3a/b；P2b.3整体未完成，下一项相机→机械臂注册，无水瓶XYZ请求 |
| [D436厂家能力/内参](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_device_20261028.json) | 实际USB2.1/固件/640×480配置、深度比例和独立SDK哈希 |
| [最终原生RGB-D采集](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_rgbd_capture_native_20261028.json) | 5秒55组、三份原生几何/纹理分离快照，原时戳保留，无CAN/推理/动作 |
| [相机坐标环境分析](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_environment_20261028.json) | 候选表面/1cm占据体素，未知区域不当空闲；三份缺外参拒绝 |
| [深度最终独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_audit_native_20261028.json) | 3,000点SDK反投影/全部Z值/体素核对通过，仅数值一致性，不是实物精度或碰撞资格 |
| [深度12项最终测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/depth_environment_tests_final_20261028.log) | 几何、缺外参、部分可观测性、视角/帧、时效、未知空间和碰撞拒绝 |
| [深度采集后停用状态](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_post_state_20261028.json) | 23份八轴停用反馈、CAN健康、控制0，非新电机验收 |
| [P2b纯视觉输入报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P2B_VISUAL_INPUT_REVIEW_20261028.md) | 当前最新：取消手填瓶位、调整视角后的3次真实π和只读审计；下一项自动视觉/深度环境约束 |
| [P2b本步完成](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_14_p2b_visual_input_20261028.json) | 纯视觉输入接入完成、未执行动作/抓取，人工瓶位追问撤下 |
| [P2b调整后策略原记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_visual_adjusted_policy_20261028.json) | 实际提示、三份完整10×7回执、30行统计；符号分布不作识别成败判据 |
| [P2b调整后只读流水线](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_visual_adjusted_pipeline_20261028.json) | 103份八轴停用反馈、模式/状态查询832帧、真实控制0 |
| [P2b调整后独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_visual_adjusted_audit_20261028.json) | 无给定瓶位、原始源/时戳/generation0、30行核销/15消费、4图逐像素通过 |
| [P2任务进展分析报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P2_TASK_PROGRESS_REVIEW_20261028.md) | 本次新增离线结论、模型实际画面、方向/时效/工作区和夹爪语义；下一项P2b目标确认及任务包络 |
| [P2本步完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_13_p2_progress_analysis_20261028.json) | 离线分析完成，真实执行0；目标可见性确认待答，无新任务执行/接触授权 |
| [P2最终分析摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2_task_progress_final_20261028.json) | 78缓冲行/37有效参考、33方向背离旧名义瓶子；21.97mm参考盒解析位移上界，原239项输入绑定 |
| [P2独立核验](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2_task_progress_audit_20261028.json) | 独立方向/URDF上界、1,152盒内FK、6图逐像素，零硬件访问，不授予新实体资格 |
| [P2逐拍诊断](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2_task_progress_trace_20261028.jsonl) | 117拍原始策略、参考/实测FK、暂停、有效方向及单拍数学比较，不是反事实物理轨迹 |
| [P1c具体真机方案](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/HARDWARE_ACCEPTANCE_REVIEW_20261028.md) | 活动owner实时观测、异步真实π、滚动缓冲及最多6秒非接触资格验收；当前接续版本在文首 |
| [P1c本次最终报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1C_RESULT_20261028.md) | v11空载非接触有界真机资格通过；实际链条、误差、分段时间、范围及下一步 |
| [P1c有界完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_12_p1c_qualified_20261028.json) | 真实通过+独立审计+现场正常；原0.25°、回位及八轴停用通过，原记录不改写 |
| [P1c本轮真实摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_governor_hardware_20261028.json) | 105观测/24真实响应、78行消费、3,280包、最大臂轴误差0.126104°；夹爪保持打开 |
| [P1c本轮独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_governor_hardware_audit_20261028.json) | 240行核销、J3/J5实测同向、原源状态与逐包预算/限速/时序/模型审计通过；无硬件访问 |
| [P1c最终v11准备](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_preparation_v11_20261028.json) | 误差参考调度、原0.25°资格及预算/保护；绑定本次已执行范围，不能复用为新许可 |
| [P1c调度199项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_governor_tests_20261028.log) | 0.10°/0.05°迟滞、连续制动和原受影响回归；真机前完成，不重做 |
| [P1c调度完整软件审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_governor_software_audit_20261028.json) | 24模拟响应/240行/3,352包，软件归属与界限验证，不代替上方真实证据 |
| [P1c降速后旧运行](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_slow_complete_tracking_shortfall_20261028.json) | 旧v8完整回位/停用，但原0.25°跟踪失败，保留失败事实 |
| [P1c历史v9准备](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_preparation_v9_20261028.json) | 更严格内部转向点约束；仍按0.25°，后续v11已加入误差调度并实际通过 |
| [P1c边界194项](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_boundary_tests_20261028.log) | 包含原反向边界数值及密集独立采样数学检查、全部受影响回归 |
| [P1c原失败重放](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_boundary_original_replay_20261028.json) | 76拍逐拍差0；有效旧反馈复现原错，过期候选单独标识 |
| [P1c修正候选重放](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_boundary_fixed_replay_20261028.json) | 原失败段通过及未来100ms模型证明；明确离线候选、不改写真实失败 |
| [P1c边界版本独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_boundary_software_audit_20261028.json) | 3,280包、240行核销、83消费、周期最大27.14ms，实际资格仍待验收 |
| [P1c真实策略子链摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_real_subchain_20261028.json) | v5真实24响应、73行消费及八轴停用；整体回位稳定失败保留 |
| [P1c真实子链独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_real_subchain_audit_20261028.json) | 240行完整、3,192包、原源身份/量化预算/限速/时序通过；整体资格false |
| [回位有限等待165项](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_settle_tests_20261028.log) | J4末段跳动、固定截止、原误差/稳定门槛和全部运行回归 |
| [历史v8等待修正审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_settle_software_audit_20261028.json) | 3,272假设备包、24模拟响应；仅历史软件证据，最终真实结论以上方v11为准 |
| [P1c当前起点v7](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_preparation_v7_20261028.json) | 起点变化后重新绑定；程序及163项证据复用，容差未放宽 |
| [P1c当前起点独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_new_start_audit_20261028.json) | 3,256包、完整未来曲线和负载/回程通过，实际资格待后续 |
| [P1c起点拒绝原记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_start_changed_rejection_20261028.json) | v3在使能前拒绝，控制/使能0，八轴停用 |
| [P1c切换修正163项](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_tests_v8_20261028.log) | 线程预停放、READY无分配激活、停用镜像有限接收及原保护回归 |
| [P1c修正后独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_software_audit_v3_20261028.json) | 准备v6/软件运行v8，240行核销、3,240包，真实资格另计 |
| [P1c实际失败审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_failure_audit_20261028.json) | 保留v2门控失败和旧停用未确认；独立1,272包与后续停用证据核对通过，硬件资格false |
| [P1c故障后独立查询](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_post_fault_readonly_20261028.json) | 22份真实内核反馈、八轴停用、CAN健康；只读无运动 |
| [P1c最终软件摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_software_final_20261028.json) | 159项通过、修正首次使能前缓存交接，完整模拟启动/策略/回程通过 |
| [P1c最终软件独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_software_audit_final_20261028.json) | 240行核销、84行消费、3,256包；冻结准备v5和软件运行v6 |
| [P1c真实停用准备](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_disabled_setup_20261028.json) | 双相机帧、真实模型元数据、新内核反馈交接通过；344纯查询，控制/使能/停用0 |
| [P1c首次使能前失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_pre_enable_failed_20261028.json) | 旧缓存166ms触发门控，未发控制或使能；保留原失败，不能称真机运动失败或通过 |
| [P1c首次软件审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_software_audit_20261028.json) | 首次157项软件通过版本：24响应/240行、3,224包，真机资格另计；源快照以对应准备文件为准 |
| [P1c活动接线源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/active_policy.py) | 唯一owner邮箱、后台图像/网络、单槽不可变交接；仅控制线程推进RollingShadow |
| [P1b当前控制器与规划报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1B_REVIEW_20261028.md) | 实际Bridge/J2/持续夹爪/SDK限速、最后实录姿态启动承载与回程的软件集成；下一项P1c，物理资格未通过 |
| [P1b完成与剩余工作](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_11_p1b_final_20261028.json) | 124项测试、两种时钟完整假运行、5,360包独立审计；原预算保留、新scope/plan身份及真实边界 |
| [P1b运行范围](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_scope_20261028.json) | 最终参考0.5°/秒、SDK1°/秒、J2不变、参考±0.5°及额外2mm模型余量；不是硬件授权 |
| [P1b独立运行计划](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_runtime_plan_20261028.json) | 新内容哈希、原base来源与组件profile，不携带旧Mission/35°初始化路线；旧授权不能覆盖 |
| [P1b两份假设备摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_runtime_20261028.json) | 逻辑/真实墙钟分别341/329组；前8秒由夹具保持，之后非零重力准静态反馈，不是物理启动资格 |
| [P1b独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_independent_audit_20261028.json) | 2,036条事件链、原字节预算/所有点对wire限速、新源身份/时效/新计划与参考连续性 |
| [P1b 124项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_tests_20261028.log) | 20项本步与104项受影响回归；包含规划延迟、世代前置拒绝、量化和解析回程 |
| [P1b 0.75°/秒拒绝](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_rejected_075_20261028.json) | 未满足额外2mm桌面余量，保持失败；最终用0.5°/秒，没有放宽保护 |
| [P1b初轮耗时诊断](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_initial_timing_20261028.json) | 多关节不同刹停时间的证明峰值102ms，后改为固定4窗口并保留全区间覆盖 |
| [P1b初轮量化测试失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_initial_tests_failed_20261028.log) | 错将SDK量化格内部点与原始浮点数精确相等；修正测试后通过，未改控制阈值 |
| [P1a当前检查报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1_REVIEW_20261028.md) | 六组连续轨迹/负载/碰撞模型结果；3°/秒被排除、1°/秒为离线适配候选，真机资格未通过 |
| [P1a完成与剩余工作](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_10_p1_offline_final_20261028.json) | 54项测试、13,384包审计和输入/源码绑定；接续P1b实际控制器/当前姿态启动回程 |
| [P1a六组原始摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_review_20261028.json) | 原停用反馈/理想跟随各0.25/1/3°每秒，完整几何下界、负载/历史残差敏感性与wire兼容判据 |
| [P1a独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_independent_audit_20261028.json) | 24项输入/资产、精确模型及源码快照；字节/连续性差0、覆盖空档0，没有硬件访问 |
| [P1a 54项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_tests_20261028.log) | 15项参考/夹爪数学、4项几何动力学及35项受影响回归；不是电机试验 |
| [P1a首轮分析失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_initial_review_failed_20261028.json) | 初始错误假设夹爪全为打开；已更正为原14开/7合，旧结果保留 |
| [P1a首轮新增测试失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_initial_tests_failed_20261028.log) | 数学内部转向边界和测试扰动合法域问题，修正后54项通过；未触发真机重试 |
| [连续策略接口报告](D:/Experiment/autodl-openpi-control/pi_left_native_policy_audit_20261027/RESULT.md) | 最新架构纠偏与已有预测回放结论 |
| [本次架构核对状态](D:/Experiment/autodl-openpi-control/pi_left_native_policy_audit_20261027/STATE.json) | 记录粗到位授权已收到、候选未启动、连续原生执行未完成 |
| [P0.2 当前软件完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_02_final.json) | 观测/异步客户端→缓冲软件接口完成；现场新观测在线联调与电机执行仍未验收 |
| [P0.3 当前软件完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_03_final.json) | 原生末端增量→连续参考软件完成；19 项本步测试、848 步历史反馈回放及独立审计通过，不是真实跟随资格 |
| [P0.4a 离线控制完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_04_offline_final.json) | 23 项测试、848 组编码向量与 6,784 包独立解码通过；真实发送0帧，运行层/在线未完成 |
| [P0.5 持续夹爪完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_05_final.json) | 41项测试、848组/6,784包审计；12行打开只建1个事务，接触/新真机开合未验收 |
| [P0.5 持续夹爪源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/persistent_gripper.py) | 相同意图不重启/续期，零动作与反向先制动，物体接触独立拒绝；纯计算 |
| [P0.6 最终贯通记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_06_linked_final.json) | 32项测试；50行原值、消费/抑制/丢弃与3,461条来源事件，实际发送0、实际到位未知 |
| [P0.6 中文报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_REPORT.md) | 5批预测的逐批去向；12行原生编码、3行抑制后制动、35行未消费 |
| [P0.6 50行动作索引](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_action_index.jsonl) | 原始值、原生单位、来源/丢弃时刻、编码与持久夹爪索引，不等于执行成功 |
| [P0.6 查询样例](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_action_358_3.json) | 358/3被抑制行的完整直接父链，保留制动参考与旧反馈的区别 |
| [P0.4b.1 离线生命周期](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_offline_verified_20261028.json) | 78项测试、291组假发送和2,328包独立审计；实际CAN未接入，P0.4b整体未完成 |
| [运行层唯一所有者源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/runtime_owner.py) | 假设备生命周期及b.2真实适配；只读权限不能启动，没有带电CLI |
| [P0.4b.1 Ubuntu测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_tests_verified_20261028.log) | 37项新运行层测试及41项受修改影响的计算链回归 |
| [P0.4b.1 Windows服务测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_windows_services_fixed_20261028.log) | 修正断链异常后9项通过；原失败日志保留 |
| [P0.4b.2 完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_08_p0_4b2_final_20261028.json) | 103项测试、9,112包字节一致及真实只读预检；含独立日志/源码/帧计数复核，实际带电资格仍待P1 |
| [P0.4b.2 真实只读结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_readonly_20261028.json) | 134份反馈，最大发布年龄8.38ms，八轴MIT/停用、总线健康；1,080查询帧、控制帧0，当前不同于冻结起点 |
| [P0.4b.2 原始反馈日志](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_readonly_events_20261028.jsonl) | 134条哈希链，八轴内核源时间戳/反馈与未知到位事实，未改写为运动结果 |
| [P0.4b.2 软件测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_tests_20261028.log) | 25项适配/帧策略及78项受影响组件回归；禁止真实硬件I/O |
| [真实CAN适配源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/native_can.py) | 只读/live权限、同一SDK/反馈所有者、逐包字节一致与部分提交审计 |
| [只读预检源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/can_preflight.py) | 官方模式/状态查询、帧白名单、内核时间戳和有界记录；不使能/停用 |
| [独立后备停用源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/native_watchdog.py) | 撤销发送资格后仅可发can1八轴停用帧；真实后备停用本步未触发/验收 |
| [b.2首次初始化失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_readonly_initial_error_20261028.json) | Python缺失SocketCAN常量，查询0；修正后保留原失败 |
| [b.2模式副本失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_readonly_mode_error_20261028.json) | 8条回复已收到，SDK旧副本未更新；旧can_opened字段有误，完整记录附更正说明 |
| [P0.4c最终完成](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_09_p0_4c_final_20261028.json) | 原配置恢复后5/5真实双相机/状态响应，21行消费/29行丢弃、50行完整记账；独立审计通过，控制帧0 |
| [P0.4c最终真实摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_live_final_20261028.json) | 33份观测、131份查询反馈，正确10步checkpoint和全部清理结果；八轴停用 |
| [P0.4c独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_independent_audit_20261028.json) | 源身份/哈希/原时间和缓冲事件精确重放；往返均206ms、观测至响应均291ms |
| [P0.4c终止边界24项回归](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_terminal_tests_20261028.log) | 修正旧active过期但新pending未消费时提前退出；含2项新边界测试 |
| [P0.4c首轮尾块审计失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_terminal_initial_audit_failed_20261028.json) | v2最后10行留在pending；原运行/失败未覆盖，最终以v3为准 |
| [P0.4c原始在线事件](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_live_ingress_20261028.jsonl) | 5份完整真实回执、动作原值、准入、tick和显式末尾状态；没有运动 |
| [P0.4c先前故障断点](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_09_p0_4c_progress_v2_20261028.json) | 61项通过但当时腕部0帧；历史记录，当前已恢复并完成 |
| [P0.4c初期进度快照](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_09_p0_4c_progress_20261028.json) | 当时60项通过、模型未恢复；保留原断点，不作为当前端点状态 |
| [P0.4c测试日志](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_tests_20261028.log) | 13项本步生命周期与47项相关回归，禁止真实硬件I/O |
| [P0.4c采集失败原始摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_capture_failed_20261028.json) | 腕部0帧、35份八轴停用反馈后CAN错误帧退出；控制帧0，不能当作在线成功 |
| [P0.4c查询原始日志](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_capture_owner_events_20261028.jsonl) | 35条反馈哈希链独立核对通过，保留故障前实测状态 |
| [P0.4c VMware USB日志片段](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_vmware_usb_excerpt_20261028.log) | 09:59设备消失和EHCI拓扑，疑因排查证据；不是根因已确定 |
| [P0.4c查询发布者](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/readonly_publisher.py) | 独立进程、固定只读能力、源时间与原子文件、启动前驱动状态检查 |
| [P0.4c唯一编排](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/native_camera_shadow.py) | 同会话查询/相机/异步模型缓冲、故障清理；capture-only明确不算模型验证 |
| [P0.4c最新61项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_tests_error_capture_20261028.log) | 新增CAN原始错误帧保留；错误保护与时效门槛不变 |
| [P0.4c模型启动绑定](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_model_startup_20261028.json) | 新screen运行目录、原模型/源码/归一化哈希；不覆盖旧服务输出 |
| [P0.4c模型传输握手](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_transport_20261028.json) | Ubuntu回环18901收到原checkpoint/10步元数据；握手不是图像推理延迟 |
| [P0.4c CAN恢复诊断](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_can_recovered_20261028.json) | 半秒22份新鲜停用反馈通过；未做运动或放宽保护 |
| [P0.4c正式联调失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_live_failed_20261028.json) | 腕部0帧、推理请求0；46份八轴停用反馈后超时停止，未自动重试 |
| [P0.4c单独腕部失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_wrist_isolated_failed_20261028.json) | 没有主相机/CAN的OpenCV采集仍失败，不能只归为并发问题 |
| [P0.4c GStreamer失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_wrist_gstreamer_failed_20261028.json) | 独立后端同档位也失败，0帧；没有CAN或模型调用 |
| [USB恢复历史候选](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/USB_RECOVERY_REVIEW_20261028.md) | 用户不关闭Ubuntu，候选未执行；原配置随后恢复，不作为当前待办 |
| [AutoDL 最新停机记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/autodl_shutdown_20261027.json) | 模型停止、GPU进程清空、官方关机命令成功及SSH断开；P0.4在线联调时才需重新开机 |

## 最新软件与动作契约

| 文件 | 用途与边界 |
|---|---|
| [连续执行固定入口说明](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/README.md) | P0.1/P0.2 软件入口、生产者、异步客户端与缓冲说明；不支持电机执行 |
| [唯一新入口](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/main.py) | 后续功能在此逐步增加，不再复制整套逐点瓶子程序 |
| [P1b运行范围绑定](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/runtime_scope.py) | 起点、原预算、参考/wire速度、空间包络及新plan/scope内容哈希 |
| [P1b编码前模型门控](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/runtime_model_guard.py) | 每步未来100ms多项式、固定4窗口扫掠/参考制动证明、名义动力学拒绝门槛；不证明物理制动 |
| [P1b向前参考与回程](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/scoped_references.py) | 活动世代/实际采样回调、解析制动和返回本次起点，不重新锚定到测量 |
| [P1b离线验收入口](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/verify_scoped_runtime.py) | 同一实际计算路径在FakeLeftDevice中按两种时钟验证，禁止硬件I/O |
| [P1b独立审计源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/audit_scoped_runtime.py) | 不重编码、不下发；独立解码所有字节、点对限速、源世代、实际时钟及计划绑定 |
| [P1a向前参考候选](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/p1_reference.py) | 100ms覆盖、从旧曲线当前点接续、原源时间；夹爪仅为空载运动学分析，不绕过live世代准入 |
| [P1a模型检查](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/p1_review.py) | 既有实录、网格扫掠/原保护包络/参考制动、名义逆动力学、理想支持编码；未接实际控制器 |
| [P1a独立审计源码](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/audit_p1.py) | 只读原始输出，独立积分/解码/哈希；不调用SDK硬件构造器 |
| [冻结基线清单](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/baseline_manifest.json) | 89 个通过计划源码，加计划及证据等共 95 项哈希；不是额外运动授权 |
| [P0.1 核对结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/verification_20261027.json) | Ubuntu 实际核对通过；没有访问 CAN 或读取当前电机 |
| [P0.1 故障测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/tests_20261027.log) | 7 项通过，覆盖漂移、证据替换、遗漏、越界与误启动等 |
| [观测快照生产者](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/observations.py) | 绑定图像/状态、最早源时间、会话/世代与不可变 NPZ |
| [真实双相机/所有者桥接](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/camera_source.py) | 复用 RGBStream，只读唯一所有者反馈文件；不另开 CAN；真机在线联调未执行 |
| [响应接入口](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/ingress.py) | 只接收已登记观测的完整动作块，拒绝错配、重复、过期和载荷修改 |
| [异步工作进程](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/async_worker.py) | 复用冻结 policy_worker，后台读取网络，不阻塞缓冲循环 |
| [P0.2 最终测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_tests_20261027.log) | 22 项通过，使用内存图像及进程夹具，无电机 |
| [P0.2 真实记录回放](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_replay_summary.json) | 5 次原观测/响应、50 行，4 个包入软件缓冲、1 个过期包拒绝；无运动准入 |
| [P0.2 冻结客户端协议结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_protocol_result.json) | 真客户端连接本地模拟服务 3/3 通过，零真实模型调用；不是 AutoDL 在线验收 |
| [P0.3 连续参考生成器](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/cartesian_reference.py) | 原生坐标变换、有界微分 IK、持续参考与制动；无 SDK/CAN |
| [P0.3 参考回放总结](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_3_reference_summary.json) | 848 步、最大反馈年龄 76.42ms；15 行均受保守约束，目标残差保留 |
| [P0.3 策略行参考样本](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_3_policy_reference_samples.json) | 15 行的完整目标、参考、限幅和残差数据；没有实际执行这些新参考 |
| [P0.4a 因果时钟](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/control_clock.py) | 生成后执行的50ms区间、整段时效余量与warm参考起点 |
| [P0.4a 离线SDK适配器](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/encode_only.py) | 冻结控制组件、J2、原保护和真实编码；硬件I/O被禁止，没有发送接口 |
| [P0.4a 回放总结](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4_controller_summary.json) | 原预算、限幅、量化和时效统计；J4有61次预算限制，不能宣称跟随合格 |
| [P0.4a 测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4_tests_20261027.log) | 23项通过，包含阻断硬件构造器、原进展保护与故障锁存 |
| [P0.4a 首轮失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4_initial_failed_summary.json) | 571组后J4原保护停用；通过继承旧保持目标修正接续，未改阈值，原失败保留 |
| [滚动动作块缓冲](D:/Experiment/autodl-openpi-control/pi_left_native_policy_audit_20261027/rolling_shadow.py) | 10×7 全维动作、50 ms 消费、尾段替换；纯软件输出，不能控制电机 |
| [缓冲故障测试](D:/Experiment/autodl-openpi-control/pi_left_native_policy_audit_20261027/test_rolling_shadow.py) | 6 项测试，覆盖晚到、耗尽、源年龄、重复会话和漏周期等 |
| [录制数据分析工具](D:/Experiment/autodl-openpi-control/pi_left_native_policy_audit_20261027/audit_recordings.py) | 读取已有记录做 CPU 分析，不连接硬件 |
| [50 行原生动作分析](D:/Experiment/autodl-openpi-control/pi_left_native_policy_audit_20261027/recording_audit.json) | 5 次真实预测的完整数值与局部 IK 诊断；不是完整轨迹或真机验收 |
| [checkpoint 协议原始审计](D:/Experiment/autodl-openpi-control/pi_left_libero_contract_20261020/checkpoint_contract_audit.json) | 固定版本、归一化和动作尺度依据；当时的未完成项要结合后续报告阅读 |
| [状态坐标与夹爪映射配置](D:/Experiment/autodl-openpi-control/pi_left_libero_contract_20261020/task_tool_gripper_calibration.json) | 名义坐标注册和粗略间距映射，不能冒充外部 TCP/手眼精度 |

## 已通过的真机成果：复用，不重复

| 证据 | 已证明什么 |
|---|---|
| [夹爪可靠性状态](D:/Experiment/autodl-openpi-control/PI05_GRIPPER_RELIABILITY_STATUS_20261026.md) | 空载闭合→全开→闭合、限定保持与停用通过 |
| [夹爪完整验收结果](D:/Experiment/autodl-openpi-control/pi_left_gripper_qualified_hold_20261026/RESULT_20261026.md) | 具体运行、参数、端点与现场证据 |
| [夹爪接入与 J2 状态](D:/Experiment/autodl-openpi-control/PI05_EXECUTOR_J2_STATUS_20261026.md) | 软件接入与 J2 独立有电往返通过 |
| [J2 最终通过结果](D:/Experiment/autodl-openpi-control/pi_left_j2_active_v9_hold_bias_20261026/RESULT_20261026.md) | 原位恢复、+0.25°、回位、保持与停用 |
| [三轮受限策略微动作状态](D:/Experiment/autodl-openpi-control/PI05_POLICY_CLOSED_LOOP_STATUS_20261027.md) | 3/3 新观测策略微动作、回位收爪、八轴停用；不代表完整原生动作或瓶子抓取成功 |
| [三微动作最终验收](D:/Experiment/autodl-openpi-control/pi_left_policy_closed_loop_20261026/resume_20261027/mission_20261027T013014Z_b4d3b4/FINAL_ACCEPTANCE_20261027.json) | 本轮通过范围的机器证据与现场确认 |

注意：10 月 26 日组件报告末尾仍有当时尚未完成的 J2/三轮测试待办。这些后来已经完成，不能按旧报告重新安排。

## 瓶子任务：未完成与历史失败

| 资料 | 结论与用途 |
|---|---|
| [初次任务状态快照](D:/Experiment/autodl-openpi-control/pi_left_bottle_20261027/TASK_STATUS.md) | 历史目标与诊断，不是当前完整进度入口 |
| [历史累计状态](D:/Experiment/autodl-openpi-control/pi_left_bottle_20261027/TASK_STATE.json) | 保留各次运行线索；其中“待批准”等字段未反映最新回复，当前状态看入口及最新核对记录 |
| [第一次接近失败总结](D:/Experiment/autodl-openpi-control/pi_left_bottle_task_20261027/mission_20261027T045345Z_summary.json) | 接近时 J4 高输出无进展停用；未进入 π 接触阶段 |
| [J4 故障分析](D:/Experiment/autodl-openpi-control/pi_left_bottle_task_resume_20261027/FAULT_ANALYSIS.md) | 原始偏差、补偿与后续诊断依据 |
| [第二次接续失败总结](D:/Experiment/autodl-openpi-control/pi_left_bottle_task_resume_20261027/mission_20261027T084029Z_summary.json) | J4 反向微调进展保护；无接触、未完成回程 |
| [低负载路线说明](D:/Experiment/autodl-openpi-control/pi_left_bottle_load_transfer_20261027/HARDWARE_REVIEW.md) | 先弯肘、再肩腕接近的历史路线，不是当前连续策略入口 |
| [第三次接近失败总结](D:/Experiment/autodl-openpi-control/pi_left_bottle_load_transfer_20261027/mission_20261027T094241Z_summary.json) | J4 预弯成功，随后 J1 到位附近停用；未进入 π 接触阶段 |
| [提前释放方案分析](D:/Experiment/autodl-openpi-control/pi_left_bottle_task_lead_release_20261027/LEAD_RELEASE_ANALYSIS.md) | 耦合诊断模型仅 5/12 通过，真机前已否决；不要误部署 |
| [粗到位与保持候选](D:/Experiment/autodl-openpi-control/pi_left_bottle_task_coarse_arrival_20261027/HARDWARE_REVIEW.md) | 用户之后已同意，但未启动；报告中的“当前无授权”是旧快照。该程序仍是预设接近加夹爪意图，不是原生连续策略执行 |

三个失败运行均曾确认停用、现场无异常；停用不等于完成受控回程。原始日志不改写为通过。

## 环境与早期资料

| 文件或目录 | 阅读方式 |
|---|---|
| [工作区规则](D:/Experiment/autodl-openpi-control/AGENTS.md) | OpenPI 在 AutoDL、先检查 Git、保留数据和未跟踪文件、SSH helper 与主机密钥规则 |
| [10 月 20 日系统交接](D:/Experiment/autodl-openpi-control/PI05_SYSTEM_HANDOFF_20261020.md) | 安装路径、官方/同门工程、ROS2 与早期验收背景；网络状态和未完成进度是历史快照 |
| [夹爪早期执行接口](D:/Experiment/autodl-openpi-control/PI05_GRIPPER_INTERFACE_STATUS_20261026.md) | 端点意图接口的实现背景；不再使用其中旧的“实机 0/3”作为最新状态 |

大量 `pi_left_*` 版本目录、`*.tar.gz`、`runs`、日志和输出是可追溯证据。未验证是否被代码或报告引用前，不搬迁、不清理。OpenPI 的实际源码、训练数据和 checkpoint 保留在 AutoDL，本地索引不代表 Windows 有一份可运行的 OpenPI 仓库。

## 后续整理约定

1. 新一轮工作优先更新[待办清单](D:/Experiment/autodl-openpi-control/docs/pi05/NEXT_STEPS.md)和此索引，不再仅创建一个难以辨认的新版本目录。
2. 每份新证据标明：日期、目标、源码与计划版本、软件/真机/任务级别、实际结果和可复用范围。
3. 历史报告保持原样；状态被新结果替代时，在当前索引说明，不重写原始事实。
4. 下一位接续者先看入口，不从日期最早的交接文件或任意旧 `HARDWARE_REVIEW.md` 自动启动运动。
