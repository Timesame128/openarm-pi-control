# π0.5 连续策略执行：当前状态与待办

**2026-11-03用户询问最新一轮为何仍有后向指令：已只读核对同轮原始预测与IK参考，两层均有后向输出。** 以本轮π段开头0～3秒模型TCP净运动方向为“前方”，581拍实际使用动作与保存的预测数组逐行差0，其中174拍原始目标沿该方向为负；0.927秒第5批首行约−1.204mm，11.579秒第46批首行约−11.201mm。21.908秒第91批首行目标投影为＋10.960mm，按原IK生成的末端末速度投影为−2.674mm/s，该拍几何标记NORMAL。相同原IK继续同时拟合位置和姿态（原姿态权重0.15m/rad），并受既有关节速度、加速度及组件范围约束；此前第2轮已通过同帧重算定位其位置／姿态与约束折中，最新本轮没有修改这些参数。当前方向定义不使用瓶子的三维位置。

实测编码器对应模型TCP在10.912秒沿上述方向前移最高22.410mm，末拍为起点前方9.976mm，从最高点回退12.433mm；任务一直为APPROACH、未自动回程。π从当前图像／状态选择后向目标的具体输入因素尚未定位，最近时效、几何减速和停用接线修正没有修改原始方向映射及IK权重。本次控制帧0、新推理0、软件修改0；依据见[最新一轮方向核对](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/pi_direction_analysis_restart4_20261103.json)。

**2026-11-03用户再次要求“再试一次”：已完成定位并实际执行π接近30.896秒，因MIT反馈接收未收齐结束，八轴停用确认。** 本轮准备SHA256为`b36862979d487a169c512bb8779f164bae4fba62cbc0d6e251fcfb977eccb9a9`，J2当前起点约−0.951°，2,511个定位／回程窗口通过。沿用原checkpoint、动作映射、900ms策略时效及原控制参数；与前次已部署版本的重叠源码哈希一致。本轮实际26,216个MIT包、132次π响应，581拍策略动作、20拍预测空档保持；动作中545拍NORMAL、36拍SLOW，几何速度比例最低0.708252。

故障为`Current MIT feedback vector incomplete after10ms receive window; missing_axes=[1,2,3,4,5,6,7,8]; recovery_query=True`。接收超时1次，补查1次、恢复完整向量0次；FIFO99／CPU3实际生效，CAN ACK错误、bus-off、错误帧及发送缓冲耗尽计数均0。该故障走通信异常停用，几何保持未触发，最终八轴状态均0、`disabled_confirmed=true`。任务停在APPROACH，夹持和抬升未开始、回程未完成；没有自动追加重试，没有修改源码、阈值或运动参数。[本轮执行依据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_speed_native_restart4_20261103.json)。

RealSense原录像2,514帧、记录丢帧0；π阶段对照各460帧／15fps、记录跨度30.785秒，三段逐帧解码通过并覆盖[最新同步实拍＋MuJoCo参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[π实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[MuJoCo参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/mujoco_reference.mp4)及[完整实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。π对照截至最后控制参考，完整实拍包含定位及停用末尾。

**2026-11-03用户要求“再试一次”：本轮定位运行约89.197秒后因CAN发送缓冲耗尽结束，后续只读复查已确认八轴全部停用。** 本轮准备SHA256为`1c20c2555c930d699bf4d902a8e39d5f7dc9fb9b4b4559cc95dd8e66207f0d56`，J2当前起点约−0.951°，2,441个定位／回程窗口通过。初次π握手失败来自本地18001转发进程退出，已恢复相同转发，新Windows进程59324、Ubuntu原18901反向转发进程34976保持；原AutoDL服务及`fullft-seed42/299999`、10步配置不变，复握手通过。连接记录为`output/pi_motor_test_900ms_20261103/connections_restart3_20261103.json`。

实际发送13,928个MIT包，停在`WORKPOSE`，定位未完成，π响应0、夹持／抬升未开始、回程未执行。故障记录为`state_query_burst`期间`last_write_errno=105`／`write_no_buffer`（ENOBUFS），ACK错误、bus-off和错误帧计数均0。运行实例的健康状态锁存故障，三轮普通停用与两次后续读反馈均报告CANBusFault，原摘要保留`STOP_UNCONFIRMED / disabled_confirmed=false`。独立看门狗执行3轮紧急停用尝试；进程结束后，新建仅查询实例复读，八轴状态均0、查询健康、控制帧0，因此当前停用已确认。原运行摘要未改写为成功。本轮没有自动追加重试，没有修改控制源码、阈值或运动参数。[本轮执行与后续停用确认](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_speed_native_restart3_20261103.json)。

原RealSense录像1,325帧、记录丢帧0。因原停用确认缺失，默认自动对照未导出；后续实际停用复查完成后，已仅用同轮记录导出冷启动／定位参考对照，各1,317帧／15fps、跨度89.016秒，三段逐帧解码通过，覆盖[本轮定位对照](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)及[完整实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。本轮无π片段，本地上一轮`first_pi.png`预览已从可覆盖媒体目录移除。

**2026-11-03，只读核对本轮“先靠近、随后掉头”：原始π目标前后变化，受限IK的位置／姿态折中也会产生后向平移。** 对齐本轮已成功发送的原始动作、参考、编码器及视频；以下前后方向取π段0～3秒模型TCP净位移的单位方向，不使用瓶子的三维坐标。按现有模型和编码器，π段沿该方向在2.127秒前移达到4.862mm，段末为起点后方41.226mm，即从前移最高点回退46.089mm；参考沿该方向的最高点在1.352秒。第一个较小后向原始目标在1.040秒出现（−1.205mm）；第8批2.076～2.282秒实际使用的5行均为后向目标，均值−6.033mm，首行约−12.048mm。π反复改向的具体图像／状态输入因素本次未作因果定位。

IK同时拟合平移和旋转，原姿态权重为0.15m/rad，并受原速度、加速度及关节／J2组件范围约束。11.502秒同一帧目标在初始方向前方4.257mm，原受限IK给出沿该方向−2.533mm/秒；只在离线复算中将姿态权重设为0、保留同一位置目标与原关节约束时，为＋1.267mm/秒。该帧J2参考距上界约0.0195°。11个代表帧按原参数复算均与日志末速度差0rad/s；该比较用于归因，没有部署权重或约束改动。2.076秒原始后向目标的原IK约为−2.524mm/秒，说明有些回退来自原始策略，有些原始前向目标也被当前姿态／约束组合解成回退。

本轮首次几何SLOW在13.810秒，晚于最初掉头，任务始终处于APPROACH，未执行自动回程。原始第54批约13.502秒还出现张开意图，实际夹爪仍由任务接触准入流程保持，夹持／抬升未开始。本次控制帧0、新推理0、配置修改0；依据见[方向分析记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/pi_direction_analysis_restart2_20261103.json)及[同轮视频时间对照](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/direction_contact_sheet.jpg)。

**2026-11-03再次重启：已完成定位并实际运行π接近17.364秒，当前因实际发包间隔超过100ms停用，八轴停用确认。** 本轮准备SHA256为`49d3d9e03935b23b8eeca2145609e58e417db5317fd8531cee6465c2e6f0a872`，当前J2起点约−1.104°，2,554个定位／回程窗口通过。使用已修正上限合并逻辑的原任务配置，实际24,384个MIT包、68次π响应；335拍动作中331拍NORMAL、4拍SLOW，已实际发送分级减速输出。最终错误为`Actual packet interval exceeded original100ms`，几何保持未触发，夹持和抬升未开始、回程未完成；没有自动重启。本轮未修改源码、阈值或运动参数。[本轮执行与回放来源](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_speed_native_restart2_20261103.json)。

用户要求视频回放后，已覆盖本地最新媒体为本轮：RealSense原录像2,343帧、记录丢帧0；π对照各258帧／15fps、记录跨度17.325秒，三段均逐帧解码通过。[同步实拍＋MuJoCo参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[π实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[完整实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。同步对照截取π参考阶段，完整实拍包含定位及停用末尾。

**2026-11-03，用户要求重启后已完成定位并实际执行π接近22.573秒，随后因减速上限合并冲突停用，当前八轴停用确认。** 本轮准备SHA256为`4141fad8448e7d81fd66e64cb9a5f79a063746c8c8ecb4985d8cc6b07385c91f`，当前J2起点约−1.410°，沿用原配置完成2,722个定位／回程窗口核验。实际26,552个MIT包、83次π响应；π段439拍中388拍动作、51拍预测空档保持，已发送动作的几何调速标记均为NORMAL，首次需要SLOW的拍在派发前发生冲突。π段J1／J4实测范围约2.120°／8.721°，J4从90.608°到81.887°；夹持和抬升未开始，回程未完成。用户现场反馈“移动后放下了”。

错误为`No continuous reference within all bounds; feedback may have jumped`。离线使用末份已记录使能反馈（保留原时间戳）、最后已接受参考及原失败策略行复算：原参考约束可解，加入几何预警减速上限后无解。J2位于参考边界附近，原制动约束要求末速度约−1.771475×10⁻⁵rad/s；新增减速上限将绝对速度限制为1.672435×10⁻⁵rad/s，封住了必要的微小反向制动。该异常当时走普通故障停用，几何承载保持未触发。故障后41.899ms的八轴停用反馈中，J1／J4下转速度约14.481°/秒／18.049°/秒；CAN错误和反馈接收超时均0。本轮没有再次自动启动。

**上述新增合并逻辑错误已修复并部署，修复后未再次使能。** 几何预警速度上限现与预测时效上限分开处理，复用已有硬约束优先合并函数，仅在原位置／加速度／制动约束要求时保留最近的可行速度，并记录`geometry_safety_override_axes`；完整未来几何检查仍作最终派发准入，22mm及原组件参数保留。原失败拍重放成功，仅J2出现该标记，完整模型自碰下界4.291mm（要求4mm）、右臂保留区54.627mm（要求22mm）。261项相关离线检查及部署路径16项复查通过，新增2项覆盖边界前必要反向制动和原硬约束无解的处理。原源码备份在Ubuntu`source_backups/geometry_speed_merge_20261103_172d40f2`；运行与修正依据见[本轮重启执行记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_speed_native_restart_20261103.json)。

本轮RealSense原录像2,532帧、记录丢帧0；π阶段对照各333帧／15fps、跨度22.452秒，三段逐帧解码通过并覆盖[最新并排视频](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[π实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[MuJoCo参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/mujoco_reference.mp4)及[完整实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。π对照截至最后控制参考，停用后的动作见完整实拍。分级减速的SLOW输出及几何承载保持尚未在本轮获得实际执行验证，最新软件以本条修正为准。

**2026-11-03，已按用户要求启动带电验证，冷启动约6.483秒时停用，当前八轴停用确认。** 本轮只读起点J2约−1.410°，按当前起点绑定原组件；沿用批准的抬肘10°、原工作姿态及回程，2,722个100ms窗口核验通过，准备SHA256为`12953ab3c87020c9a3620e0a606efdb0915c7cd3a95032e6a73ed3e6feffb132`。原π服务握手通过，checkpoint仍为`fullft-seed42/299999`、10步。实际发送1,000个MIT包（含零增益预装载），124组冷启动控制完成；尚未完成8秒承载交接，定位和π接近未开始，π响应0。

本轮错误为`Reference expired before packet dispatch`，阶段`RAMPING`。失败拍参考采样时间为`1793698749267844183ns`，冷启动保持参考的原有效期为50ms；故障记录时间`1793698749324739902ns`，间隔56.895719ms。该拍在派发前门控拒绝，没有进入派发记录或发送该拍MIT包；同一反馈在故障记录时的年龄为83.414527ms，低于原100ms反馈上限。失败拍未持久化模型检查和编码各自耗时，不将前一成功拍的13.126ms模型耗时归到本次失败。CAN错误0、反馈接收超时0、八轴停用确认；没有自动重试，回程未开始。分级减速及几何承载保持本轮尚未进入带电验证阶段。[本轮执行证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_speed_native_20261103.json)。

RealSense原录像103帧／15fps、记录丢帧0。自动π导出因本轮无π片段结束，随后用同轮记录导出完整冷启动参考对照，阶段标注`START / PRESHAPE`，各94帧、跨度6.197秒，三段已逐帧解码通过并覆盖[最新并排视频](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[MuJoCo冷启动参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/mujoco_reference.mp4)及[完整实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。本地旧`first_pi.png`预览已从可覆盖媒体目录移除，当前预览为本轮`first.png`。本轮未修改源码、阈值、运动预算或动作映射。

**2026-11-03，已按用户“直接接入分级减速”部署几何速度调节，本轮未启动电机。** 右臂保留区域要求仍为22mm（20mm基础值＋2mm附加模型余量），没有新增固定毫米警告线。该距离来自MuJoCo网格距离／右侧保留半空间的几何包络；原计算还计入六个臂轴0.75°、J2为0.005rad的误差预算，以及100ms反应和原加速度制动行程，这条检查未使用神经网络距离估计。现按同一当前几何间隔、100ms参考窗及上述原预算，计算允许速度比例，分为`NORMAL / SLOW / BRAKE`；速度上限至少容许按原加速度制动，q／v沿上一已发布曲线连续交接。

调速在策略参考提交前生效，复用原IK，原动作、观测时间戳和目标方向保持；预演不重复消费策略行，原定位／回程轨迹按既有流程执行。完整未来模型检查仍负责最终派发准入；原22mm、关节／输出预算、900ms策略时效和100ms本地检查保留。几何故障仍接入已授权的制动承载保持，运行所有者／原生CAN／承载核心及编码器源码与上次保持修复的哈希一致。

固定同轮原始动作、来源时间戳及实测反馈离线对比203拍：原路径参考差0rad，最后一拍准确复现右臂保留区21.793mm拒绝；新路径提前2.521秒开始调速，196拍动作参考中185拍正常、11拍减速，最低比例0.790039，另7拍沿用原预测空档保持。203拍均通过原完整模型检查，整段右臂保留区下界最低23.870544mm。本对比没有新相机观测、反馈或推理。

259项相关离线检查及部署路径14项复查通过，新增8项覆盖速度随距离单调变化、连续制动下限、远离边界时参考不变、q／v交接和来源保留。首次离线规划耗时P99为8.182ms、最大85.266ms；最大拍处于全速路径、未二次求解，其中新增几何计算0.918ms。同一拍按实际运行关闭GC配置复算10次，启用调速时总规划2.990～3.556ms，几何计算最大0.943ms。原IK及控制期限未改，本轮尚未带电验证。

已同步5个活动源码和1个测试文件，原源码备份在Ubuntu`source_backups/geometry_speed_20261103_815d4986`。真实电机控制命令0、新反馈0、新推理0；阈值组成、逐拍对照、耗时和源码身份见[分级减速证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_speed_governor_20261103.json)。

**2026-11-03，已获用户明确授权并部署几何故障后的制动及重力承载保持，本轮未启动电机。** 运行中几何拒绝现在锁存任务故障、关闭策略来源，从最后已接受的100ms参考曲线连续制动，进入`GEOMETRY_BRAKING → GEOMETRY_HOLD`；复用原同门重力模型、承载桥、前馈及已学习偏置，J2对象及原SDK量化／速度／力矩预算保留。该状态持续越过原任务及授权期限，普通SIGINT／SIGTERM保留停止运动请求并继续承载；没有自动恢复策略或回程。100ms反馈／控制检查、驱动异常及独立看门狗仍沿用原紧急停用，看门狗源码哈希不变。以上仅为已建立正常承载的任务所有者处理几何拒绝的路径，启动检查和非几何故障保留原处理。

确认外部支撑后释放的入口为运行输出目录的`geometry_hold_release.json`，内容为`{"session":"当前所有者会话","externally_supported":true}`；只在`GEOMETRY_HOLD`且会话匹配时执行原停用握手，错误JSON或不匹配会话继续保持。实时阶段和会话记录在原`grasp_status.json`及`feedback_latest.json`。241项相关离线检查通过，最终受影响部分复查53项、部署路径复查9项通过；新增17项覆盖制动连续性、非零前馈、策略封闭、跨期／信号保持、支撑确认释放及非几何异常停用。使用上一轮原始参考／反馈作模型计算，制动约0.453291秒、最大新增关节行程0.205473°，右臂保留区域制动／停止下界26.069／30.927mm，满足原22mm要求；未采集新反馈或进行带电验证。900ms策略时效和原动作映射保持。

已同步8个活动源码及2个测试文件到Ubuntu原控制目录，原文件备份在`source_backups/geometry_hold_20261103_b542f00c`。本轮真实电机控制命令0、新推理0，八轴未重新使能；源码哈希、测试及故障输入计算见[本次修复证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/geometry_hold_fix_20261103.json)。下方为明确授权和部署之前的记录。

**2026-11-03接线前记录（现已获授权并部署，见上文）：几何故障重力保持的计算修改已完成。** 复用现有`PhysicalBridge / DeploymentBridge`及同门`peer_inertial.xml`的MuJoCo重力模型，保留承载偏置、前馈、J2对象及SDK历史；新增从最后已接受100ms曲线连续制动、停后固定参考和夹爪承载继承。几何拒绝前不推进夹爪／编码器状态；停止参考只允许减速、不允许反向或重新加速。停止期间继续记录几何距离，并保留反馈、跟踪、力矩、关节范围和SDK预算检查。隔离CPU目录`/tmp/pi05_geometry_hold_review_y3h_8klh`中160项离线检查通过，包含8项新增计算测试及原任务／参考／生命周期／编码／夹爪回归；非零重力用例验证交接前后前馈保持、八轴名义请求均在原预算内。当时本地计算修改尚未部署，机器人运行入口保持原样。

待确认的接入行为已具体限定：仅在健康使能状态收到几何拒绝时锁存任务故障、关闭策略来源、进入`GEOMETRY_BRAKING → GEOMETRY_HOLD`，不自动恢复策略或回程；保持输出持续到收到本会话的外部支撑确认后再停用。为避免延迟坠落，该保持状态需要越过原任务／授权期限，普通SIGINT／SIGTERM只保留停止运动请求、不自动撤扭矩；通信／驱动异常、100ms本地检查失败和独立看门狗仍沿用原紧急停用。自动审批拒绝了涉及运行所有者与原生CAN的接线补丁，理由为授权期限及普通停止边界变更可能影响及时释放电机；该补丁未应用，以上两项行为等待用户明确授权。本轮不启动电机。

**2026-11-03，已核对用户报告的快速掉落：录像末尾出现停用后的下落，当前八轴保持停用。** 用户未看清发生阶段，本次使用同轮完整RealSense录像和执行事件核对。几何故障时间为`1793671849609366828ns`，0.177ms后进入`DISABLING`；实际部署的`RuntimeOwner.stop()`直接调用`NativeLeftDevice.disable()`，后者执行`arm.disable_all()`，这条故障退出路径没有先维持承载或完成回程。故障前36.702ms的最后使能反馈，J1／J4为37.539°／88.247°；故障后43.142ms的八轴停用反馈中，两轴已到37.102°／87.657°，速度约−14.481°/秒／−17.210°/秒。完整录像在故障后197ms、309ms的记录帧中可见手臂明显下落；录像结束于故障后309ms，后续下落过程未录入。日志与画面对应的原因是故障停用直接撤去承载输出。

本轮2,974组运行中反馈，相邻采样最大单轴变化0.284°（J4，间隔51.470ms，处于定位阶段），看门狗紧急停用次数0。停用后只读复查八轴状态均0、MIT／使能／停用控制帧均0，J1／J4约9.606°／29.671°；该复查为后续静态状态。原π对照视频按最后控制参考截取，未包含停用后的下落；本次核对使用[完整实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)及[停用前后画面](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/drop_stop_contact_sheet.png)。原始事件见Ubuntu本轮`hardware/runtime_events.jsonl`，复查见`post_drop_readonly/summary.json`。本次未修改控制代码、阈值或参数，未重新使能电机。

**2026-11-03最新实跑：已完成定位并进入π接近，当前八轴停用确认。** 本轮启用900ms策略时效、空闲反馈预取及原执行器参数，准备SHA256为`eb57b8e6d8197366881007e816b19bb5fddc6fc649580952f37156d90b0d5b8f`，2,608个定位／回程窗口核验通过。共23,792个MIT包、41次π响应；π段10.379秒，202拍中195拍动作、7拍保持（4拍前向时效不足、3拍无剩余预测）。π段实测范围J1／J3／J4约3.257°／4.087°／2.361°；基座坐标下TCP净变化X+17.592mm、Y−18.275mm、Z−4.961mm。尚未进入夹持和抬升，回程未完成。

停用触发项为`right_reserved_distance_m`：未来扫掠／制动模型距离下界21.793mm，当前要求22mm（20mm基础值加2mm附加模型余量），差0.207mm。自碰下界6.860mm满足当前要求；桌面／立柱仍为诊断项，本轮错误文本同时列出它们的数值，实际触发项以上述右臂保留区域为准。最终八轴停用确认，CAN错误0，反馈接收超时0，没有自动重试。[本轮真实执行证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/idle_feedback_native_20261103.json)。

空闲补查实际2,732次，其中2,720次收齐，12次未收齐仍保留原时间戳并走后续正常检查。2,973次已通过模型检查中有2次超过40ms，最大45.425ms，当拍派发前反馈年龄79.993ms，完成发包；本轮未发生100ms反馈时效停用。接收线程FIFO99／CPU3保持。RealSense原录像2,254帧、记录丢帧0；自动π对照各155帧／15fps，已逐帧解码通过并覆盖[最新并排视频](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[MuJoCo参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/mujoco_reference.mp4)及[完整录像](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。

**2026-11-03，针对约50ms模型检查尖峰的空闲反馈预取修正已部署，本轮未驱动电机。** 原主循环在两拍间直接休眠；现在使用这段已有空闲时间，在下一控制拍前补发一次官方八轴状态查询，复用同一所有者、socket及冻结解码器。查询提前量由当前实测回复窗口加两倍原5ms总线间隔计算；空闲预算不足或不满足原5ms控制／查询间隔、20ms查询周期时跳过。只有八轴带原始内核时间戳的新回复收齐才记录预取成功，缺轴不重写时间戳，下一拍仍经过正常完整性和100ms检查。模型检查本身及900ms策略有效期保持，未接入重发旧命令或预测状态兜底。

192项相关回归通过。按原失败拍时间注入：反馈起始年龄39.160ms、检查与编码耗时58.379ms、逐包增加0.4ms时，旧路径提交6包后失败；空闲段刷新后，模拟起始反馈年龄18ms，同一耗时下8包全部通过，最后检查反馈年龄79.579ms。超过原100ms计算上限的用例仍拒绝发送。另覆盖预取仅查询无运动、总线间隔、控制拍不后移及缺轴时间戳保留。该修正尚未带电复测，当前真实阶段仍为下条51.046秒定位停用。[本轮修正证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/idle_feedback_spike_fix_20261103.json)。

**2026-11-03已按用户要求实际启动本轮900ms电机测试，定位阶段51.046秒时停用，当前八轴停用确认。** 本轮准备SHA256为`7a4d68b59bca37586c08d78dd53a90375971556766335624380db26a80c68609`，起点绑定本轮停用查询；沿用批准的抬肘10°、原工作姿态及回程，2,439个100ms窗口核验通过。AutoDL原服务在`/root/autodl-tmp/pi05_age900_20261103_82a91fe2`恢复，checkpoint及三个服务文件源码不变，六组启动配对动作差0。SSH仍为`autodl`的15432端口，已恢复本地18001转发并复用Ubuntu18901反向转发。

实际发送7,926个MIT包；J1从9.497°到11.245°，J4从29.671°到42.457°，第一段定位完成，第二段定位中结束。错误为`PartialFakeSend('Feedback expired before packet dispatch')`：失败拍模型检查49.724ms，准备派发时最旧反馈年龄97.539ms，本批已提交6包后触发原100ms时效检查。接收线程实际FIFO99／CPU3，接收超时0、CAN错误0；本次故障发生在派发检查。最终八轴停用确认，未完成回程，π响应0，尚未进入π接近／夹持／抬升，900ms策略窗口本轮尚未获得带电π验证。没有自动重试。[本轮实际执行证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/policy_age_900ms_native_20261103.json)。

RealSense原录像757帧／15fps，记录丢帧0。本轮没有π动作，自动π片段导出为空后，已用同一停止记录导出完整定位对照并覆盖最新目录：[并排对照](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)、[RealSense实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/realsense_aligned.mp4)、[MuJoCo定位参考](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/mujoco_reference.mp4)、[完整RealSense录像](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/main_video/realsense_main.mp4)。对照各748帧、跨度50.903秒，三段逐帧解码通过，最大相机帧／此前参考时间差50.714ms；阶段标签为START／PRESHAPE、POSITIONING。此前本地first_pi预览已从可覆盖目录移除，避免与本轮定位混用。

**2026-11-03，按用户要求将预测有效期改为900ms，已部署到机器人端，本轮未启动电机。** `policy_limits.py`统一供给预测缓冲／入队、参考时效与续期调速、夹爪意图、SDK编码和派发检查；新准备文件记录900ms并绑定该文件哈希。保留100ms前向执行预留，因此开始使用动作时允许的观测年龄为800ms；电机反馈100ms新鲜度、控制拍最大100ms、原运动参数保持。

270项相关检查通过，覆盖800ms来源可覆盖完整100ms执行块、801ms来源改为保持、700ms策略可进入SDK编码／夹爪意图准入、超900ms来源拒绝。使用原77次响应、动作和实际交接时刻重放同一427拍：600ms时175拍动作／252拍保持；900ms时427拍动作／0拍保持，使用的最大来源年龄692.045ms。600ms基线的来源序号／行序与原消费记录差0。本轮新推理0、控制帧0。[900ms配置与重放证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/policy_age_900ms_20261103.json)。

**2026-11-02预测续期监控与接近段调速已部署，本轮未驱动电机。** 原77次响应的观测到入缓冲延迟中位368.966ms、最大410.944ms；相邻响应间隔中位306.071ms。按原600ms来源时效及100ms前向块，到达时通常仅余约131ms可推进，空档贯穿接近段。实际消费的427拍中，175拍有动作，252拍空档分别为74拍无法覆盖前向块、178拍没有剩余预测。

新链路逐批记录观测／创建／派发／worker读取／发送／收到／入缓冲／实际取出预测时间，分开统计输入队列、worker队列、推理与传输、响应队列、交接队列，累计实测最大值，迟到被拒绝的响应也计入。控制样本时间与实际取出预测的时间分开记录；派发记录另含策略年龄与收到预测至派发的时间。现有回执未提供服务端生成时间，推理与传输合计记录。续期预估采用本轮已观测的派发周期和响应耗时最大值，并标记超过已观测最大耗时的在途预测。

仅APPROACH阶段根据预测剩余有效期及下一批预计到达时间调整任务推进速度，并由原关节加速度计算前向块末端可制动速度；交接沿用已发布参考的当前q／v，空档持续时平滑停等。原π动作、观测时间戳、600／100ms时效、J2组件、各轴速度／加速度／输出参数及其余抓取阶段保持。210项相关检查通过，最终消费时间采集修订另通过21项活动链复查；用原实测反馈和实际消费事件离线重放427拍，q／v交接差0，175拍提前减速、252拍等待续期，最大参考速度约0.265°/s、J2约0.033°/s，加速度保持原参数内。该重放固定原反馈，原252个供应空档仍在，未生成新推理或控制帧。[本轮证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/prediction_renewal_fix_20261102.json)。

局部跟踪器已评估，本轮未部署：现有腕部输入为10Hz RGB，当前接入口只输出图像和编码器状态，没有红瓶的目标跟踪测量及几何续期接口；不将旧场景估计当作实时目标测量。

**2026-11-02 MIT反馈修复已部署，当前八轴停用。** 原控制主线程轮询接收改为在同一反馈socket上持续接收，复用冻结解码器和内核时间戳；接收线程实际为SCHED_FIFO 99、CPU 3。用户已在Ubuntu安装`feedback_realtime.conf`，新SSH会话rtprio软／硬上限均99。完整八轴回复的接收耗时用于学习等待窗口：P99加2ms，3～20ms，收满16组前为10ms。某轴缺少本次MIT新回复时，最多补发一次官方状态查询，八轴新实测反馈收齐后继续；持续缺失仍停用，错误信息包含缺失轴和补查状态。5ms查询／控制间隔、100ms反馈时效和控制检查、原帧验证及CAN错误停用保持；本轮采用补查实测恢复，未接入预测状态。

91项相关回归通过，覆盖单轴缺失补查恢复、持续缺失停用、帧解析错误、原时间戳、启动与看门狗。真实验证使用停用状态查询并运行`candump -t A`各10秒：修复后435组八轴回复完整，查询到反馈P99为1.699ms、最大3.119ms，未应答查询0，CAN错误0；MIT／使能／停用控制帧均0，最终八轴状态均0。can1仲裁速率1Mbps，命令ID为0x01～0x08，反馈ID为0x11～0x18，八轴MIT模式均1。本次未进行带电MIT运动验证；终端电阻无现场测量读数。新接收模块已纳入准备源码哈希，历史运行记录保留。[修复与验证证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/mit_feedback_fix_20261102.json)。

**2026-11-02录像保存方式更新：** 按用户要求，每次`run-task-runtime`默认记录RealSense，机器人端固定覆盖`pi_left_continuous_policy/videos/latest`中的视频和同步索引；电机停用确认后自动生成MuJoCo及并排视频。本地固定交付为[同步并排视频](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_latest/synchronized_comparison.mp4)，不再逐轮新增视频目录。单独保存使用`main.py save-videos --output <指定目录>`，副本不参与后续覆盖。运行日志保留。29项相关检查通过；使用已有记录在同一目录连续生成两次，三段视频仍各329帧，逐帧解码通过。本次未驱动电机。

**2026-11-02，新容器原π服务已恢复，带RealSense录像的实物复现已执行，当前八轴停用。** 新地址`ssh -p 15432 root@connect.westb.seetacloud.com`已用辅助脚本更新至`autodl`；原checkpoint及服务源码保持，新服务在`/root/autodl-tmp/pi05_reproduce_20261102_6446ca77`，六组启动对照动作差均0。

本轮实录640×480、15fps的RealSense视频2328帧，记录队列丢帧0；从同一轮记录生成π阶段的[RealSense实拍](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/realsense_aligned.mp4)、[MuJoCo参考姿态](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/mujoco_reference.mp4)和[同步并排版](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/synchronized_comparison.mp4)，各329帧／15fps，记录跨度22.055秒，三段均逐帧解码通过。[完整RealSense录像](D:/Experiment/autodl-openpi-control/output/pi_video_comparison_20261102/realsense_full.mp4)保留。MuJoCo按相机时间戳选择此前最近的同一控制链参考姿态，最大间隔52.443ms；模型视角未做相机投影配准。

带录像一轮共24,032个MIT包、77次π响应，π参考记录区间22.120秒；末端FK净变化X−4.439mm、Y+3.715mm、Z−4.443mm。末尾因10ms内当前MIT反馈未收齐停用，八轴停用确认、CAN错误0，未进入夹持和抬升。[录像、同步及停用证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/video_comparison_20261102.json)。

首轮发现已完成预开口的90秒事务期限误延入定位，已仅在合格完成的任务本地动作转入保持时结束该期限，未完成本地／策略动作仍保留原期限，36项检查通过。随后一轮2.438秒／11次π响应后因发送前反馈超100ms停用，[两轮原始证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/motor_reproduction_20261102.json)保留。录像接入111项相关检查通过；原策略图像处理、动作映射、J2组件、速度和扭矩预算保持。录像入口`run-task-runtime --record-main-video`；停用后生成对照使用`render_recorded_pi_pose.py --recorded-main-video --pi-only`。以下为此前记录。

**2026-10-31，用户确认同期静态姿态基本匹配，当前核对运动幅度的观感差。** 用户澄清：主要是运行时MuJoCo看起来转得更大，静态同期图“还好”。本轮仅使用上一轮保存记录，设备访问0、新控制帧0、新推理0，执行配置和零位映射保持。

核对200个原回放采样：右侧编码器回放直接采用此前一条真实反馈，无角度倍率或插值，抽样后的每轴转动范围均未大于原记录。原记录J1／J4范围2.754°／3.563°，右侧回放2.732°／3.563°；J5原记录及回放均5.945°。左侧参考与实测的七轴最大差0.386°。原10.402秒数据导出为10.6秒视频，没有加速；旧GIF自动循环，末尾跳回起点，新的对照动画只播放一次。

已生成同轮47份原相机／编码器观测的[同步动画](D:/Experiment/autodl-openpi-control/output/joint_pose_alignment_20261031/motion_views/camera_encoder_views.gif)及[视频](D:/Experiment/autodl-openpi-control/output/joint_pose_alignment_20261031/motion_views/camera_encoder_views.mp4)：左为原主相机画面，中为模型前视，右为模型侧视。跨度11.010秒、112帧，两种模型视图使用完全相同的编码器角度，逐帧装载差0rad，转动范围与原47份状态逐轴一致；原图像与对应状态时间差最大93.598ms。主相机原图为224像素记录，模型视角用于对照，未拟合相机外参。原侧视近景使前后俯仰更显眼，实物关节角倍率没有在本轮做独立测量。[本轮幅度、采样、视角及文件证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/motion_view_consistency_20261031.json)。此前[20:33同期静态图](D:/Experiment/autodl-openpi-control/output/joint_pose_alignment_20261031/same_time_pose_comparison.png)保留。以下为此前记录。

**2026-10-31，按用户要求先完成MuJoCo位姿回放，当前八轴停用，抓取尚未完成。** 用户观察到肩部后仰、夹爪几乎原地，要求先看π输出位姿是否符合现场。已将最近一次定位完成后的10.402秒记录在MuJoCo中按原速回放：200个记录采样、151个策略参考向量，左侧为IK参考、右侧为编码器姿态，黄色为保存的原始π动作经原坐标映射得到的末端目标。动画106帧／10fps；本次回放新电机帧0、新推理0。瓶子水平位置沿用原场景估计，显示瓶径65mm、瓶高200mm、木台165mm；机器人位姿使用当前URDF和本轮记录。

最近真实运行共22,208个MIT包、47次π响应，已完成两段定位并进入π接近。回放区间内J1由40.818°到38.086°，J2由0.317°到0.011°；FK末端变化为X+14.865mm、Y−4.011mm、Z−8.606mm。用户所指前后俯仰肩部对应日志J1；将该段J1单独反向的离线计算使末端X变化成为−28.387mm。原方向配置保持。实际运行最后因原100ms发包间隔检查停用，八轴停用确认，CAN错误0；未闭合夹持、未抬升。

现场已回复J6处未看到碰撞或卡线。相同TCP位置和向下接近轴、J6目标−35°的冗余姿态已实际执行，J6约−35°、J4已通过90°。解析轨迹补上原静止承载学习接入，任务J1／J4／J7补偿行程绑定为0.6°／1.0°／0.6°，冷启动交接后保留。定位准备在原轨迹完成和十拍实测静止后交接新鲜π观测；0.002rad精度仍用于接触核对。任务J1／J4请求预算5／6Nm、反馈停用5.1／6.1Nm，其余六轴及J2组件保持。随后修正发包间隔计时：下一批开始前检查开始到开始的100ms间隔，当前八包耗时由原整拍100ms检查约束；184项相关检查通过。该最后一项时序修正尚未进行新的带电验证，当前按用户要求先看回放。

[MuJoCo动画](D:/Experiment/autodl-openpi-control/output/pi05_mujoco_pose_20261031/deliverable/pi_pose_replay.gif) · [视频](D:/Experiment/autodl-openpi-control/output/pi05_mujoco_pose_20261031/deliverable/pi_pose_replay.mp4) · [开始／结束对照](D:/Experiment/autodl-openpi-control/output/pi05_mujoco_pose_20261031/deliverable/pose_start_end.png) · [实际运行、软件修正与回放证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/wrist_support_and_mujoco_20261031.json)。AutoDL仍使用41608及`/root/autodl-tmp/pi05_j4fix_20261031_2ce953d4`的原checkpoint服务，恢复时六组配对动作差0。以下为此前记录。

**2026-10-31，按用户“修复这个点”完成J4软件负载修正，实际定位验证等待π服务恢复。** 原停滞向量的J4请求被3.5 Nm软件预算裁剪到3.475 Nm。已确认实际电机为DM4340，厂家额定9 Nm、当前SDK协议范围±28 Nm；任务负载配置将J4请求改为5.0 Nm、反馈停用改为5.1 Nm，模型检查、运行计划和实际SDK使用同一绑定。其余七轴预算、J2组件参数、速度／增益／坐标、原J4 1.35 Nm高输出及两秒无进展检查、100ms时效和看门狗保持。冻结基线源码与历史记录保留。

171项相关检查通过。原停滞向量经实际SDK重放，J4名义请求由3.474778 Nm变为4.996767 Nm，其余七轴包字节一致；超5.1 Nm实测反馈、两秒高输出无进展、配置被改为6 Nm及错误电机类型仍被拒绝。本轮当前起点到相同木台上方65mm目标及回程2,368个连续100ms窗口通过，准备SHA256为`91c92d4363679fe2dc819846c7324a9bd2d1995dba6592772bcf1d50c47f7791`。

启动前复读八轴停用、控制帧0，起点与本轮准备一致。π入口`ws://127.0.0.1:18901`连接失败，AutoDL当前`root@connect.weste.seetacloud.com:36385`在SSH握手前拒绝连接，本地18001转发进程已退出；已询问服务器开机状态或新SSH命令。当前修正后的真实电机验证尚未执行，抓取目标未完成。见[J4负载修正证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/j4_load_fix_20261031.json)。以下为此前实测及修正记录。

**2026-10-31，已执行用户批准的定位准备，当前因J4实测无进展停用，抓取尚未完成。** 时序修正后真实运行100.697秒，完成第一段抬肘及稳定，进入第二段工作姿态定位。J1／J3／J4实测范围17.792°／12.917°／41.288°；停前J1约15.988°、J4约41.495°。J4参考继续到43.747°，实际位置连续约2秒停在41.495°，反馈扭矩约3.412 Nm，原3.5 Nm预算下名义下发3.475 Nm，触发`High effort without directed progress on motor 4`。现场反馈“未看到碰撞或卡线”。15,616个MIT包，CAN错误0，八轴停用确认；定位目标未到达，π接近／夹持／抬升尚未开始。

停滞点的J4名义模型负载为1.963 Nm，原定位目标为约2.982 Nm。保持J2当前起点及原组件宽度、输出预算，复核邻近台面上方位置取得33个向下候选姿态；本轮低负载位置解的最佳接近轴倾角仍约69.1°，该替代姿态未执行。当前卡点为原定位路线中的J4实测承载及无进展，电机保持停用。只读现场图像、各轮实际角度／扭矩和源码绑定见[本轮执行证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/approved_workpose_execution_20261031.json)。

本轮时序修正已完成：原失败拍模型检查86.069ms，使用完全相同输入复算12次为7.348～8.990ms，模型结果最大差0；100项相关离线检查及完整定位／回程3,542个连续100ms窗口通过。真实续轮模型检查最大29.374ms，已完成发包最大间隔82.866ms，原100ms时序检查保留。定位期间π请求延后，真实续轮π响应0；后续预定仍为定位后新鲜观测驱动π接近。原J4输出3.5 Nm／反馈停用3.6 Nm、J2组件参数和无附加Ry180映射保持。以下为此前运行及准备记录。

**2026-10-31，用户已批准定位准备后继续π抓取。** 已按此前核验路线启动一次，进入第一段`WORKPOSE`；8秒承载启动后，一拍模型检查耗时86.069ms，实际发包间隔超过原100ms而停用，八轴停用已确认，定位尚未完成。记录位于Ubuntu的`runs/red_bottle_pick_20261031_v1/approved_workpose`。已消除多项式极值重复计算，定位期间无用途的π请求推迟到接近阶段；100项相关检查通过，原100ms检查、扭矩及路线数值保持。正在用原失败拍核对结果一致性，并按当前停用姿态重绑同一路线。下方为该确认前的准备及此前实测记录。

**2026-10-31，完整抓取目标已明确为抬离台面并稳定保持；最近两轮均已停用，尚未接触瓶子。** 首轮停在初始张开阶段，178次π响应、6,960个MIT包，夹爪已到约88.3mm可用开口，原到达判据通过后仍继续追90mm参考，触发夹爪无进展停用。已接入原到达判据后的连续制动、卸载和可用开口复用。续轮进入π接近，215次响应、8,216个MIT包；J1约2.86 Nm反馈下没有持续前进，触发无进展停用。现场反馈“几乎原地没动”。两轮均确认八轴停用，接触、抬升和回程未完成；原始记录保留在Ubuntu的`runs/red_bottle_pick_20261031_v1`及其`continued_v2`。

当前只读姿态的模型TCP低于165mm木台面约64.5mm。已准备一个可选定位段：保持J2当前角度和原组件参数，先抬肘10°，再将TCP移至木台面上方65mm并使接近轴向下；两段运动及原5秒稳定等待合计179.45秒，空载回程及等待174.45秒。采用现有执行器轨迹；随后π负责接近及抬升，策略状态仅按已有木台高度平移Z−165mm，轴方向、工具变换及动作映射不变。默认任务未启用此候选，已因用户“直接使用π、不擅改方法”的要求发出一次方法确认，等待回复。

沿途核验发现J4任务模型检查误用早期2.0 Nm常量，而实际SDK配置已有3.5 Nm。已将任务模型检查对齐到原3.5 Nm，实际输出预算、增益、3.6 Nm反馈停用值保持。157项相关离线检查通过；定位及回程3,542个连续100ms窗口通过原检查，J1／J4名义峰值负载1.863／2.982 Nm。本段准备期间控制帧0。完整抓取软件已接入新鲜π闭合意图、接触后携物保持、π抬升50mm、稳定5秒及现场离台确认，再放回接触姿态、卸力张开和回程；实际验证目前停在接近阶段。见[本轮实测与候选准备](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/full_pick_workpose_plan_20261031.json)。以下为此前记录。

**2026-10-31，新正面视角下真实电机测试已运行，现场反馈仍为“主要原地或幅度很小”。** 原始π策略阶段19.992秒、95次真实响应、8,864个MIT包，运行错误为空，完成回程与停用，最终八轴状态码全0，CAN错误0。夹爪保持当前位置。编码器结合模型计算的策略阶段末端净变化为X+15.298mm、Y+37.679mm、Z+6.595mm，最大位移44.625mm；J1／J2／J3范围1.945°／0.175°／8.983°，J7范围12.502°。停用后臂轴回位最大误差0.0656°。本轮实际接近量较小，抓取尚未完成。

连续运动中实际采用362行不同策略动作，正X比例50.8%、正Z比例27.6%，平均XYZ原生目标增量为（+0.751、+7.579、−6.181）mm；原始前向预测在连续阶段变得不稳定。J2参考从本轮起点向负方向走满0.25°，35.9%的策略参考距离下边界不足0.01°。本轮保持原动作映射，没有恢复180°补偿。

启动时发现J2为−0.798°，原程序因复用历史试验起点而拒绝。已将任务的J2参考中心及局部实测包络中心绑定到本轮只读快照；规划器、运行计划和执行器使用同一绑定。原±0.25°参考行程、±0.5°实测范围、0.25°/秒、增益及输出预算保留；电机标零写入0，标定文件SHA256仍为`0436efdbe101eddf38f5e808d707344e4907072e3f9d7494e12c2db4e3777095`。用户无需手动凑到历史0°起点。

129项离线检查通过，新增覆盖当前J2起点贯通、旧参数保持、实测位置／扭矩检查及起点绑定防改。合成前推动作预演因模型负载超过原预算而停止，停用确认；真实π运行按原检查完成本轮流程。两份实际事件链3,337／769条记录核验通过。`software_and_return_passed=true`；`summary.passed=false`来自仍保留在结果计算中的旧0.25°跟踪资格标记，本轮该标记未触发运行停机。原始准备、源码、授权、图像及日志留在Ubuntu的`runs/front_view_motor_20261031_v1`；见[本轮运动、现场反馈和启动修正证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/front_view_motor_20261031.json)。以下为此前记录。

**2026-10-31，新正面视角下的π原始方向验证已完成。** 用户将主相机从机械臂后方改到正面；本次保存的主图同时包含红瓶和机械臂。用当前停用姿态、原任务文字`Grasp the red plastic bottle.`及同一`fullft-seed42/299999` checkpoint完成5次现场实时请求，共50行原始动作；动作侧180°补偿保持取消。

50行中X正向44行（88%）、Y正向45行（90%）、Z正向37行（74%）；5个动作块的首行X全部为正。按原0.05m动作尺度，平均XYZ目标增量为（+14.206、+17.138、+3.225）mm，首行均值为（+17.366、+8.269、+4.975）mm。本次新视角与当前姿态下，原始预测已主要转为正X；此次姿态与昨日不同，按本轮图像和状态共同记录。

本轮执行只读相机／状态及推理验证，电机控制帧0，最终八轴停用。两份只读事件链163／142条记录核验通过，AutoDL服务启动等价性检查通过。原始图像、状态与预测保留在Ubuntu的`runs/front_view_verification_20261031_v1`；[验证结果与来源](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/front_view_verification_20261031.json)，[本次主相机图像](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/transport_20261031_front_view/main.png)。以下为此前记录。

**2026-10-31，按用户要求完整取消昨日新增的动作侧Ry180设置。** 本地与Ubuntu的`cartesian_reference.py`、`task_configuration.py`、`active_runtime.py`及对应测试均恢复到加入候选前的原文，四个SHA256逐项匹配。移除动作附加旋转、`action_frame`可选项、任务注册包装及范围中的旋转字段；任务恢复原增量方向。试验任务文件与两份运动授权已更名退役；旧任务配置、旋转范围及两份准备文件均被当前入口拒绝。历史图像、动作、日志与源码快照保留。

126项离线检查通过；六个平移／旋转分量的正负方向共12例换算最大误差5.55×10⁻¹⁷。活动源码中的四项候选标识残留为0。原工具坐标、世界注册、相机处理及默认瓶子任务均保持原配置，外部依赖哈希核对通过。本轮电机控制帧0、新推理0，未启动电机。见[撤销范围、哈希与检查记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/ry180_removal_20261031.json)。以下为此前记录。

**2026-10-30历史试验（2026-10-31已撤销）：动作侧Ry180候选完成两轮真实运动调试。** 当时保留原观测世界坐标、相机输入、关节符号与零位，仅把π输出的平移增量及旋转向量通过`diag(-1,1,-1)`转换后交给原执行器；原始动作同时留存。候选由当轮任务文件显式选择，根目录`task_bottle.json`保持原配置。113项相关离线检查通过。

首轮π运行4.889秒、23次真实响应、2,016个MIT包，编码器结合模型计算的末端净变化为前移57.5mm、抬升1.45mm；用户现场反馈“靠近了，但是动作变化有点小”。该轮因实际下发间隔超过原100ms限制结束。续跑取消外层反复读取完整日志的监控，原100ms限制保留；实际π运行16.363秒、74次响应、3,792个MIT包，成功下发的最大间隔80.977ms。续跑末端净变化为X+115.1mm、Y+65.7mm、Z+39.7mm，最大位移138.3mm；J4／J5／J6实测范围11.934°／9.923°／9.704°。位移数据来自编码器与当前模型的FK计算。

续跑J1实测反馈扭矩−3.01978Nm超过原3.0Nm停用值，流程停用，回程未完成。用户续跑反馈“向外伸出去了，偏离，但是继续靠近”，并询问为何后几个关节变化较大。本轮J1／J2／J3实际范围4.306°／0.066°／5.224°；七个臂轴均参与下发。J2旧组件参考仍限于锚点±0.25°，本轮268个策略参考中71.3%距离其下边界不足0.01°。当前六维逆解同时跟踪末端位置与姿态，J2运动受限，较多关节变化落在J4至J6；本轮未修改该组件范围。

两轮夹爪均保持当前开口，最终均确认八轴状态码全0，CAN错误0，四份所有者／推理事件链核验通过。抓取尚未完成。原始数据保留在Ubuntu的`runs/ry180_motion_debug_20261030_v1`及其`continued_20s`子目录；见[本轮运动、反馈与来源证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/ry180_motion_debug_20261030.json)。以下为此前记录，其中统一修改状态／动作的世界坐标候选与本次动作侧候选分别记录。

**2026-10-30，已尝试用户提出的漏补Ry180°修复，候选未安装。** 构造`T_candidate=T_original·Ry180°`，保留原基座位置、关节符号和零位，状态输入与动作逆变换使用同一候选。265份保存状态全部被映射为工具朝上，工具接近轴的世界Z分量为+0.918至+0.984；策略末端Z由原1.003–1.014m变为2.134–2.145m。按已有674mm肩高，代表姿态相对金属桌面的末端高度由103.8mm变为1244.2mm。单独补此旋转与当前安装／姿态关系不一致，活动坐标配置保留。

冻结旧动作的数学换算确实把平均X／Z目标从−19.53／−12.96mm变为+19.53／+12.96mm；该项仅为旧预测的候选坐标换算，候选输入下没有重新推理。本轮未启动电机、新控制帧0、新推理0。试验见[Ry180候选记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/ry180_candidate_trial_20261030.json)。抓取尚未完成。以下为此前记录。

**2026-10-30，180°坐标方向核对完成软件与记录检查。** 核对7轮保存数据中的265份模型状态、937个策略目标，真实执行快照与当前`native_targets`函数一致。π世界→机械臂基座旋转为单位矩阵，编译URDF的`world`→`openarm_left_base_link`安装关节RPY为0；给定动作的XYZ转换最大误差2.17×10⁻¹⁶m，记录目标重算差0。六个正负轴方向在18个保存姿态中全部保号，未发现输出转换额外旋转180°或XYZ反号。观测状态回算差0，观测与IK的FK矩阵最大差6.66×10⁻¹⁶。

配置确有一个TCP→策略EEF的180°工具旋转，轴为`(1,0,1)/√2`，其作用是交换X、Z并反转Y；工具平移为0。在当前世界增量约定下，它对同一动作的目标换算可消去，937个记录目标的对应重算差0。前后与上下同时反向对应绕Y轴180°，该旋转当前未配置。按现有674mm肩高与代表姿态，直接补Ry180会把同一末端的名义台面高度从103.8mm变成1244.2mm。世界轴对齐的来源仍为“轴平行假设＋手工平移”，没有独立旋转拟合，物理注册是否遗漏安装旋转尚未得到独立确认。本轮未修改坐标、未做新推理、未启动电机。见[坐标核对及数据哈希](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/frame_half_turn_audit_20261030.json)。以下为此前记录。

**2026-10-30，任务参考跟随窗口已删除。** 按用户要求删除任务层`reference_lead_rad`：规划器使用`None`，不再计算相对实测角度的0.5°／0.75°位置窗口。任务下发路径同时移除VectorGuard的0.75°参考误差停机、J2Driver的0.005 rad参考误差停机；参考误差保留为记录，不参与上述拒绝。111项离线检查通过，包括超过旧窗口的参考连续制动，以及实测扭矩和关节位置越界仍被拒绝。本轮控制帧0，没有替换成新的参考相对角度阈值。

当前保留注册关节范围、既有J2组件实测位置／速度范围、实际编码输出预算、实测反馈扭矩、下发速度、无进展、反馈时效和看门狗检查。J2组件参考范围仍为±0.25°、实测范围±0.5°；本轮未改为全行程驱动。现场确认的向下／远离问题仍未修正，抓取未完成，电机保持停用。AutoDL项目下本次只查到`checkpoints/fullft-seed42/299999`，当前配置为`pi05_libero_all40_full`，未更换策略模型。见[删除记录与保留项](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/task_reference_window_removal_20261030.json)。以下为此前记录。

**2026-10-30，按用户要求修改阈值并继续抓取；现场确认运动主要向下或远离瓶子，抓取未完成。** 任务模型负载阈值改为既有输出预算的100%，固定历史残差保留为诊断；J1模型检查上限3.00 Nm。六个非J2轴参考跟随窗口由0.5°改为控制器已有0.75°，J2保持组件0.25°窗口。固定关节／组件范围承担完整刹停检查，每段未来100毫秒参考仍受当前跟随窗口约束。补偿后的设备命令在既有范围内饱和并反馈给承载控制器；J4下界保持0 rad。实际输出预算、反馈扭矩停用值和100毫秒时效限制沿用原值。

同步修复了慢周期之后读取上一批MIT回复的问题：同一接收器最多等待10毫秒收齐本批八轴回复，保留真实内核时间戳，不补发状态查询。109项离线检查通过。J4边界修正的保存数据重放中，原203个向量字节一致，失败补偿目标−0.000399 rad现编码为+0.000191 rad，原3.5 Nm输出预算和0 rad命令下界均保留。

本轮按修改后的准备记录共续跑6轮真实π，另有1次使能前模型连接失败、控制帧0；Windows→AutoDL转发已恢复。6轮均在接近阶段终止并确认八轴停用，夹爪均未闭合。最后一轮2.024秒、10次π响应、1,576包，结束原因为当前反馈下无可行连续参考，回程未完成。该轮100行原始预测中95%的X、88%的Z为负；用户现场确认“主要向下或远离瓶子”。使用同一保存输入做6次台面参考对照、4次准确目标描述对照，输出仍主要为负X／负Z；这些对照没有执行电机动作，原坐标映射和任务文字保留。当前电机停用，实际抓取未完成。

本轮证据、逐轮终止原因和原始目录见[阈值修正与续跑记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/threshold_corrections_grasp_20261030.json)。原始准备、授权、图像、动作、日志及无电机对照留在Ubuntu的`runs/red_plastic_bottle_20261030_v2`至`v7`；7份所有者事件链核验通过。以下为此前各轮的当时记录。

**2026-10-30 14:50，本次红色塑料瓶抓取已执行，停在接近阶段。** 当前任务已接入同一执行器的接触支路：π驱动臂部接近，静止后等待现场对准确认，再由新鲜π闭合意图进入已有接触监督，保持后卸力、张开并回程。68项相关离线检查通过，另用实际SDK编码复核6项抓取用例；本轮现场启动前已确认有人观察、路径清空。

本轮真实π执行10.043秒，38次响应、35次缓冲准入、2,816个MIT控制包；J1／J3／J7策略阶段编码器峰峰值4.175°／5.530°／4.568°。J1未来模型负载1.032050 Nm与历史残差1.530559 Nm合计2.562609 Nm，超过原85%输出预算储备阈值2.550000 Nm，触发停用。已用保存的动作和反馈离线重放复现该触发。场景距离继续按`diagnostic_only`记录，本次停机原因为负载储备检查。八轴最终状态均为0；夹爪未闭合，接触保持及回程未执行完成。未自动重跑。

结果见[本轮证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/red_plastic_bottle_attempt_20261030.json)。完整准备、启动授权、相机输入、动作及执行日志留在Ubuntu的`pi_left_continuous_policy/runs/red_plastic_bottle_20261030_v1`，两条事件哈希链核验通过。接触实现见[抓取流程](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/grasp_task.py)。下方为各轮发生时的记录。

**2026-10-30：任务入口的旧微动配置已撤下。** 删除任务层额外的0.25°/秒限速及0.1°暂停／0.05°恢复调度，任务参考直接采用既有下发速度上限：六个非J2轴1°/秒，J2沿用组件0.25°/秒。原输出、时序和机器人保护继续执行。旧`prepare-active-runtime`、`verify-active-runtime-offline`和`run-active-runtime`命令已移除；独立9秒测试配置已删除，原运行准备记录中的配置副本保留。机器人端已同步，65项相关离线检查通过，本次未启动电机。

**前期文件整理：** 58个无代码／文档引用、仅含源码和脚本的旧传输包已按用户要求移至`retired_source_packages_20261030`，暂不删除；逐包核对移动前后SHA256。已清理59个可重新生成的字节码缓存及13个空缓存目录。清单与处置记录见[本次整理记录](D:/Experiment/autodl-openpi-control/docs/pi05/CLEANUP_20261030.json)。现有执行器依赖的展开源码和历史实测记录保留。

上一轮现场反馈为“电机几乎没动”。原176个策略周期中J1／J4分别暂停150／132拍，编码器模型计算的末端最大位移约2.288mm；这是本次撤下任务微动配置的依据。下方保留原运行和软件验证记录。

**本轮电机测试已完成（2026-10-29 23:56，北京时间）。** 修正后的任务入口从当前姿态完成9秒实时π测试：43次真实响应、4,984个MIT控制包、176份策略阶段反馈；最大臂轴跟踪误差0.139802°。J3／J5／J7编码器峰峰值约1.158°／0.437°／0.284°，与变化策略参考同向的实测位移通过独立核对。28个控制向量记录场景距离阈值不足，桌面模型下界最低34.963mm，原36mm诊断阈值差额约1.037mm；流程正常完成回位及八轴停用，CAN错误0。最后停用反馈时间23:56:27。夹爪按本轮配置保持开口，现场运动效果待用户反馈。结果见[本轮精简审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/scene_distance_motor_test_20261029.json)。完整准备、授权、图像和原始执行记录留在Ubuntu的`pi_left_continuous_policy/runs/scene_distance_motor_test_20261029_v1`，本轮仅执行一次。

**2026-10-29职责修正：场景距离诊断与π视觉策略分开。** 场景模型用于执行器侧估计机械臂与桌面、立柱及瓶子的距离；checkpoint输入为双RGB、机器人状态和任务文字。任务运行范围现绑定`scene_distance_role=diagnostic_only`，桌面／立柱／瓶子距离及原阈值差额写入执行记录，不再由这些估计值触发停用。自碰、右臂保留区、关节范围、速度／加速度、负载、电机输出和时序检查继续执行。`--scene-context`保持可选，场景补量和相机外参精化不作为π视觉输入接通的前置项。63项相关离线测试通过，包含第29步桌面下界35.970mm的诊断记录及SDK编码检查。实现见[距离检查](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/runtime_model_guard.py)、[任务范围](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/task_configuration.py)和[审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/audit_active_runtime.py)。本次为软件修正，未启动真实电机。

完整假设备核验：9秒任务、39次模拟响应、6,152包独立解码、回程及停用通过。测试注入桌面下界35.970mm与场景间隙−1mm，768个参考向量记录阈值不足并继续流程；未提供`--scene-context`。验证日志保存在Ubuntu现有工作目录的`runs/scene_distance_decoupling_20261029_v2.log`。首次临时测试入口因多进程无法导入标准输入脚本而失败，修正测试入口后完成上述核验；原日志保留。

下方保留各轮执行的结果与当时待办。

**当前第29步（2026-10-29）：已从当前姿态直接执行，现场反馈“没看到，原地颤抖”。** 约47.5秒真实策略、232响应、8,720控制包；桌面余量检查触发停用，八轴已确认关闭，回位未完成。最大臂轴跟踪误差0.148°；有效策略中91.4%要求X负向、86.2%要求Z负向，末端名义FK主要后退约30mm。固定工作姿态不再作为必做前置，控制程序与输出没有修改。下一项复用本轮记录核对checkpoint与真机观测／状态／动作约定，以及任务速度调度。见[本轮结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DIRECT_BOTTLE_TASK_RESULT_20261029.md)。

**当前待办，以此处为准：**

- [x] 通用任务入口、瓶子场景与真实π接入。
- [x] 当前姿态直接实际执行一轮，保存失败与“原地颤抖”反馈。
- [ ] 复用本轮232份模型输入／动作，核对相机、世界坐标、工具姿态和训练接口的对应。
- [ ] 离线核对任务速度与误差调度，形成具体修改；不以扩大硬停阈值替代方向修正。
- [ ] 修正后进行有任务方向的实际接近，再接触保持／释放。

本轮已停用，不自动再动。旧工作姿态准备段改为可选；下方保留历史进度与当时待办。

---

**当前第28步（2026-10-29）：瓶子观测与场景已接入通用任务入口。** 新视角可同时看到红盖瓶和夹爪；3次真实π响应、30行动作、3项新增用例及当前起点模型检查通过。木台／瓶子场景数据与33份运行源码已绑定，本轮电机控制帧0，最后查询八轴停用。当前TCP高107.8mm、台面高165mm，下一项为台面上方的工作姿态准备与策略接近。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/BOTTLE_SCENE_INPUT_RESULT_20261029.md)和[本步状态](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_28_bottle_scene_20261029.json)。

**当前待办，以此处为准：**

- [x] 通用任务入口及正常／中断回程的软件整合。
- [x] 当前瓶子双相机、状态、真实π和名义场景接入。
- [ ] 规划并接入台面上方的工作姿态准备段及回程。
- [ ] 具体路线和当前现场确认后，执行实际策略接近并记录任务进展。
- [ ] 对准后接入接触保持、释放及任务结束。

复用已完成的J2、夹爪和原调试结果；后续按同一任务入口推进。本步场景采用名义几何，原状态／动作坐标映射保持原值。

以下保留各步当时的进度与待办。

---

**当前第27步（2026-10-29）：通用任务入口软件与假设备整合通过。** 任务配置已接入同一观测、π缓冲、连续参考和CAN执行器；六个非J2轴参考范围读取注册模型，J2沿用组件操作范围。原6秒／±0.5°入口归入调试配置。10项新用例、6项受影响时序用例、9秒正常任务和输入中断回程通过；正常流程39次模拟响应、168行动作、6,168包，输入中断流程复核2,480包。当前瓶子配置为接近阶段、夹爪保持开口。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/TASK_ENTRY_RESULT_20261029.md)、[任务文件](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/task_bottle.json)和[本步记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_27_task_entry_20261029.json)。

**当前待办**

- [x] 从调试配置拆出任务入口，复用同一机器人操作配置与底层控制器。
- [x] 接入任务文字、时长、夹爪保持／空载意图及回程行为。
- [x] 完成正常任务、输入中断回程和独立字节／实际发包时刻核验。
- [ ] 接入瓶子当前场景与当前停用姿态，生成任务入口的实际接近方案。
- [ ] 确认现场后执行接近阶段，并记录实际运动和瓶子相对变化。
- [ ] 将物体接触保持和释放接入同一任务流程。

当前入口：`prepare-task-runtime` → `verify-task-runtime-offline` → `run-task-runtime`。本轮完成软件与假设备核验，真实CAN控制帧0。职责与复用范围见[执行层说明](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/README.md)。

以下为历史记录。

---

**当前第25步（2026-10-29）已结束：数值与独立审计通过，现场仍看不到明显动作。** 24份观测/24次真实π响应、91个有效拍（上轮19）、3,328个MIT包；J5同向变化约0.219°，最大臂部跟踪误差0.149°满足原0.25°，已回位并确认八轴停用。RTT平均203ms、观测到响应平均289ms。用户反馈“动作太小了，看不到”，因此不记为可见任务运动/抓瓶完成，现场完整资格也未确认。许可已消费，不自动重试。见[本轮结果与明确边界](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/SUPPLY_SCALE_HARDWARE_RESULT_20261029.md)和[范围/现场反馈记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_25_supply_scale_hardware_20261029.json)。

**下一项：任务级范围规划。** 复用本轮已存观测/动作，离线核对原始策略位移、任务参考包络/速度/窗口及负载、碰撞、启动与回程，形成可审阅方案后才扩大真机范围；不再重复同范围6秒、启动/J2/夹爪组件或标定测量。以下各步为保留历史，不作为当前待办。

**第24步软件处理已完成（2026-10-29）。** 已按模型需求采集最新观测、启用原worker支持的deflate无损压缩，并绑定v2局部保持补偿及更完整的原进展监督。44项相关检查、3,136包零差异基线、候选完整原时钟编码及预算/限速检查、24次模拟请求/3,728包独立假联调通过。本步未打开真实CAN/相机/模型或使能电机；负载减少约39%不等于实测延迟改善，19个历史有效拍未改写为更多。见[实现、证据和边界](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/SUPPLY_SCALE_FIX_20261029.md)。

第24步的独立真机复验已在第25步执行结束，结果见顶部；以下为当时的接续记录，不能据此重复发起。任务级位移与瓶子接触仍未完成。

**第23步已结束（2026-10-29）：启动修复真机通过，整体实际跟随失败。** 完整真实π流程、回位与八轴停用已完成；18响应、3,136包。用户“几乎没动”，117拍只有19拍有效、实测臂轴最大一个编码步0.0219°，严格资格仍false。原本地100ms/源龄/预算和全部保护未改，没有超时故障；旧启动交接不再是待修项。见[本轮结果与证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/STARTUP_EPOCH_HARDWARE_RESULT_20261029.md)。

当前只按此顺序接续：

1. [ ] 用本轮保存的107份输入、18响应和时戳，核对采集/传输/排队预算及保持像素/时间戳一致的无损减载；本次源到响应平均449ms，接近原500ms有效推进截止年龄，不能改旧预测时间戳冒充新鲜。
2. [ ] 用本轮19拍与原输出预算，离线核对参考/承载补偿的可执行位移尺度；本次补偿已生效，但实际未跨两个编码步。不能只放宽验收或增加发包。
3. [ ] 有可核对的改变后才独立复验真实跟随，通过后推进任务轨迹范围/速度及瓶子接触。当前许可已消费，不原样重跑同类6秒，也不重做已通过启动、22项/131项旧回归、J2/夹爪硬件或标定。

下方第22步“待启动复验”已由本轮完成；整体跟随和抓瓶仍未完成，历史失败记录保留。

**第22步已完成（2026-10-29）：使能前旧帧交接修复及22项软件检查通过。** 仅修改`native_can.py`，过滤范围限于停用且未预载/使能的新内核时间戳屏障；活动100ms门限、64帧上限和其他保护未改。原104ms失败时序已复现并对照修复，所有I/O为替身，本步没有真实CAN/相机/模型请求或电机使能。见[第22步修复与证据](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/STARTUP_FEEDBACK_EPOCH_FIX_20261029.md)。

当前顺序：先用当前停用姿态绑定新31份程序，完成一次独立有界真机复验；确认实际跟随与原回位/停用标准后，再做任务轨迹的范围、速度和承载适配，随后瓶子接近/接触。旧许可已消费且源码哈希不符，不能复用；不重跑131项旧回归、夹爪/J2硬件或相机标定。下方第21步“待修旧帧”已由本步软件完成，真实通过仍不可勾选。

**第21步已结束（2026-10-29）：使能前约104ms反馈过期，未进入运动。** 模型和转发已恢复到新AutoDL43431；使能/MIT/策略请求均0，独立看门狗停用24包，后续24份只读反馈确认八轴全停用及CAN健康。原运行`STOP_UNCONFIRMED`未改写，不自动重试。下一项先修仅停用阶段的新时间戳屏障：过滤旧socket帧后有界等待全八轴新回复；用保存失败和针对性软件用例核对，活动100ms门限及原保护不变。之后才独立绑定一次真机跟随，不重跑131项/旧组件或测几何。见[失败结果与精确接续点](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CONTINUOUS_FIX_HARDWARE_RESULT_20261029.md)。下方第20步的真机待办需先完成此新增交接修复。

**当前第20步（2026-10-29）：连续执行层修复完成，软件验证通过。** 新鲜块有效策略拍数35→84，连续微参考补偿已接入，边界刹车与误差暂停冲突已修复，弱成功判定已收紧。131个不同用例通过；397向量原字节重建无差异，最终48项相关回归、完整假运行及3,680包独立审计通过。本步CAN/相机/真实π调用和电机使能均为0，原预算及保护保留。见[第20步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CONTINUOUS_EXECUTION_FIX_20261029.md)。

当前仅有三项顺序待办：

1. **修复后真机跟随核验**：复用全部旧组件结果，用当前停用姿态绑定新源码/scope及现场条件；必须出现与变化的策略参考同向的实际位移，并满足原跟踪、回位、稳定和停用标准。旧许可和历史姿态不可复用，本步尚未进行。
2. **任务级连续轨迹适配**：实际跟随通过后，按接近任务规划足够的范围、速度和承载；原≤6秒/±0.5°有界资格范围不能覆盖抓瓶，不再反复用同一小动作当任务进展。
3. **瓶子接近与接触**：任务路径与观察条件就绪后再进入，当前尚未抓取；无需因本次执行层修复重测棋盘、底板、水瓶XYZ或重做夹爪/J2旧验收。

以下逐步记录保留原样，接续顺序以本段及第20步报告为准。

**当前第19步（2026-10-29）：直接真机π运行已结束；有效位移验收失败，后续只做软件接续。** 24次真实响应/3,184包、回位和八轴停用正常，用户“正常，但是手臂几乎没动”。独立运动归属未通过，不能采用runner的弱`passed=true`作为完整资格。原生平移目标中位18.86mm，参考TCP仅变化1.58mm、实际编码器FK约0.0526mm；38消费行因源龄转制动，J3/J7暂停、补偿全零，累计包络未到边界。下一项按[本轮结果第3节](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DIRECT_POLICY_RESULT_20261029.md)离线修连续补偿准入、块接续和运动结果判定；不再测量或重复相同6秒/旧组件。AutoDL、转发保持运行，完整抓瓶和新外参资格仍未完成。本轮许可已使用，不能自动复用重试。

**当前第18步（2026-10-29）：已建立官方底板参照候选并完成当前视角检查；完整精度未通过，未发布。** 用户实测底板250×190mm已确认，停止追加尺寸。新D436外参不在已通过的π输入/控制链中，不再作为有界电机策略测试的前置条件，也不强制另做“能力评估”。当前停用姿态的原≤6秒非接触计划已离线绑定；现在需恢复AutoDL49138连接并确认本轮具体范围/现场条件。若目标是完整抓瓶，下一项是任务运动范围、速度与承载的计划化适配，不重做相同6秒组件连通。详见[必要项复核与接续方案](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/BASE_REFERENCE_AND_POLICY_READINESS_20261029.md)。下方第17步“全部精度完成后才需要π”的历史排序不再沿用；外参失败事实和深度避碰拒绝规则保持。

**当前第17步（2026-10-29）：精化分析与近距棋盘核对完成，外参发布尚未完成。** 已修正视觉原点20.5mm及7×5旋转生成布局；三帧22/24/20交点、RGB/深度中心差2.83–2.98mm、留出交点0.22–0.31px。两个局部精化候选因独立检查/触边失败而拒绝，10mm标准保留。下一项P2b.3c.4先确定基座固定实物参照，再重建当前固定视角外参；手持板安装关系未知，不能代替基座。近距采集、尺寸167mm、旧组件验收直接复用，不要求水瓶XYZ；现在无需π。见[报告、核验与接续清单](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/REGISTRATION_REFINEMENT_REVIEW_20261029.md)。

**当前第16步（2026-10-28）：名义相机→左臂变换已建立，独立精度尚未通过。** 最终视角四个底板角真实可见，A/B/C求解、D留出误差4.135mm；图像求姿态重投影0.132–0.173px。三帧臂部核对及精确视觉三角网格中，腕部95分位仍约13.2mm，超过本次10mm诊断标准；29项CPU测试/独立审计通过不等于标定合格。候选明确`validated=false`，未装入活动控制器。最终286份查询确认八轴停用、控制/π0，原27份控制源未改。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CAMERA_REGISTRATION_REVIEW_20261028.md)和[范围记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_16_camera_registration_20261028.json)。下一项只复用保存数据精化和误差界验证；不重复电机验收、不要求水瓶XYZ。当前相机已改变，旧视角记录均保留为历史，不能混用外参。

更新日期：2026-10-28，北京时间。入口：[PI05_START_HERE.md](D:/Experiment/autodl-openpi-control/PI05_START_HERE.md)。查找资料：[文件索引](D:/Experiment/autodl-openpi-control/docs/pi05/FILE_INDEX.md)。

## 1. 目标与当前断点

**第15步最新接续：真实深度观测完成，尚未完成机器人坐标自动避碰。** D436 SDK2.57.7已装入独立目录，5秒采集55组、三份原生RGB-D点云；相机坐标占据体素13,891/14,803/14,675，12项纯CPU测试与3,000点SDK反投影/全Z值/体素审计通过。采集后23份状态确认八轴停用、CAN健康，真实控制/π请求0。当前缺少完整相机到机械臂外参，门控明确拒绝；没有把厂家深度→彩色外参或ZED安装宏当作D436→机械臂外参。见[报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DEPTH_ENVIRONMENT_REVIEW_20261028.md)及[本步范围记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_15_p2b_depth_input_20261028.json)。下一项P2b.3c外参注册/可观测性，继续软件推进，不要求人工瓶位。高分辨率图中另一只红盖瓶作环境对象，目标继续为原红色瓶身标签的空瓶；新默认描述已细化但本步未再推理。

**第14步当前状态：按用户要求改为纯视觉任务输入。** 新默认提示只有`Grasp the upright empty red-cap water bottle.`，不再输入瓶距、台高或瓶子XYZ，也不以手填点方向判定“识别是否成功”。用户已调整主视角，真实输入确认红盖瓶清楚可见；3/3真实π响应、30行完整核销/15行shadow消费、独立审计通过，103份反馈确认八轴停用，MIT/使能/停用0。[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P2B_VISUAL_INPUT_REVIEW_20261028.md)、[完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_14_p2b_visual_input_20261028.json)。此前补量距离的追问撤下，无待答瓶位问题。下一项P2b.3由软件接入视觉/深度环境约束及任务包络；不能把本次输入通过写成对象识别或抓取成功。以下第12/13步为先前事实，原P1c有界合格不改写。

最终目标是“实时观测 → π0.5 预测 → 连续臂部和夹爪动作 → 实际反馈 → 新观测”的任务闭环。当前瓶子任务先做到**台面夹持、保持、释放、回程**；没有抬瓶授权或实测成功证据。

用户明确要求：不要重复已完成的测试，不要每到一个新姿态就手动调参，也不要把二十分钟的慢速硬件验收当作正常策略 episode。

**2026-10-28 20:38最新状态：P1c本次空载非接触有界真机资格已完成。** v11实际105活动观测、24真实响应、240行全部核销/78消费、3,280包；最大臂轴跟踪0.126104°满足原0.25°，J3/J5与策略参考同向的实测位移达两个编码步，稳定回位和八轴停用通过。独立审计及用户“方向和停止正常，未见异常”共同确认。详见[本轮结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1C_RESULT_20261028.md)和[完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_12_p1c_qualified_20261028.json)。本轮结束，不自动再动；不重做相同6秒、旧标定/组件或35°路线。下一步先复用本轮文件分析任务方向和可执行工作区，再决定P2任务包络/P3接触方案；未完成抓瓶。0.5°候选曾被自动审核拒绝并撤回，本轮始终按0.25°。

**第13步最新接续：P2任务进展离线分析完成。** 239项原输入、117拍精确重放差0、6图逐像素及独立FK/方向核验通过。78行缓冲消费中41行因原100ms未来余量转制动，有效臂参考37行；旧名义场景下33行背离瓶子。当前参考盒TCP位移上界21.97mm，旧名义中心距起点274.7mm；延长同范围无法完成接近。模型实际给出159/240闭合意图，夹爪有效准入28行闭合，短窗口及反向轨迹只产生很小行程，不能写成无闭合意图。主视角目标身份/可见性尚待用户确认，见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P2_TASK_PROGRESS_REVIEW_20261028.md)。下一项P2b任务输入和任务包络适配，保持停用、不重复P1c；本轮新采图/推理/动作0。

旧瓶子执行器使用预设接近路线，只接受末尾的π夹爪意图；其三次试验均在途中停止，未进入接触阶段，失败记录保留。新P1c已实际执行连续六维臂部策略，但范围仅为非接触小动作，不能将其当作瓶子任务成功。

旧微动作执行器取第 0 行，将臂部增量再乘 0.005–0.02，并在很小包络内求解；它已证明链路连通，不能作为完整任务执行方式。

## 2. 已完成，可直接复用

- [x] Ubuntu SSH、CAN1、双相机、AutoDL 推理及链路曾打通；恢复会话时只核对是否在线，不重装整套环境。
- [x] 官方关节零位标定已有。用户确认之后没有拆装或修改零位。
- [x] 任务/工具坐标约定、夹爪粗略全行程间距映射已建立；不等于外部测量的高精度 TCP 或手眼标定。
- [x] 单夹爪空载“闭合 → 全开 → 闭合”及限定到位保持通过。
- [x] 新夹爪控制方式的软件接入、J2 独立 +0.25°往返与保持通过。
- [x] 三轮受限策略微动作、自动回位、收爪、八轴停用及现场观察通过。
- [x] 标准双臂立柱、桌面、右侧保留区、平台与瓶子等已有碰撞建模工作。
- [x] checkpoint 动作约定已核实：10×7、20 Hz、六维末端目标增量加夹爪动作，服务端已反归一化。
- [x] `rolling_shadow.py` 已实现完整动作块保存、逐行消费、尾段替换、过期/重复拒绝与耗尽处理；6 项纯软件测试在 Windows、Ubuntu 通过。
- [x] 已复用 5 次真实瓶子预测，共 50 行，完成原生动作尺度和旧限速局部 IK 诊断。没有为此重新采图、推理或运动。
- [x] P0.1：确定唯一新入口及组件来源，冻结已通过计划的 89 个源码文件；含计划、原始总结等共 95 项核对通过，7 项基线故障测试通过。此项只完成来源确定，组件的连续运行接入仍待后续 P0。
- [x] P0.2：观测生产者/冻结异步客户端→滚动缓冲的软件接口已接通；22项测试、真实记录回放及本地协议检查通过。随后P0.4c已补齐新鲜双相机/真实查询状态→AutoDL→缓冲的只读在线验收。
- [x] P0.3：六维末端增量到七关节连续参考的软件转换已完成，12 项新数值测试及 7 项入口回归通过；848 步历史反馈回放与独立连续约束审计通过。15 行策略均受诊断限值约束，不能据此认为真实原生动作已能跟随。
- [x] P0.4a：离线参考→冻结控制组件→真实 SDK 编码链完成；23 项本步测试、848 组控制向量及 6,784 个包的独立解码审计通过。没有发送帧；冷启动、实际所有者/看门狗生命周期和在线联调仍未完成。
- [x] P0.5：持续空载夹爪意图已接到同一条编码链，41项本步测试及848组历史编码回放通过；相同意图不重启/续期，显式零动作与反向先制动。物体接触仍需独立监督器与验收，不能作为空载端点成功。
- [x] P0.6：模型原值→缓冲→参考→夹爪事务→SDK编码→历史反馈的离线记录已贯通。32项本步测试通过，50行预测去向完整，3,461条事件可按来源查询；“已编码/已发送/实际达到”分别记录，未执行新动作的到位事实保持未知。
- [x] P0.4b.1：唯一所有者、冷启动过渡、正常回程/故障停用、独立假看门狗和有界异步记录已在假设备整合；Ubuntu 78项测试、Windows 9项服务测试通过。真实适配随后在b.2补齐，不能把假设备结果当作真机运行资格。
- [x] P0.4b.2：真实SDK/NativeFeedback与只读权限已绑定同一正常所有者；103项软件测试、9,112包字节检查及真实只读预检通过。134份反馈，最大发布年龄8.38ms、J2位置范围0；1,080帧查询，控制帧0。真实带电生命周期/节拍仍需P1。
- [x] P0.4c：真实新鲜双相机/状态→原checkpoint→滚动缓冲完成；5次响应、50行去向完整，21行消费/29行丢弃，独立事件重放和131份反馈哈希链通过。修正尾块退出条件后的24项相关回归通过，控制帧0。
- [x] P1a：复用上述21行与45个实际tick完成连续参考、扫掠/误差/参考制动包络、名义动力学负载和理想支持SDK字节检查。修正参考覆盖空档；5组完成、1组约束拒绝，3°/秒制动碰撞不合格，不能把最外层检查完成当作硬件通过。
- [x] P1b：向前参考接入实际控制组件，计划化reference/wire限速、连续模型门控、原持续夹爪和活动世代接通；以最后实录姿态规划启动/承载及解析回程，新运行计划独立哈希。124项软件测试、两份完整假设备运行、5,360包独立审计通过；真实物理资格仍未通过。

边界：P0软件链和真实只读在线联调已完成；原生连续动作跟随、真实带电生命周期及物品接触仍未验收。本轮消费21行只代表shadow缓冲去向，未生成实际运动；旧600ms准入和本轮约206ms模型往返均不能自动成为真机运行资格。

## 3. 按顺序推进的待办

### P0：完成连续策略执行的软件集成

- [x] **P0.1：确定唯一入口和源代码基线。** 固定使用 `pi_left_continuous_policy/main.py`，已选择既有 CAN 唯一所有者、J2、夹爪、看门狗及反馈组件并绑定哈希；组件实际运行集成仍在后续项中。初始版本为只读核对，后续命令见环境表；不调用旧 `Mission.run()` 或瓶子预设路线。见[实现说明](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/README.md)。
- [x] **P0.2：接入生产者（软件完成）。** 双相机/唯一所有者反馈文件生产者、不可变快照及冻结异步客户端均已接到滚动缓冲；身份与原时间戳贯通。真实记录和模拟协议验证后，P0.4c已补齐真实新观测在线联调，见第2/9步。
- [x] **P0.3：转换连续参考（软件完成）。** 原生六维末端增量→世界/工具变换→有界微分 IK→七关节连续参考已接通，夹爪意图独立输出。19 项本步测试、848 步真实历史反馈回放通过；未新增统一动作缩放。该参考生成提案不是已执行的控制轨迹，真实跟随、SDK 量化、时钟和底层插值仍待 P0.4/P1。
- [x] **P0.4a：离线底层控制集成。** 因果参考时钟、持久承载支持、J2、原输出/进展保护及真实 SDK 编码已接通；只输出审计字节，不打开 CAN。23 项本步测试及完整回放通过；本步8号为占位，后续P0.5已接入持续夹爪计算。
- [x] **P0.4b：执行器运行层软件集成。** b.1假设备生命周期、b.2真实CAN适配及只读预检均完成。此勾选仅表示软件与查询链路完成；真实冷启动、控制回复节拍、看门狗后备停用、回程和跟随资格必须在P1/P2验证。
- [x] **P0.4b.1：离线生命周期/唯一所有者。** 假设备已接通冷启动、原生参考、SDK编码、受控回程、停用确认、独立进程看门狗及有界记录；78项Ubuntu测试和9项Windows公共服务测试通过。实际CAN打开/发送均为0。
- [x] **P0.4b.2：真实CAN适配与只读预检。** 冻结NativeFeedback、SDK发送、撤销发送资格、独立后备停用和记录失败路径均已做软件绑定；正常反馈/发送复用同一个SDK所有者。103项测试、9,112包字节检查及3秒真实查询通过；模式均为MIT、状态均停用、总线健康，内核源时间戳未改写。控制回复无查询分支及后备停用只做替身I/O验证，真实运行资格在P1。唯一入口新增`preflight-can-readonly`，仍无带电命令。
- [x] **P0.4c：真实在线联调（只读范围完成）。** 最终33份实时观测中选取5次新请求，正确checkpoint返回5份10×7动作，21行不重复消费、15行替换、14行过期，50行全部记账。模型在途时缓冲仍tick，末尾无在途请求或未消费候选；131份八轴停用反馈、1,056帧纯查询和独立源身份/哈希/时序/缓冲重放通过。原61项组件证据复用，新增2项结束边界测试后24项受影响回归通过；没有电机使能或运动。详见第9步。
- [x] **P0.5：离线持续空载夹爪意图。** 已复用冻结的端点时钟、增益和到位状态；相同意图不因每个50ms动作重启行程，零动作/反向先制动，不重定位到反馈。41项测试、848组/6,784包审计通过。带物接触入口明确拒绝，不能将夹住或卡住冒充空载到位；实际接触监督器的集成与资格仍在P1。
- [x] **P0.6：离线贯通执行记录。** 原始观测/响应、逐行去向、参考/夹爪、SDK字节和可用反馈已关联，32项测试及50行/3,461条事件通过。后续P0.4b已接有界记录与所有者生命周期，P0.4c补齐真实查询/模型/shadow记录；实际运动提交和到位仍待P1/P2，不能从观测或缓冲消费推定。

**P0完成范围：** 历史离线预测→参考/控制编码及假设备生命周期、真实双相机/查询状态→模型→缓冲均有独立证据；不是仅取第0行。P0.4b是软件与查询绑定，P0.4c是只读联调，均不代替实际连续运动资格。下一项P1完成前不能开始P2。

### P1：验证连续运行能力与具体真机范围（本次P1c正常流程已通过，扩大范围另验收）

- [x] **P1a：记录范围的数学轨迹、模型负载与扫掠。** 复用`runs/p0_4c_live_20261028_v3`，只处理原21行/45tick，另29行不补发；六组诊断、54项测试、13,384包独立审计完成。SDK计算为明确标注的理想支持，实际Bridge/夹爪带电链留在P1b。见第10步及[报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1_REVIEW_20261028.md)。
- [x] **P1b：实际控制器与启动/回程离线适配。** 向前100ms参考已接原Bridge/J2/PersistentGripper/SDK，参考0.5°/秒、SDK上限1°/秒且J2不变；原输出/时效/进展保护保留。每步未来扫掠/参考制动证明再留2mm，以最后记录姿态保持和回程，新计划独立哈希、旧授权不能覆盖。两种时钟均完成假运行，124项与5,360包审计通过，详见第11步。实际启动/承载并非通过：假夹具强制保持前8秒。
- [x] **P1c软件：活动所有者在线编排。** 同一owner邮箱/会话/正世代→既有双相机→异步worker/Ingress→单槽交接→唯一控制线程缓冲，原始源时间贯通。157项回归、完整模拟负载与独立来源/每行动作/SDK字节审计通过，旧generation0记录不提升。
- [x] **P1c本次有界正常流程真机资格。** 28份程序冻结、199项回归及完整软件审计之后，v11实际运行/独立审计/现场观察通过。原承载→最多6秒真实π→回位稳定停用，总生命周期22.045秒，硬上限40秒，最大臂轴误差0.126104°对原0.25°。只有本次空载无接触姿态/范围合格，完整记录见第12步。
- [x] 本次实际起点冷启动、MIT控制回复与查询分离、控制周期及正常回程/停用通过。3,280控制包、8使能/24停用，总线健康，控制期间没有插入状态查询；正常结束未触发看门狗。禁止直接启动旧路线或把此项当作故障后备已验收。
- [ ] 故意注入通信失联/看门狗后备停用的物理资格仍未完成；软件故障回归可复用。不为测试故意撤掉无托架机械臂的承载。
- [x] 本次当前姿态空载承载/跟踪正常范围有实测证据：J2最大误差0.025771°，七臂轴均满足0.25°，原输出保留。更大工作区的摩擦/负载/跟随不能外推；接触分支仍独立，禁止每换姿态临时调参。
- [x] 评估原生OSC目标与限速的关系：本轮0.25/1/3°/秒理想候选最大TCP位移约0.86/6.07/17.17mm，任务速度投影中位数约1.4%/10.7%/29.8%。旧0.25°/秒仅适合慢速诊断，不能把OSC目标等同于50ms必须达到或任意提速/加力矩的理由。
- [ ] 为一段具体工作区确定可用速度、加速度、负载和偏差范围，记录模型假设与余量。旧 0.25°/秒限速不能直接承担正常 episode；新速度也不能未经验证就写成“已部署”。
- [x] 记录数据层端到端时序及离线规划重叠：使用P0.4c本轮源观测至响应266.95–353.16ms、均290.94ms；策略600ms/反馈100ms不变，21行中10行因后续100ms余量不足转制动。参考覆盖23处空档已修正；实际电机周期仍需下一项核验，不能从CPU分析耗时推出实时资格。
- [x] 明确预测晚到、断线、耗尽、旧会话/世代、反馈超时、输出饱和、无进展和碰撞不合格的处理；故障表见P1报告。相关软件保护回归通过；不改时间戳、不自动重试，物理失联停用仍未验收。
- [x] 记录路径的连续扫掠、平台/立柱/瓶子/右侧保留区、名义负载与SDK模型检查已完成。原跟踪阈值及参考制动模型下，1°/秒桌面下界37.35mm对要求34mm，3°/秒仅24.33mm而失败。真机方案待P1b完成控制器和当前姿态适配后形成，不以这些模型值授权执行。

**完成条件：** 一条明确的连续动作范围同时有控制、时序、碰撞和输出预算证据；每项故障都有明确处理；使用与旧验收不同的速度、输出或保护适用范围时，在方案中逐项列明。不能仅以单元测试数量或静态 IK 通过代替它。

### P2：复用已完成的首条有界闭环，确定任务包络

- [x] **首条有界非接触闭环证据直接复用P1c v11，不再另跑同样6秒。** 每个请求对应新观测序号，同一活动generation=1及原始源时间；不以改世代替代采集。完整10×7响应逐行消费，J3/J5实测同向运动、原跟踪、正常回位和停用均通过。
- [x] 分段时间已经记录：准备约1.05秒、承载8.144秒、策略5.979秒、制动0.052秒、返回1.687秒、到位保持5.021秒、停用0.073秒；所有者生命周期22.045秒。
- [x] 已完成本轮批准的回程和停用。夹爪末态约44.56°并保持打开，本轮未安排额外收爪，不补写成已收起。所有本轮许可已用完，不自动重启。
- [x] **离线任务进展分析完成。** 复用本轮保存图像及策略/参考/实测，239项来源和117拍精确重放/独立审计通过；明确37有效行的方向、41行时效余量抑制、参考盒21.97mm位移上界及持续夹爪短窗口进展。详见第13步。P1c合格结论保留，不把它当作瓶子有效接近或新范围授权。
- [x] **P2b.1：当前目标主视角可见性。** 用户确认仍是木台上的红盖空瓶，并已调整相机；最终新图主视角瓶身清楚可见，腕视角主要是桌板/结构。当前台高16.5cm等历史粗估只作环境备注，不作为瓶子策略目标；不再追问瓶位数字。
- [x] **P2b.2：纯视觉任务输入与不运动的真实π接线。** 默认提示去掉所有给定位置，只描述对象；3/3响应、30行核销、103停用反馈及原始图像/状态/时序独立审计通过。保留原七维动作和物理参数，不以X正负或手填点点积判定对象识别；还不是任务成功。
- [x] **P2b.3a：独立SDK与真实RGB-D。** SDK2.57.7安装到vendor独立目录，控制环境未升级；D436厂家内参/深度比例/内部深度-彩色外参读出，5秒最终采集55组、三份保存，固件/驱动/VMX/USB不变。没有新π/控制动作，详见第15步。
- [x] **P2b.3b：相机坐标观测与碰撞拒绝适配器。** 原生几何与纹理处理分离，保留缺深度/遮挡为未知；相机坐标平面/占据体素提取通过，12项几何/时效/缺外参拒绝及3,000点独立SDK审计通过。缺外参或未知空间不出运动许可，适配器尚未成为活动控制器的完整视觉放行依据。
- [x] **P2b.3c.1：当前视角名义外参建立。** 最终底板四角可见、单位/右手坐标/向上方向核对，图像SQPnP与深度几何分别求解，真实D留出4.135mm；候选未发布。
- [x] **P2b.3c.2：独立核验与失败归档。** 三份深度、实际桌面点、腕部/壳体和官方视觉三角表面完成核对；29项相关测试及独立来源审计通过，腕部精度不合格事实保留。
- [ ] **P2b.3c.3：外参精化、独立精度及物理误差界。** 当前名义变换已存在，不再从找SDK/采图/电机测试开始。先复用最终三帧分离残差来源，拟合与D/腕部留出分开；不得放宽10mm诊断标准或由残差杜撰最坏误差界。不要求瓶子XYZ。
- [ ] **P2b.3c.4：已验证外参发布与每帧姿态/时效绑定。** 当前`validated=false`、未知误差界继续拒绝；候选未进入控制器，P2b.3c整体尚未验收。
- [ ] **P2b.3d：机器人坐标环境融合与任务级连续规划。** 注册及覆盖范围验证后更新平台/瓶子/其他障碍，融合静态CAD与未知区域，再检查任务工作区/负载/扫掠和输入时效。当前三份观测已明确因缺外参拒绝，自动避碰及新范围未验收。
- [ ] 视觉任务适配与任务级时序/接触监督：评估训练域、视角和状态代理对实际任务的影响；不任意翻转轴或用预设接近伪装π成功。保留原时间戳、600/100ms/预算和保护，形成任务范围后再安排具体真机观察，不继续手调每个姿态。
- [ ] 若任务要求超出本次范围，先做相应连续曲线/负载/碰撞检查和软件适配，再就具体新范围与当时现场确认；软件分析与整理记录不反复申请硬件授权。

**已满足的完成条件：** 本次真机连续动作来自新观测对应的策略输出，底层跟踪/时序及预算在本次范围内、现场正常，具备评估任务策略的执行基础。剩余是任务进展与任务包络，不以重复同范围验收替代它。

### P3：验证瓶子任务和 checkpoint 适配效果

- [ ] 在已验收范围内判断策略是否可靠接近、对准并给出合理夹爪意图；不要用纯预设臂部接近路线替代策略后宣称自主抓取成功。
- [ ] 完成当前允许的台面夹持、连续保持 5 秒、释放和回程，明确接触与任务成功判据；不抬瓶。
- [ ] 记录试次数、成功/失败、瓶子是否被推倒、是否出现打滑及策略动作/实际动作差异，而不只报告“模型返回正常”。
- [ ] 若连续执行链合格而策略仍不适配，分析 LIBERO 与 OpenArm 的机器人、画面、状态代理及动作动力学差异，制定匹配的真实示教/适配方案。不要继续靠放宽到位容差掩盖策略问题。

**完成条件：** 有真实物体任务成功记录和明确适用范围。当前 LIBERO checkpoint 能否零样本抓住该瓶子尚未验证，不承诺接通接口即可成功。

## 4. 不要遗忘的现场信息

- **第15步最新：** 高分辨率图显示两只红盖瓶，沿用原带红色瓶身标签的空瓶；纯视觉描述因此细化，未引入坐标。本轮相机为D436、USB2.1、厂家深度尺度约1mm/单位；隔离SDK已可用，历史“无SDK”只代表第14步时刻。相机坐标点云未注册到机械臂，不能据其直接执行。

- **第14步最新信息与用户偏好：** 瓶仍在木台上，主视角已由用户调整并确认能清楚看到。用户给过木台高16.5cm、近边约20cm，但已明确不要依赖给定瓶位；这些只作历史环境备注，旧12.5cm/21.5cm和25cm瓶位不得直接沿用。停止人工瓶距/台边参照追问，后续由软件推进视觉/深度环境约束。主相机当前视角已变化，不能沿用未经复核的旧外参。

以下是历史现场测量，下一次先确认有无改变，不应要求用户全部重测。

| 项目 | 已记录值或约定 |
|---|---|
| 对象 | 已确认画面中的红盖空水瓶，竖直放置 |
| 瓶子尺寸 | 高约 20 cm，夹持处直径约 6.5 cm |
| 平台 | 顶面比原金属桌面高约 12.5 cm，替代旧 22 cm 数据 |
| 瓶子前向距离 | 约 25 cm，相对首次瓶子试验开始时的夹爪；不是每次停用后新姿态的相对距离 |
| 平台近边距离 | 约 21.5 cm，相对同一个原始夹爪位置 |
| 世界场景源 | Ubuntu `pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene`；保留原世界位置，不随停用回落重新平移瓶子 |
| 支撑 | 只有固定底座的标准立柱，没有托住臂杆的额外承重托架；停用后可能回落 |
| 右臂 | 已安装且有电；用户称不会跨入左侧。当前左臂流程不读取、不控制 CAN0，使用右侧保留区 |
| 手眼标定 | 用户确认标记板没有配套标定文件；现有名义坐标映射不等于完成手眼标定 |
| 用户偏好 | 优先复用官方及同门成果；不希望反复粘贴命令、重做标定或每换姿态调参；不要求手量瓶子 XYZ 作为 π 输入 |

## 5. 授权与运行状态记录

- **当前末态（2026-10-28，v11/硬件v9）：** 回位、稳定和八轴停用通过，CAN健康，夹爪约44.56°仍打开；用户确认正常。本次单轮已结束，不会自动再动。完整正常流程有界资格通过，不覆盖任务空间/接触或注入故障。以下条目按历史时刻保留，不能覆盖此结论。

- 2026-10-28 08:57:43（北京时间）本轮只读反馈确认八轴停用、总线健康，未使能或停用电机。读数J1约8.51°、J2约−0.142°、J4约19.92°、夹爪约44.56°；与冻结home不同。此记录只证明检查时刻的状态，不保证之后始终不变。
- 更新：09:59的P0.4c联合采集记录35份八轴停用反馈，随后因CAN错误帧结束，腕部Arducam同一时段USB断连后重枚举；故障后驱动ERROR-PASSIVE。本轮控制帧0，不自动重试。恢复后先只读核对，不重新做有电运动验收。
- 后续更新：10:21在用户检查供电/接头并配置CAN后，半秒诊断22份反馈通过，驱动前后ERROR-ACTIVE。正式联调46份反馈仍为八轴停用，后因约125ms反馈年龄停止；腕部0帧，单设备OpenCV及GStreamer同样失败。用户本轮明确不关闭Ubuntu，未改VMX或控制器；当前等待可靠的腕部USB连接。
- 最新更新：用户11:02要求按原配置重查，并明确没有使用转接线。腕部短测恢复15帧/约10fps；最终11:14只读在线联调和独立审计通过，131份八轴停用反馈，J2位置范围0，总线健康。Ubuntu未关闭、控制器/相机档位未更改，USB断连根因未确立；早先拓扑日志不能作为转接线或扩展坞的使用证明。
- 用户已同意六个臂轴粗到位 0.25°及有条件静止保持例外，J2 原精度不变。**这个候选尚未启动。** 最新工作方向已转为连续策略执行接口，不能自动恢复旧二十分钟路线。
- 旧瓶子范围曾批准 J1 请求/反馈停用 5.5/5.6 Nm、J4 4.5/4.6 Nm；J2 1.5/1.7 Nm、夹爪 0.2/0.35 Nm。它们属于对应具体试验范围，不是未来任意动作的通用授权；连续执行方案需要对应自身的证据和范围。
- 既有夹爪合格静止保持例外只用于其已验收空载端点条件；不得直接扩展到臂关节或带物接触。
- 下次带电执行前核对当前姿态、现场观察及具体范围。先完成可审查的软件和离线结果，再提出必要的现场确认。
- 之前限时模型公钥已过期，不自动添加或续期。2026-10-27 20:32 已停止模型并成功执行 AutoDL 官方关机命令，后续 SSH 连接被关闭；没有直接读取控制台电源/计费状态。下次需要在线 π 时再恢复实例、模型和隧道，不假设旧 Windows 中转连接仍有效。

## 6. 环境与恢复入口

| 用途 | 路径或最后已知信息 |
|---|---|
| Windows 控制工作区 | `D:/Experiment/autodl-openpi-control`，不是 OpenPI 项目本体 |
| Ubuntu | `timesame@192.168.142.128`，密钥 `C:/Users/Timesame/.ssh/openarm_vm_ed25519` |
| Ubuntu 项目根 | `/home/timesame/openarm_reproduce_20261017` |
| 机器人 CPU Python | Ubuntu 项目根下 `.venv/bin/python` |
| 模型客户端 Python | Ubuntu 项目根下 `pi_checkpoint_bridge_20261019/.venv/bin/python` |
| 连续策略固定工作目录/入口 | 本地 `pi_left_continuous_policy/main.py`；Ubuntu项目根下同名目录。`shadow-native-cameras`仍只读；`run-active-runtime`有真实运动能力，必须提供绑定冻结准备/计划/scope/场景的限时具体许可；不能直接复用已结束许可 |
| 最新动作块分析 | Ubuntu `pi_left_native_shadow_20261027_iifyhc54`；本地 `pi_left_native_policy_audit_20261027` |
| 已通过三微动作执行器 | Ubuntu `pi_left_policy_loop_v3_20261026_t9czmo_e`，作为已验收组件参考，不代表原生连续接口已完成 |
| AutoDL | 别名`autodl`已按用户新地址更新：`ssh -p 49138 root@connect.weste.seetacloud.com`；原SSH配置已由helper备份 |
| OpenPI 项目 | AutoDL `/root/autodl-tmp/openpi`；检查/修改项目只在此进行 |
| checkpoint | AutoDL `/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999`，配置 `pi05_libero_all40_full` |
| 模型服务 | 2026-10-28已恢复：screen会话`pi05_p0_4c_e41fc33b`，运行目录`/root/autodl-tmp/pi05_p0_4c_20261028_e41fc33b`，服务回环8001；Ubuntu`ws://127.0.0.1:18901`握手通过 |
| AutoDL推理Python | `/root/autodl-tmp/envs/openpi-pro6000/bin/python`；项目下没有`.venv`，复用现有环境，不重装 |
| 本轮模型转发 | 已有登录权限的双SSH回环：Ubuntu18901→Windows18001→AutoDL8001；本地`pi_left_continuous_policy/transport_20261028_102021/transport.json`记录进程，没有新增/续期模型公钥 |

如用户提供新 AutoDL 命令并要求切换，用 `autodl-update-ssh.ps1`，不手工重写整个 SSH 配置，不自动删除 `known_hosts`。Ubuntu 已在运行时不要重启虚拟机；需要开机时沿用 VMware `nogui` 与 SSH 方式。重启后 CAN 配置和 USB 转接需按实际状态核对，不盲目重复操作。

## 7. 每次结束时更新

- [ ] 在此清单更新已完成项、下一项及其完成条件。
- [ ] 记录代码版本/哈希、计划范围、证据路径和真实结果；失败原样保存。
- [ ] 区分“软件通过”“实机通过”“任务成功”，分别记账。
- [ ] 记录最后确认的电机状态及时间，注明是否重新读取；不能承诺未来始终停用。
- [ ] 有新现场信息时替代旧近似值，说明参考坐标，避免新旧数据混用。
- [ ] 不移动或删除已有日志、归档、数据集、checkpoint 和未跟踪文件；用索引组织资料。

## 8. 逐步完成记录

### 第 1 步：P0.1 基线与唯一入口（2026-10-27，已完成）

- **修改：** 新增固定目录 `pi_left_continuous_policy`。`main.py` 是唯一新入口；`baseline.py` 仅做字节/JSON 校验；`freeze_baseline.py` 创建不可静默覆盖的清单。路径边界、验收证据绑定、拒绝导入旧执行器等关键处理已写代码注释。
- **选择依据：** Ubuntu `pi_left_policy_loop_v3_20261026_t9czmo_e` 的 89 个源码均与三次微动作通过计划中的哈希一致；不用未执行的粗到位/瓶子改动替代已通过组件。
- **绑定证据：** 计划 `1f9aec0c824fd0867950957ffefba62a6ab4bced464087752008e00829d3442c`，现场验收、原始执行总结、控制源码、滚动缓冲及共享读取依赖，共 95 项核对通过。共享读取依赖仅记录当前哈希，不扩大其单项验收范围。
- **验证：** Windows 和 Ubuntu 各通过 7 项故障测试：源码漂移、遗漏源码、修改计划后重算哈希、替换验收、路径越界、禁止导入控制模块，以及拒绝 `hardware` 命令。
- **结果文件：** [基线清单](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/baseline_manifest.json)、[Ubuntu 核对结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/verification_20261027.json)、[Ubuntu 测试日志](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/tests_20261027.log)。
- **真实边界：** 没有打开 CAN、读取当前电机、采图、调用模型或使能机械臂；没有改变历史代码/日志。连续执行组件尚未集成，不能称为 P0 整体完成或真机任务通过。Ubuntu 项目根不是 Git 仓库，因此使用冻结计划及逐文件 SHA256 追溯，没有伪造 Git 提交号。
- **下一项：P0.2。** 在同一个固定目录实现观测/异步推理到滚动缓冲的适配，优先复用已有录制做不使能电机的验证；保留会话、序号、世代和源时间戳，不退回第 0 行微动作消费者。接入及证据完成后再勾选该项。

### 第 2 步：P0.2 观测/异步推理接入滚动缓冲（2026-10-27 20:21，软件完成）

- **修改：** 在同一固定目录新增 `observations.py`（不可变观测快照）、`camera_source.py`（真实相机加只读所有者反馈桥接）、`async_worker.py`（异步 stdio）、`ingress.py`（请求/响应身份与时序准入）、`shadow_pipeline.py`（回放/在线软件运行器）。`buffer_binding.py` 只加载已绑定哈希的纯软件缓冲；没有改动历史执行器。
- **入口：** `main.py` 新增 `replay-ingress`、`shadow-stream`、`shadow-cameras`，仍没有 `hardware`/`--execute`。真实相机入口要求已有唯一所有者持续发布反馈；缺少反馈、会话不符或过期时，先失败，不另开 CAN，不自动启动旧硬件流程。
- **约定与注释：** 相机/状态取最早源时间；会话、序号、世代、源时间逐项绑定已登记请求；推理前后检查 NPZ 哈希；输出必须完整 10×7。网络读取在后台，缓冲不等待模型、不突发补发，错配/重复/过期响应不能改时间戳再用。上述关键处理均已在代码中注释。
- **验证：** 最终 Ubuntu 22 项测试通过（10 项接入、5 项相机/所有者门控、7 项原入口与基线回归）。相机门控使用内存图像，测试不打开真实相机或 CAN。
- **真实记录回放：** 复用原 5 次真实观测/响应、50 行动作，保留世代 1/3/5。4 个数据包进入软件缓冲，1 个约 781 ms 的过期响应被拒绝；消费 15 个不重复的 shadow 行。原观测总结仍为 `passed=false`，没有改写；序号 269 的原规划加速度拒绝也保留，本次数据层准入不等于其轨迹或硬件资格。
- **冻结客户端协议检查：** 使用原 `policy_worker.py`、原客户端 Python 及本地 WebSocket 模拟服务，3/3 请求通过；生成 16 个 shadow 行，每次模拟约 205 ms 等待期间缓冲继续运行 4 个周期。输入为明确标注的合成图像/状态；没有加载真实模型，也不是当前 AutoDL 延迟实测。工作进程与模拟服务均已关闭。
- **证据：** [本步完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_02_final.json)、[22 项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_tests_20261027.log)、[真实记录回放](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_replay_summary.json)、[回放逐周期记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_replay_trace.jsonl)、[冻结客户端协议结果](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_2_protocol_result.json)。完成记录绑定最终源码 SHA256，与协议检查版本一致。
- **真实边界：** 本轮没有新的真实相机采集、真实 checkpoint 调用、CAN 连接、当前电机读取或使能；新鲜真机观测→AutoDL 的在线联调未执行。P0.2 是软件接口完成，P0 整体、连续原生执行与物体抓取仍未完成。600 ms 仍只作软件诊断，不给未来原生动作自动放宽权限。
- **下一项：P0.3。** 将缓冲吐出的六维末端目标增量转换为 OpenArm 的连续参考，验证坐标、左乘旋转、尺度与限速/加速度处理；先做无电机回放，不直接沿用旧的第 0 行缩放或逐点完全到位方案。

### 第 3 步：P0.3 原生末端增量→连续参考（2026-10-27 21:47，软件完成）

- **修改：** 新增 `cartesian_reference.py`、`reference_replay.py`、`test_cartesian_reference.py`，唯一入口新增 `replay-reference`。原生平移按 0.05 m、旋转向量按 0.5 rad 转换；旋转在策略世界中左乘，包含世界变换、非零工具偏移和电机正负号映射。目标不乘额外 0.005–0.02，也不再乘一个 dt。第七维仅输出夹爪意图，不当作 J7。
- **连续性：** 根据当前实测姿态重新构造末端目标，不积累未执行目标；生成有速度/加速度/位置/参考超前范围约束的关节参考。保持事件只做限加速度制动，不跳回测量值。每段常加速度插值检查两端及反向时段内极值，全部检查后才提交内部状态；间隔异常、反馈突跳或约束冲突明确失败，不静默重置。
- **诊断参数：** 速度/加速度均沿用 0.25°/秒、0.25°/秒²的保守数值；参考累计范围使用保守诊断包络，J2 锚点读取原通过计划。新增任务空间增益 2/s、旋转权重及阻尼只是参考提案参数，不是电机 PD 增益变化，也不是 LIBERO OSC 动力学或真机参数已合格的声明。
- **测试：** Ubuntu 原有 CPU 环境的 12 项新测试及 7 项入口/基线回归全部通过。Windows 缺 SciPy，新增数值测试未执行；没有为此重装环境。测试覆盖单位、左乘旋转、非零工具偏移、符号映射、夹爪与 J7 分离、限速、加速度、制动、连续性、反馈时效与异常拒绝。
- **实测反馈回放：** 对接 P0.2 原时间轴的 848 个缓冲步（15 个策略行，其余保持），每步仅选记录可用时间不晚于该步的真实历史反馈；最大反馈年龄 76.42 ms，没有借用未来数据或放宽原 100 ms。848 段独立积分与区间极值审计通过，参考首尾连续性数值差为 0。
- **坐标核对：** 15 个原生目标与已有 LIBERO 转换约定逐项一致；真实 URDF 的原始角度 Jacobian 与数值差分最大元素差约 1.02×10⁻⁹。这里的“映射差为 0”不是外部测量的 TCP 精度为 0。
- **能力边界：** 15/15 个策略行都受保守限值约束；原生目标到参考的名义位置残差约 6.18–20.92 mm，旋转残差约 0.017–0.065 rad。不能把软件通过写成原生动作跟随或抓取通过，也不能用后续放宽误差来掩盖残差。此处参考区间是待控制器消费的数学提案，不证明 SDK 已按该插值执行。
- **证据：** [本步完成与独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_03_final.json)、[回放总结](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_3_reference_summary.json)、[15 行策略参考样本](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_3_policy_reference_samples.json)。完整参考与原始反馈日志保留在 JSON 指向的 Ubuntu 目录；最终代码 SHA256 已记录。
- **真实边界：** 这是使用旧实测反馈的反事实参考生成；历史机器人没有执行这份新参考，因此不是新参考下的闭环仿真或真机跟随验收。本轮未启动 AutoDL、调用模型、打开 CAN、采图或使能电机；碰撞、动力学负载和 SDK 编码尚未通过本步验收。
- **下一项：P0.4 离线部分。** 把参考接到已选定的反馈/控制组件，处理真实控制时钟、插值、SDK 位置量化与输出保护；先做无电机集成。仍可保持 AutoDL 关闭，到真实在线联调才需要开机。

### 第 4 步：P0.4a 离线底层控制集成（2026-10-27 22:49，离线编码链完成）

- **修改：** 新增 `control_clock.py`、`encode_only.py`、`controller_replay.py`、`test_controller.py`，唯一入口增加 `replay-controller`。复用冻结的 `DeploymentBridge`、`Joint2Driver`、`VectorGuard`、MuJoCo 静态重力计算及真实 SDK 编码器，没有复制或修改历史控制组件。
- **因果时钟：** 参考在 t 时刻生成后，只用于 t 到 t+50ms 的后续采样，不提前使用未来参考。整段执行余量必须落在原 600ms 内；本次 15 行输入中有 3 行余量不足，重新经过参考生成器转换为限加速度制动，不改源时间戳或扩大时效。
- **接续修正：** 首轮 571 组后触发原 J4 无进展保护，失败记录保持原样。定位到把瞬时实测位置当作接续参考原点的问题：旧命令包含承载误差，接续必须继承控制器原来保持的目标，再保留原 wire/ff 支持，不能混用实测位置作为参考起点。修正后首组七轴编码力矩估算与原记录完全一致。没有放宽 0.002rad、两秒、力矩或其他保护。
- **控制保护：** 沿用原小幅通过版本的 J1/J2/J4 请求预算 3.0/1.5/3.5Nm，不把旧瓶子方案的更大预算自动带入；模型负载上限也没有放宽到执行器请求上限。原 J4 1.35Nm、J2 0.75Nm 高输出/两秒进展规则保留。故障锁存，修复输入后也不能在同一个 owner 中静默重试。
- **编码验证：** 最终 848 组向量全部通过，6,784 个 SDK 包独立按字节重新解码；其中 5,936 个是七轴审计包，848 个是 8 号零增益占位核查包，不构成夹爪执行接入。独立解码力矩与记录差为 0，全部在原预算内；最大反馈年龄 54.67ms、原日志最大控制间隔 55.66ms。这些是历史回放数据，不是新实时运行指标。
- **量化与余量：** 位置量化约 0.02186°/码；相邻编码最大变化一个码，不能把连续数学参考当作每周期都有可分辨的电机位移。J4 有 61 次请求触及力矩预算限制，输出编码估算峰值约 3.462Nm/3.5Nm。保护与抗饱和路径有效不等于跟随能力合格；P1 必须评估可用输出余量。
- **测试：** Ubuntu 23 项通过：16 项新时钟/编码/保护测试加 7 项原入口回归。覆盖禁止未来参考、源时效余量、接续锚点、真实 SDK 字节、亚量化变化、反馈/控制超时、状态/力矩/J2保护、原两秒停用和故障锁存。SDK 硬件构造器与 AF_CAN 在测试进程中被阻断。
- **证据：** [完成记录及独立字节审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_04_offline_final.json)、[最终回放总结](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4_controller_summary.json)、[23 项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4_tests_20261027.log)、[首轮失败原始摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4_initial_failed_summary.json)。完整字节与参考区间记录保留在完成记录指向的 Ubuntu 目录。
- **真实边界：** 本次只接通历史稳定保持起点的 warm 离线计算。方向缓存未完整复原，实际冷启动、发送所有者、硬件停用/看门狗生命周期、碰撞与真实负载、实际跟随和在线模型联调均未验收。本轮真实 CAN 打开次数、发送帧、使能及 AutoDL 调用均为 0；不能据此启动当前机械臂。
- **下一项：P0.5 离线持续夹爪意图。** 将已验收的夹爪状态/增益/到位控制接到这条编码链，保证持续相同意图不反复重启行程，零动作保持、反向与带物接触分别处理。P0.4b/c 保留为运行前必补项，不因本次编码通过勾成完成。AutoDL 暂不需要开。

### 第 5 步：P0.5 持续夹爪意图（2026-10-27 23:17，离线软件完成）

- **修改：** 新增 `persistent_gripper.py`、18项夹爪专项测试及可复现的 `verify_p0_5.py`。`replay-controller --persistent-gripper` 显式接入8号计算与SDK编码；默认命令保留P0.4占位行为。没有增加带电入口或发送接口，没有修改冻结源码及旧日志。
- **持续性：** 新鲜策略行携带原会话、序号、行、世代与观测时间准入一次事务；同一行去重，后续相同方向不重建路径、不续期90秒行程或8秒合格保持窗口。没有新预测/被时效抑制的本地保持，不冒充模型显式零动作。继续本地事务仍逐周期检查反馈、输出、进展与原截止时间，不代表旧云端动作被重新赋予新时间戳。
- **零动作与反向：** 先推进此前已存在的参考到当前时刻，再接纳当前新意图；对旧参考按0.05rad/s²制动，停止后才反向或保持。不跳到实测位置，不把一个tick内已刹停后的剩余时间继续积分。反向未完成的事务不获得新的90秒期限。关键区别已写代码注释。
- **组件与保护：** 直接复用冻结的 `IntegratedGripper`、`ProgressClock`、`CompliantGain`、`QualifiedHold` 与端点路径。保留0.025rad/s、90秒、到位最多8秒、0.2Nm编码请求估算预算/0.35Nm反馈停用及两秒无进展保护；这不是硬件恒力矩限制。只有8号空载端点判据可使用原到位例外，J2和其他臂轴仍独立检查。
- **接触边界：** 显式物体接触模式当前会拒绝，模型闭合符号或停止运动均不会产生“接触成功”。没有把候选瓶子接触程序自动装入，也没有把空载保持例外扩展为带物夹持；P1仍需独立接触监督与验收。
- **测试：** Ubuntu原CPU环境41项全部通过：18项本步专项、16项底层控制、7项入口/基线。覆盖去重、身份/时效/载荷篡改、缺失预测、显式零动作、反向连续性、限速/加速度、非续期窗口、卡住停用、故障锁存以及夹爪例外不跳过臂轴保护。SDK硬件构造器/AF_CAN仍在离线进程中阻断。
- **合成反馈：** 理想单周期滞后夹具中的闭合→全开→闭合完成，3,408组编码计算、只建立3次路径；峰值参考速度约0.02499rad/s，峰值8号编码力矩估算约0.02485Nm。这里的170.35秒是夹具时间轴，测试用计算机加速运行，未使能真机；不是物理摩擦、负载或抓瓶验证。
- **旧实测记录回放：** 848组通过，6,784包独立从MIT字节解码，力矩估算差为0；848组七轴命令字节均与P0.4最终记录一致。12行可消费夹爪预测均是“打开”，只建立1个端点事务，后11行不重启；8号估算峰值约0.10171Nm。旧反馈没有执行新参考，因此本轮历史端点完成标志仍为false，不能据编码通过宣称新开合或抓取通过。
- **证据：** [本步完成与独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_05_final.json)、[历史回放摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_5_historical_summary.json)、[41项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_5_tests_20261027.log)。源码SHA256、原始输入哈希及Ubuntu完整记录路径均在完成JSON中。
- **真实边界：** CAN打开、发送、使能和新推理请求均为0；没有读取当前电机状态。冷启动、实际发送/反馈所有者、看门狗运行层及真实在线模型联调仍未完成，不能据此启动机械臂。
- **下一项：P0.6 离线贯通记录。** 将模型原值/源身份、缓冲消费与替换、六维转换/限幅、夹爪事务、SDK命令和反馈串为可查询记录；明确“未用、已编码、已发送、实际达到”的区别。无需开启AutoDL。

### 第 6 步：P0.6 贯通执行记录（2026-10-27 23:38，离线完成）

- **修改：** 新增 `execution_journal.py`、`execution_records.py`、25项记录/故障测试及 `verify_p0_6.py`。唯一入口增加 `build-execution-records` 与 `trace-action`；前者只编译已有文件，后者只查询记录。不重新推理、运行IK、计算SDK命令或打开CAN，没有重做夹爪、J2或三微动作真机试验。
- **来源链：** 绑定5份原始NPZ图像/状态及10×7响应文件的SHA256，保留会话、序号、世代、观测/创建/排队/发送/收到时间和原模型元数据。每行保存原值、六维裁剪值、0.05m/0.5rad原生尺度；不把模型第七维当成J7，也不重复反归一化。
- **逐行去向：** 重放冻结的纯缓冲来核对原决策，50行全部记账：15行被缓冲消费，12行进入原生动作编码、3行因未来50ms时效余量不足只编码制动；35行未消费，其中10行在响应准入时过期拒绝、25行在缓冲中到期。潜在尾段替换、候选覆盖及记录结束未消费分支另有测试。每行直接链接具体准入、丢弃或结束事件及原时刻，不仅写文字原因。
- **参考/反馈关联：** 848段已发布参考、848组编码及849份历史反馈快照按真实“可用时间”关联，检查没有未来反馈或提前使用参考；重新核对插值结果的最大连接差为0。该数值只表示日志关联和数学采样一致，不是TCP测量误差为0，也不是机器人执行了新参考。
- **持续夹爪关联：** 首个打开意图对应的原生臂动作只编码1次，但同一个夹爪事务持续关联到712组编码，绝不算成模型行被重复消费712次。后续12次夹爪准入及原事务/最新意图分别保留来源；未来行错连、准入计数不符及同事务截止时间续期会被拒绝。
- **事实分层：** 记录明确保存 `encoded=true`、`transmitted=false`、`actual_reached=null`。历史反馈和控制器端点谓词不能将实际到位改为true；旧运行失败保留原错误，编译完整性通过不把源运行改成成功。没有确切故障时间时记录未知，不把最后一条反馈时间伪装为故障时刻；记录结束也不等于已确认硬件停用。
- **文件与查询：** 输入清单、只追加事件JSONL、50行动作索引、摘要及中文报告均保存在全新目录。父事件链接、逐行哈希链及整文件摘要用于检查内容变化；这些不是数字签名或实物真实性认证。四类正式查询已通过：358/0原生编码、358/3抑制后制动、98/0响应过期拒绝、269/0缓冲内过期。查询默认展开直接父链，持久夹爪后续帧另以ID索引，避免混淆重复消费。
- **验证：** Windows与Ubuntu各32项通过（25项本步记录测试+7项入口/基线），覆盖未消费归因、原始值/单位错配、未来来源、输入变更、缺失反馈、损坏/中断日志、拒绝虚构发送、零编码失败及原始失败保存。最终Ubuntu验证在SDK硬件构造器/AF_CAN阻断环境内运行，I/O尝试为空。
- **证据：** [最终完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_06_linked_final.json)、[中文报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_REPORT.md)、[50行动作索引](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_action_index.jsonl)、[32项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_tests_20261027.log)、[358/3完整查询样例](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_6_linked_action_358_3.json)。完整3,461条事件、输入清单和四份查询保留在完成JSON指向的Ubuntu目录。早期未补齐丢弃事件链接的验证快照保留，当前以 `step_06_linked_final.json` 为准。
- **真实边界：** CAN打开、发送、使能、新推理和AutoDL调用均为0；没有重新读取当前电机。当前写入器是离线同步文件编译，不能直接插入实时发送循环。没有宣称真实运行层记录、原生动作跟随、接触或抓瓶通过。
- **下一项：P0.4b，先做离线运行层整合。** 将唯一反馈/发送所有者、冷启动、真实控制时钟、停用/恢复/回程、看门狗与有界记录队列纳入同一生命周期；先用假设备验证状态切换、超时和记录失败路径，不使能电机。P0.4c才集中开启AutoDL，P1与现场具体范围通过后才能进入P2。

### 第 7 步：P0.4b.1 离线运行生命周期（2026-10-28 00:13，北京时间，软件完成）

- **修改：** 新增 `runtime_owner.py`、`runtime_core.py`、`runtime_services.py`、`runtime_fake.py`、`runtime_references.py`、`runtime_fixture.py`、37项运行层测试与 `verify_runtime.py`。唯一入口增加 `verify-runtime-offline`；构造器只接受明确的假设备。没有真实设备工厂或带电入口，不能凭本结果直接使能机械臂。
- **唯一所有者：** 跨进程独占租约先于设备附着；第二个正常所有者在设备读取/使能前拒绝。观察端通过只读邮箱及后台原子发布的反馈文件拿副本，不创建第二个读取者。原会话、源时间戳、世代与生命周期标签保留，元数据更新不把旧测量变成新鲜反馈。
- **冷启动：** 拒绝已使能、模式不符或初态变化，绝不重写模式/接管先前有电状态。确认假看门狗就绪后先预装载8个零增益包，再进行使能握手；复用冻结版本的8秒增益/重力支持公式。8秒处保留wire/ff、J2和夹爪对象，不把承载偏差中的实测位置重置为新参考起点。原模型负载上限与请求预算未提高。
- **时钟与下发：** 使用单调时钟约束控制间隔，不突发补发；保留100ms反馈/控制硬停、600ms策略年龄和600秒运行上限。编码前、编码后及每个假packet发送前重新检查。额外检查墙钟/单调时钟映射突跳，防止时钟修正跳过增益过渡；当前5ms映射检查和50ms参考有效区间只在假设备验证，不能当作VM真实调度性能已合格。
- **回程与故障分离：** 正常请求从最后已发布参考限加速度制动，停止后才规划原小包络回程并保持5秒；不在信号处理器中做设备I/O，不把真实模型零动作伪造出来。夹爪本地停止保留源身份和原截止时间。故障直接停用并锁存，不自动回程或重试部分发送；不能确认新鲜八轴停用时报告 `STOP_UNCONFIRMED`，保留当前对象租约，不能把进程退出/锁释放当作停用证据。
- **独立假看门狗：** 单独进程使用真实单调时钟，EOF、断链或400ms失去心跳时三次后备停用并撤销旧发送者资格；旧循环恢复也不能再发。明确Q只在假状态已全停用时接受。子进程不导入SDK、不读取设备、不发送正常控制；实际CAN后备通道尚未绑定。
- **异步记录：** P0.6的事件日志在后台线程写盘，容量64，计入正在写入及已预留位置；发送前预留意图和结果两个槽位，满队列先停用。记录部分发送的已知数量，不重试；写盘中途丢失回执则标为未知并停止，不虚构完整发送。关闭时有界排空，失败不会遮蔽停用结果。
- **测试：** Ubuntu 78项通过：37项本步故障/生命周期测试、18项持续夹爪、16项底层控制与7项入口回归。后41项因本轮复用接口有修改才回归，没有重跑真机。Windows 9项跨进程租约/队列/看门狗测试通过。首次Windows发现poll会抛BrokenPipeError而绕过后备停用，已修正为所有非明确Q退出均进入后备停用；原2项失败日志保留，修正后9项全部通过。
- **完整假运行：** 8秒过渡→原生buffer/IK→受控制动/回程→5秒保持→停用握手共290组控制，加1组零增益预装载，291组均有对应结果；2,328个SDK包独立按字节解码，力矩估算差为0，886条事件哈希链通过。夹具为零负载、量化后理想位置反馈，逻辑时间14.5秒，不代表真实episode速度、摩擦/重力跟随或抓取成功。
- **证据：** [最终离线完成记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_offline_verified_20261028.json)、[78项Ubuntu测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_tests_verified_20261028.log)、[9项Windows修正后测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_windows_services_fixed_20261028.log)、[Windows原始失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b_windows_services_20261028.log)。完整假运行记录在Ubuntu `pi_left_continuous_policy/runs/p0_4b_verified_20261028_v3`；源码SHA256及冻结源计划绑定在JSON中。
- **真实边界/下一项：** 本轮真实CAN打开、发送、使能、相机和AutoDL调用均为0，未读取当前机械臂。P0.4b.2实际CAN适配尚未接入；真实冷启动、真实停用/回程、VM时序、碰撞/负载与P0.4c在线模型均未验收。下一项先做b.2软件适配及只读预检，继续保持AutoDL关闭；没有获得新的连续真机动作授权。

### 第 8 步：P0.4b.2 真实CAN适配与只读预检（2026-10-28 08:57，北京时间，已完成本步范围）

- **修改：** 新增`native_can.py`、`native_watchdog.py`、`can_preflight.py`、适配专项测试及`verify_native_software.py`，接入原`RuntimeOwner`。权限在SDK调用前检查，只有绑定计划/场景/期限的具体硬件范围才可进入未来live路径；只读能力不能使能、停用、发MIT或创建看门狗。唯一CLI只增加软件验证和查询命令，没有带电入口。
- **同一所有者：** 使用原`can1-control.lock`先独占，再构造一次SDK与反馈监视器；复用冻结`NativeFeedback`和`can_health`。反馈保留八轴内核接收时间、最老轴源时间戳；发布到原子文件和只读邮箱，观察者不另开普通CAN读取。此锁约束遵循同一租约的程序，不是内核级阻止任意外部CAN发送者。
- **下发绑定：** 从审计MIT字节恢复SDK参数时，先证明八个包全部重新编码一致才允许发送；逐包复核权限/撤销资格和总线计数，部分提交原样记账、不自动重试。物理提交回执不冒充到位或硬件确认。运行时控制回复分支不补发状态查询；零增益预装载/启停握手分支保留查询节拍。以上live分支本步仅用替身I/O验证。
- **独立后备通道：** 失联先撤销正常发送资格，后备进程只可向can1发送1–8号的停用帧，三轮共24帧；不导入SDK、不读状态、不发正常控制或模式写入。400ms失联及故障路径做软件验证，未对真实电机触发后备停用，也没有宣称真机急停已验收。
- **发现并修正：** 首次因Python未导出`CAN_RAW_ERR_FILTER`在查询前失败；依据本机Linux UAPI值2保留错误帧订阅，并保证初始化失败关闭socket。第二次已收齐8条回复，但SDK`get_motors()`返回的旧值副本不更新；改为每次接收后重新取副本，未延长模式查询阈值。两次原始失败摘要保留，第二次旧`can_opened=false`字段有误，其8帧查询由审计/内核计数证明；后续代码在打开监视器时即记录真实状态。
- **软件验证：** 最终103项通过：25项适配/帧策略、37项生命周期、18项夹爪、16项底层控制及7项基线。真实SDK对既有2,328+6,784共9,112包重新编码，字节差0，硬件构造尝试为空。只因适配接口和本次修正而回归，没有重新做真机夹爪/J2/微动作。
- **真实只读结果：** 08:57:40–08:57:43取得134份不同源时间戳的八轴反馈；八轴模式1/MIT、状态0/停用，总线错误/溢出/Bus-off均0。发布反馈最大年龄8.38ms，底层读取缓存最大年龄24.42ms，查询最大间隔25.40ms，均属本次3秒查询结果，不是实时控制或云端延迟资格。J2位置范围0，其他有变化轴最多一个编码步。
- **帧与记录审计：** 8帧模式查询+1,072帧状态查询=1,080；SDK提交计数、被动审计和内核收发计数差一致。使能、停用、MIT、模式写入均0；未访问CAN0、相机或AutoDL。134条日志哈希链、逐轴最老时间戳、反馈年龄和源码哈希在Windows独立复核通过。
- **证据：** [本步完成及独立复核](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_08_p0_4b2_final_20261028.json)、[103项软件测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_tests_20261028.log)、[真实只读摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_readonly_20261028.json)、[134份反馈](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4b2_readonly_events_20261028.jsonl)。Ubuntu完整结果保留在`pi_left_continuous_policy/runs/p0_4b2_software_20261028_v3`及`runs/p0_4b2_readonly_20261028_v3`；v1/v2失败未覆盖。
- **剩余边界：** 当前姿态不同于冻结起点，不能将通信预检通过当作冷启动/回程允许。真实控制回复节拍、VM运行周期、物理启动/停止/回程、连续跟随、碰撞/负载与接触仍待P1/P2/P3。
- **下一项P0.4c：** 先准备唯一只读反馈所有者与双相机的并发发布，再集中恢复AutoDL，验证新鲜观测→真实checkpoint→完整动作块→滚动缓冲；仍不使能电机。不要重复b.2预检、标定和既有组件运动验收。

### 第 9 步：P0.4c 新鲜观测→真实π→滚动缓冲（2026-10-28 11:14，北京时间，只读范围已完成）

- **修改：** 新增`readonly_publisher.py`、`native_camera_shadow.py`及13项故障/生命周期测试；唯一CLI增加`shadow-native-cameras`。复用b.2真实只读适配，不复制旧Mission或预设瓶子路线。查询者独立进程持有同一can1租约，通过有界记录者原子发布`feedback_latest.json`；相机进程只读取该文件，网络等待不占用CAN查询线程。
- **权限与期限：** 发布者固定`NativePermit`只读能力，不能使能、停用、写模式、发送MIT或启动带电看门狗；75秒固定进程上限，主进程结束即请求关闭。启动前检查内核UP/ERROR-ACTIVE，拒绝接管ERROR-PASSIVE；新SDK对象的零错误计数不能遮蔽驱动状态。任一查询、记录、相机或网络失败均结束本轮，不自动重试。
- **记录：** 保存模型握手元数据、完整真实协议回执、原10×7动作、NPY哈希、原始观测/排队/发送/返回时间；逐行消费另外保留来源和在途请求标记。相机时间戳来源明确为OpenCV读帧后主机时间，不冒充曝光硬件时间或手眼标定结果。完整记录用于后续独立检查，不把帧刷新/打包时刻改成源时间。
- **软件验证：** 最终Ubuntu61项通过：13项本步、10项推理/缓冲、5项相机门控、26项真实适配替身及7项入口。比首次60项增加CAN原始错误类/字节保留测试，错误判据不变。覆盖同会话发布、原子文件ready、已有电机使能拒绝、陈旧反馈、同租约冲突、磁盘失败、相机断开后的查询清理、驱动异常拒绝及采集准备不调用模型。测试硬件I/O尝试为空；没有重复完整开合/J2/三微动作。
- **现场失败原样保留：** 首次3秒联合采集在09:59启动：主相机返回1帧，腕部相机0帧；腕部`VIDIOC_REQBUFS errno19`后停止。Ubuntu内核确认Arducam断连、重新枚举；VMware确认该设备`DEVICE_NOT_PRESENT`。查询取得35份八轴停用反馈后遇CAN错误帧，随后驱动ERROR-PASSIVE。仅8模式+288状态查询，控制帧0，35条反馈哈希链通过；未得到合格双相机观测或真实模型响应，不能标为完成。
- **USB定位范围：** 三台设备目前均在虚拟EHCI/480M；Arducam在Windows经多级USB2路径，VMX启用EHCI。USB拓扑/控制器是待排查因素；同一时段发生不证明它就是CAN状态变化原因，也不证明仅切USB3即可修好。未修改VMX、重启Ubuntu或反复开相机。
- **模型与链路已恢复：** 用户提供新`49138`端口后已用规定helper更新别名并备份。远端git干净、分支`codex/inference-fullft-seed42-20261019`；找到原环境和已验收10步脚本，复制到新运行目录，校验源码/归一化哈希，在screen中启动原checkpoint。首次把`-DmS`当作后台分离导致10秒启动超时，确认无残留模型后改为`-dmS`，失败目录保留。当前服务ready，原生/优化等价检查通过。Ubuntu经既有SSH登录双转发的元数据握手通过，221ms只为一次握手耗时，不是推理延迟；没有新增或续期限时公钥。
- **恢复后最新结果：** 用户检查供电/接头并再次配置CAN后，10:21半秒查询通过，22份反馈、最大发布年龄5.85ms，驱动错误计数未增加。随后正式联调腕部仍0帧；查询46份八轴停用反馈后因124.95ms年龄退出，100ms保护未放宽，驱动仍ERROR-ACTIVE。真实相机推理请求0，不能宣称模型已消费这批现场输入。
- **进一步定位与用户约束：** 腕部单独用原OpenCV后端也0帧失败；使用已有GStreamer按同一档位直接采5帧，在约0.28秒以poll/缓冲分配错误结束，未发CAN帧。由此不能把问题归为仅OpenCV或必须双相机并发；物理USB/虚拟控制器/固件原因尚未确定。[控制器恢复方案](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/USB_RECOVERY_REVIEW_20261028.md)已准备，但用户明确“先不关闭Ubuntu”，不得本轮自动关机切换。当前只等待直连原生USB3口/可靠数据线等物理连接处理。
- **证据：** [本步进度与失败绑定](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_09_p0_4c_progress_20261028.json)、[60项软件测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_tests_20261028.log)、[联合采集原始失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_capture_failed_20261028.json)、[VMware USB片段](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_vmware_usb_excerpt_20261028.log)。完整目录为Ubuntu`runs/p0_4c_software_20261028_v2`和`runs/p0_4c_capture_20261028_v1`；早期软件输出仍保留。
- **最新证据：** [完整当前断点](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_09_p0_4c_progress_v2_20261028.json)、[61项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_tests_error_capture_20261028.log)、[正式联调失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_live_failed_20261028.json)、[腕部单独失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_wrist_isolated_failed_20261028.json)、[GStreamer失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_wrist_gstreamer_failed_20261028.json)。Ubuntu新目录`p0_4c_software_20261028_v3`、`p0_4c_can_diagnostic_20261028_v1`、`p0_4c_transport_20261028_v1`、`p0_4c_live_20261028_v1`等均保留。
- **下一次接续：** 不关闭Ubuntu，先恢复能返回新鲜帧的腕部物理USB连接；确认输入稳定后，从原`shadow-native-cameras`发最多5次新请求/12秒滚动诊断，年龄门槛仍600ms，不使能。目前AutoDL实例、原模型及双SSH转发均在运行；若会话结束后已离线，再按状态恢复，不重复部署或续期公钥。
- **本步完成条件：** 至少3次不同序号的新观测收到正确checkpoint的有限10×7响应；保留最早源时间并在600ms诊断界限内准入、消费超过第0行且无重复。模型在途时缓冲仍有tick，过期/耗尽有明确去向；相机和查询进程清理完成，帧审计控制帧0。保存真实结果后才勾选P0.4c，随后进入P1。

#### 最终完成记录（以前述失败/中间状态为历史证据）

- **恢复与更正：** 用户确认没有转接线、使用原配置，要求重新检查。11:01三台USB设备重枚举后，11:02腕部短测15帧、约10fps通过。本轮没有关机、切换xHCI或更改相机档位；当前EHCI/原配置可以完成短轮联调，因此不能写成“必须换线/USB3.1才可运行”。原断连根因仍未知。
- **独立复核发现并修正退出缺陷：** `v2`收到5次真实响应、消费14行，但旧active过期时退出条件未检查buffer中的pending，导致31号最后10行留在队列。基本摘要的passed不等于完成审计；原运行及审计失败保留。修正为pending为空且active耗尽/过期才结束，另外保存显式终止状态；未改600ms年龄或任何硬件保护。
- **针对性验证：** 新增2项“旧active过期而新pending尚待切入”的边界测试，连同受影响的接入口、相机和基线24项回归通过；原61项组件测试证据保留复用，没有重做电机验收。新增`audit_live_shadow.py`只读分析所有输入和事件，在硬件I/O阻断下运行，不重新推理或重算控制。
- **最终真联调v3：** 双相机和同会话查询状态生产33份不可变观测，实际发送序号1/6/11/16/21，5/5份真实checkpoint响应均为有限10×7，5块均在600ms内准入。21行被shadow消费，15行因新预测替换、14行因过期丢弃；末尾无在途请求、无pending预测，50行全部记账，没有补发旧尾段。调用模型等待期间每次有4–5个缓冲tick，最大tick间隔52.37ms。
- **本轮时序：** 模型往返188.62–251.01ms，平均206.23ms；服务器推理平均118.64ms。最早观测至响应266.95–353.16ms，平均290.94ms；含本地接纳后平均293.90ms。它们是5次实测的小样本，不是未来稳定上限；源时间未重写，未做“收到即第0行”延迟补偿的真机资格宣称。
- **真实查询/清理：** 131份八轴停用反馈，最大发布年龄22.71ms，底层读取年龄24.46ms，J2位置范围0；8帧模式+1,048帧状态=1,056帧，审计/SDK/内核收发差一致，错误0。使能/停用/MIT控制均0，右臂不读控。相机线程、查询者及模型客户端本轮均清理完成；后台模型服务和SSH转发保留运行。
- **独立审计：** 33份NPZ/元数据哈希和原始状态与查询日志匹配；5份回执身份/原时间序列、动作NPY/原值、全部tick按原时间精确重放。131条反馈哈希链、逐轴最老源时间、50行去向、源码与几何/原相机配置哈希通过；未把影子消费写成已执行或到位。
- **最终证据：** [本步完成](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_09_p0_4c_final_20261028.json)、[最终真实摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_live_final_20261028.json)、[独立审计及逐响应时序](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_independent_audit_20261028.json)、[24项针对性回归](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_terminal_tests_20261028.log)、[首轮尾块审计失败](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p0_4c_terminal_initial_audit_failed_20261028.json)。Ubuntu完整图像/NPZ、动作与记录在`runs/p0_4c_live_20261028_v3`，审计在`runs/p0_4c_live_20261028_v3_audit_v1`。

**上述P1初始断点已由下面第10/11步接续。P0.4c不用重做；Ubuntu保持运行，AutoDL和模型本轮未操作。**

### 第10步：P1a连续轨迹、负载与碰撞（2026-10-28，离线检查完成）

- **修改与注释：** 唯一CLI增加`review-p1-offline`；新增`p1_reference.py`、`p1_review.py`、`audit_p1.py`及参考/几何测试。旧接口默认行为保留；新候选显式向前覆盖100ms、从旧曲线当前点接续，增加端点可制动约束和段内反向极值检查。原600ms/100ms门槛、输出和无进展保护不变，未添加带电CLI。
- **轨迹：** 使用原45tick/21行，10行因完整100ms余量不足转制动；原29行替换/过期不补发。原参考时钟有23处空档、最大1.7645ms；最终审计为0。夹爪原记录14开/7合，按空载运动学模型检查反向；generation0原样保留，不冒充原持续夹爪带电准入。
- **检查范围：** 原停用反馈/理想跟随各0.25/1/3°每秒，共6组。5组完成45段；原停用反馈3°/秒第39段约束拒绝。名义扫掠/动力学及预算模型通过不等于原跟踪保护范围的制动通过：3°/秒理想分支桌面下界24.33mm，小于34mm，明确排除。
- **候选与余量：** 下一步只将1°/秒、2°/秒²作为软件适配候选，J2保留0.25°/秒及0.25°/秒²。原跟踪阈值+参考制动模型的自碰/固定环境/桌面/右侧下界约9.11/13.58/37.35/45.73mm，桌面多余3.35mm；这是本条短路径的模型结论，不覆盖整个±5°或停用自由回落。1/3°/秒均不兼容旧0.25°/秒SDK wire限速，未自动修改。
- **负载：** J4名义逆动力学峰值最高约0.887Nm，模型上限2Nm、请求预算3.5Nm保持。抽查340份历史静止支持记录，残差叠加敏感性虽在保留15%预算线内，但当前附近样本0、J6仅余约0.014Nm；不能宣布新姿态承载或夹瓶能力通过。
- **验证与绑定：** 54项测试通过，包括48姿态几何扰动和12组顶点位移核对；13,384个SDK包独立按字节解码、连续性和输入/源码/模型哈希通过，力矩/位置接续计算差0。24项输入/资产、精确编译模型和源码快照保留Ubuntu；实际硬件构造尝试空、CAN打开/发送/使能/新相机/新模型请求均0。
- **历史保留：** 首轮分析错误假设夹爪全开，已按原记录更正；新增数学测试发现内部转向越界和测试夹爪扰动越界，分别修正计算与测试合法域。失败输出保留，未由此做真机重试。中间v2/v3分析亦保留，最终以v4及独立审计v3为准。
- **证据：** [中文报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1_REVIEW_20261028.md)、[完成与剩余工作](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_10_p1_offline_final_20261028.json)、[六组摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_review_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_independent_audit_20261028.json)、[54项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1_tests_20261028.log)。完整轨迹/包/模型在Ubuntu`runs/p1_review_20261028_v4`，审计`p1_audit_20261028_v3`，测试`p1_tests_20261028_v3`。
- **下一项P1b：** 将候选接入实际控制器计算，绑定计划化速度/wire/空间包络，使用当前姿态的启动、承载过渡和回程，整合原持续夹爪带电世代；通过离线闭环后再形成一次具体现场验收。P1整体真机资格、P2和瓶子接触均未通过，不重新做P0.4c、标定或旧微动作。

### 第11步：P1b实际控制器限速、启动/承载与回程（2026-10-28，软件与离线规划完成）

- **修改/注释：** 新增`runtime_scope.py`、`runtime_model_guard.py`、`scoped_references.py`、`verify_scoped_runtime.py`、`audit_scoped_runtime.py`及20项针对性测试。原`RuntimeActuationCore`/`EncodeOnlyOwner`显式接入scope，默认旧路径保留；同一原Bridge、J2、PersistentGripper与SDK参与新参考计算，不以理想支持代替实际控制代码。唯一CLI只增加`verify-scoped-runtime-offline`，没有带电入口。
- **独立计划：** 最后实录姿态作为数值种子，启动/回程不调用旧home/35°路线。新运行计划哈希`d56b2746dd68b32a52582ed2b405a99bd87fe550088130c590a2b31886b4c8f6`，scope哈希`867561b1db7015e7703d3c6ac2a1b3dd32e9fd1e16c6eee8bea871aa92640997`；保留原计划为base来源，不将更改后的home冒充原哈希。未来原生权限须绑定新计划/scope/场景；原授权不能覆盖。
- **范围筛选：** 1°/秒参考在实际链下桌面模型余量约0.12mm，0.75°/秒仍未满足新增2mm余量，均未作为最终范围。最终参考0.5°/秒、加速度2°/秒²，SDK命令上限1°/秒用于承载补偿；J2仍0.25°/秒及0.25°/秒²。参考六轴±0.5°、J2原锚点±0.25°，原预算、跟踪/时效和两秒保护不变。
- **启动与回程：** 原8秒增益/前馈承载过渡保持本次起点；handoff继承wire/ff、J2和夹爪，不重定位到测量偏差。READY增加十份稳定反馈及原J2稳定条件，12秒未稳定则结束。回程先从当前曲线位置/速度制动，再五次曲线回本次起点，保持5秒并核对到位/停用；夹爪只制动保持，不附加开合任务。
- **世代/时钟修正：** 活动owner建立正世代，错会话/世代在夹爪和SDK计算前拒绝；原只读generation0记录不提升。真实墙钟下控制积分保留原采样时刻，规划后不重新标记；实际发送门控仍看真实当前时间。回程共用墙钟/单调钟映射，规划延迟不能续期参考。新增实际采样回调`event_factory`为后续活动buffer接线准备，不把外部旧tick重标为当前。
- **连续模型检查与耗时：** 每步完整未来100ms多项式区间/极值、扫掠/参考制动及名义动力学样本在SDK前检查。多轴刹停的几何证明合并固定4窗口，保留全部分片边界/极值，解决初轮102ms计算峰值；最终真实墙钟几何/模型检查峰值约15.70ms。原跟踪阈值下另加2mm，新桌面要求36mm，最终两份运行最小下界37.50mm；自碰9.35、固定环境13.75、右侧45.77mm。
- **验证：** 124项通过，含20项本步及104项受影响回归。逻辑/真实墙钟假运行分别341/329组（均含1组零增益预装载），共5,360包独立解码；2,036条日志哈希链、原源身份、全部历史点对的wire限速及新计划绑定通过。名义解码差/限速超量0，参考最大接续差约2.08×10⁻⁹rad，J4编码请求峰值约0.996Nm/3.5Nm。
- **时长/真实性边界：** 逻辑运行共17.06逻辑秒；真实墙钟共16.79秒，其中启动8.61、策略数值夹具2.30、回程/保持/收尾5.79秒。真实墙钟控制间隔50.64–51.23ms，活动周期P99/最大22.28/29.56ms，控制至假回执最大29.38ms。这些没有真实CAN、相机或模型负载，不能称真机实时资格。夹具强制保持前8秒，之后为阻尼准静态非零重力模型，缺少惯性/实测摩擦；现场只有立柱，没有臂杆托架，真实启动承载仍待验收。
- **原值与历史：** 逻辑/墙钟分别11/8行进入控制计算，差异来自固定派生源时间与实际调度、余量门控；新合成场景有独立时钟/会话，原generation0和源时间保留在派生记录，非本轮真实π输入。v1–v6与原失败全部保留，未由软件失败做真机重试。P1a旧源码哈希对应其保存快照；新改动是P1b版本，冻结95项组件来源未变。
- **证据：** [中文报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1B_REVIEW_20261028.md)、[完成绑定](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_11_p1b_final_20261028.json)、[独立运行计划](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_runtime_plan_20261028.json)、[原始摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_runtime_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_independent_audit_20261028.json)、[124项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1b_tests_20261028.log)。Ubuntu全量`runs/p1b_runtime_20261028_v7`，审计`p1b_audit_20261028_v2`，完成绑定`p1b_completion_20261028_v1`。
- **下一项P1c：** 先完成活动owner→实时观测/异步π/滚动buffer的软件编排，再准备一次具体有界硬件资格方案；新鲜观测进入真实π时才需AutoDL。当前P1b的真实CAN/控制帧/新采图/新推理均0，没有启动电机，不重新标定或做旧验收。P1整体、P2及瓶子接触均未通过。

### 第12步：P1c活动所有者实时观测接线与本次有界真机资格（2026-10-28，已完成）

**最终v11完成记录，后续历史段不代表当前待办：** [本轮报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P1C_RESULT_20261028.md)、[原运行摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_governor_hardware_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_governor_hardware_audit_20261028.json)、[有界完成JSON](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_12_p1c_qualified_20261028.json)。199项回归通过；当前准备`c6486536c2065d89b7fc3d3b5573f2f86046be7cd75ed3fec356b0bf1519d4d7`，计划`81246bb09b55351fbc60d18ef3edc8cccc3e906c31d5ebf593e6c606345ac1f6`，scope`5c42c97d19823733223b81708e982906be5925b5da9130393b9c7bc509a23653`。105活动观测/24真实响应，240行全部核销/78消费，3,280包；最大臂轴跟踪0.126104°满足原0.25°，J3/J5实测同向，正常稳定回位/八轴停用通过。现场“方向和停止正常，未见异常”。

**修改及注释：** 非J2轴达到0.10°实测误差时平滑制动参考、回到0.05°恢复；保持0.25°/秒及1°/秒²，暂停计入原6秒，不改变时间戳/原动作/输出/硬停。J2不参与。旧v7/v8完整回程但跟踪未达标，说明仅降低固定速率不足；当前实测通过，但起点和策略不同，不把前后峰值全部归因新调度。原始报告及通用owner `physical_tracking_qualified=false`不改写；由P1c专属报告、独立审计和用户观察共同完成这一次有界资格。

**下一项：** 按P2复用已保存数据分析任务方向/进展与所需包络，不重跑6秒、35°或旧组件。瓶子接触/保持/释放及更大速度/范围仍须独立方案；夹爪末态打开。以下v9/v8等段落均是历史。

**当前v9断点：** v6（165项等待修正版）在活动阶段因反向段内部极值越界停用，没有进入回程；20真实响应、64行消费、1,888包，八轴确认停用、CAN无错，现场反馈“正常”。策略期跟踪峰值约0.39°，未达原0.25°。已逐拍精确重放76拍，定位反向段端点虽回到边界、内部多出约2.9×10⁻⁷rad；新解析约束直接限制内部转向点，原容差不变。修正候选前76拍差0、失败段及其完整未来100ms模型证明通过；194项相关测试/完整模拟/独立审计通过（3,280包、240行、83消费）。一个更早相机反馈重建已过期，不当作原故障证据。曾尝试同步0.25→0.5°验收候选，被自动审核以缺少明确批准拒绝；候选已撤回，Ubuntu未接收，当前资格仍0.25°。准备`d28414a4d27523d1593f78252fc64fe59d83e3643daea09f0f58e9aa0e08054f`，计划`946e198d9e44faecc034b9c1a84461f4133a8e4882c91268d8e80fa5a6d95b2e`，scope`9bd2500b2ccc96a7c94169443435aa4f6755b4323f58a21cfb7ff48e94ffe6fa`，仅数学约束更严格，原等待5–10秒、全部硬停和预算保留。当前等待[按原标准接续](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/HARDWARE_ACCEPTANCE_REVIEW_20261028.md)的现场确认，不能自动重试。下方为历史。

**当前v8断点：** v5已实际贯通活动双相机/状态→真实π→滚动动作→CAN：24响应、240行完整记账、73行消费、3,192包，原时序/预算/限速和策略期实测位移/跟踪均通过独立子链审计。现场反馈“全都正常”，八轴正常停用。尚缺回程稳定：位置达标/J2合格，J4在5秒保持末段跳动8编码步，超过2步，整体失败保留。已只增加有固定截止的稳定等待：至少原5秒、至多10秒，条件不变、不续期，总40秒及所有运行保护不变。165项回归/完整模拟/独立审计通过，当前准备`559d6f76a517036b753f0aaedbb9122f3d33ae4d5b22e0ddeca2ed02ab39a7e0`，计划`8a70bc1d0351f9948ad31c032950ddbfe28fb8d389e82e25eb72f98dd10f9700`，scope`d7c904787f4fc3ddb2be1129fda1fad6e9a6bb3538449342d7b7fd328f2d0d6d`，待[回位修正版](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/HARDWARE_ACCEPTANCE_REVIEW_20261028.md)当前现场确认。已完成链路及旧组件不重新单项验收；下方为历史。

**当前v7起点更新：** 用户批准v6后，v3运行因停用期间J1/J4变化约0.92°/0.74°在使能前拒绝，控制/使能0；没有扩大0.003rad容差。以17:44:39新取得的实际停用姿态重建相同范围，完整模拟及独立审计通过：24响应/240行、82行消费、3,256包，周期最大29.18ms，桌面下界37.206mm。程序完全复用v6，163项回归未重做；辅助假运行脚本首轮缺少spawn入口保护失败，修正后完整运行通过，均无硬件访问，原记录保留。当前准备`0df18efd889a6c3492de13e8675e99d7e54ecef76911e0a0fb1fcb3597bbc592`、计划`e92124251e12a9e5c5810592e1454dc73b6d120b928a2a5ed5f65d09512230ec`、scope`5ea4414c5719d7bb7a1c7327f40d3f2146a36c732d08af9940dd9782f484e127`。等待当前起点的独立接续现场确认，不能自动重启；下方v6/v5均为历史。

**最新v6断点：** 已在用户确认后执行v2真机；承载过渡进入READY，活动切换第一拍累计门控年龄102.606ms而结束，π请求/响应0，不能称闭环已完成。1,272包全部有提交记录且独立解码预算差0、CAN无错误。程序当时`STOP_UNCONFIRMED`，发送了主/后备共48停用帧；随后独立0.5秒查询22份状态确认八轴停用，用户说“没断电，停稳了”。原失败不改写。已将线程启动与IK对象构造移到使能前、READY只开门闩；停用后审计有限批次256帧，正常控制64帧及100ms/输出保护不变，补记停用读取异常。163项回归、完整模拟运行/独立审计通过，24响应/240行核销、85行消费、3,240包，周期最大45.01ms；尚无修正后的真机结果。新准备`be63d0ea9ef9f7d8e00c1aa14f1fd6cf181ef1029b3960f104e7560a7aa70174`，新计划`c4f9fedda8fd624fc996827b01b5542448b9273639b51e722a33d5224e706a66`，scope`0d61e0f2ba4db12ee6f4ca96c2c7d607aba8a2b30d8228da5573bbe8fafa14a8`，绑定已取得的故障后停用起点。当前等待[修正版方案](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/HARDWARE_ACCEPTANCE_REVIEW_20261028.md)的独立接续确认；下方均为历史进度。

**当前接续更新：** 首次运行在PREFLIGHT因相机准备后旧反馈166ms结束，实际控制/使能/停用均0，八轴仍停用。新增仅首次使能前可用的新内核反馈握手，预装载或使能后禁止刷新；原100ms保护不变。159项回归和完整模拟运行/独立审计通过，最终24响应/240行核销、84行消费、3,256包，控制间隔50.803–53.002ms，周期最大39.918ms。真实停用准备的双相机/模型握手及新反馈也通过，344帧纯查询、控制0。Windows模型转发退出已用原权限恢复，无新公钥。准备摘要改为`dea98f0f5e55ac02b003bc769ca4fc30a76718ae6811a9f4caacc4f18282738d`，计划/scope/动作范围不变。当前待新的现场观察确认；下方157项记录是初版历史，全部保留。

- **修改与注释：** 新增`active_policy.py`、`active_runtime.py`、`episode_contract.py`、模拟stdio夹具、17项针对性测试及独立`audit_active_runtime.py`。`camera_source`可订阅同一owner邮箱；Ingress只校验/交接，不在后台推进第二份运行buffer。准备相机和worker在停用PREFLIGHT完成，READY后新活动世代才能产出策略观测。网络/NPZ/写盘在后台，控制线程不等待模型。
- **时序修正：** 最终调度同时考虑上一次周期起点和实际参考采样时刻，保持缓冲最小50ms，不改时间戳或补发；图像生产轮询改为20Hz，避免重复复制；小矩阵本地BLAS固定单线程，避免与相机/记录竞争。原100ms保护不变；原v1–v3记录仍保留，没有据此反复启动真机。
- **证据：** [157项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_tests_20261028.log)、[软件完整摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_software_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_software_audit_20261028.json)、[冻结准备](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p1c_preparation_20261028.json)。88份模拟观测/24响应，240行全部核销，82行消费，3,224包；1,503事件链通过，名义预算差/全历史点对限速超量0。模拟周期P99/最大32.84/37.58ms；不是实物承载或真实相机/GPU证据。
- **实物绑定：** 当前姿态仅查询0.5秒，22份状态，8模式+184状态查询，控制/使能/停用0帧，八轴停用/CAN健康。J4约19.92°、夹爪44.56°；与P1b数值种子一致，但新scope绑定本轮真实查询摘要，不盲用旧身份。
- **验收范围：** [方案](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/HARDWARE_ACCEPTANCE_REVIEW_20261028.md)绑定准备摘要`78c4615a67f494515b46fef8dceab6119d83496c35b0561b28212f45788721dd`；新运行计划`1a58d4d8cd050ad8be75a4242c3694baeb3fc56b2d20aea14d0b9b887ad3987a`，scope`8371076f8529a11f580341277b298b72413762cfacb16056ed98bf8423c7a45c`。臂部/预算继承P1b，夹爪额外限制参考变化≤0.18rad；不接触瓶子、不自动重试。尚未生成带电许可，等待当前观察条件确认。

### 第13步：P2任务方向、时效与工作区分析（2026-10-28，离线完成）

- **本步修改：** 新增`analyze_p2_task_progress_20261028.py`、独立核验器及[中文报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P2_TASK_PROGRESS_REVIEW_20261028.md)。只读已有105观测/24响应/117拍，没有修改当前冻结控制器、策略原值、场景、输出和0.25°验收；CAN/相机/新推理/运动0。初次缺Pillow在输出前结束，改用标准库无损PNG，不安装依赖，历史记录保留。
- **来源与复核：** [最终摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2_task_progress_final_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2_task_progress_audit_20261028.json)、[逐拍诊断](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2_task_progress_trace_20261028.jsonl)、[完成JSON](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_13_p2_progress_analysis_20261028.json)。239源文件哈希、117拍参考差0、6图逐像素、独立URDF/FK/方向通过；128角点+1,024随机点为解析上界的数值核查，不替代证明。
- **分析结论：** 78缓冲消费≠37有效臂参考≠物理到位，41行因原100ms未来时效余量转制动；37有效行按旧名义场景有33行背离瓶子，速度投影中位数2.66%。参考盒TCP位移解析上界21.97mm，目标中心274.7mm，无法直接将同小范围延时当作任务方案。亚毫米FK变化不作独立光学计量。
- **夹爪语义核实：** 全部240行81开/159合；缓冲78行19开/59合；有效准入37行9开/28合。有效意图6段对应6路径，重复31行未续期；最后闭合仅推进约2.25秒虚拟时间，尚近全开。更正本轮只看首响应时“一直打开”的初步判断，保留原记录，不再测试单夹爪端点。
- **现场信息待补：** 保存的主/腕224图无法清楚确认红盖目标，已一次性询问用户当前身份/高台/可见性。所有关于瓶子的数值为旧近似场景的条件诊断，目标不明确前不产生新抓取坐标。当前没有新增带电许可或接触资格。
- **下一项：** P2b.1目标/画面对应→P2b.2任务方向及任务工作区适配；不重复P1c、小盒6秒、旧35°或夹爪/J2验收。先做可审查软件/范围，再确认相应真实现场。AutoDL最后记录仍开启，本轮未推理或关机。

### 第14步：P2b纯视觉任务输入与调整后新视角（2026-10-28，输入接入完成）

- **用户指令：** “自己使用pi策略识别，不要依靠给定位置”。停止将手填距离/台高写入任务提示，撤下此前补量问题，不以给定点的方向评分来判断识别。纯视觉不是已证明零样本抓取成功。
- **修改及注释：** `active_runtime.PROMPT`改为只描述红盖空瓶，注释明确旧准备哈希失效、新运行需重新绑定；同一个`diagnose_p2b_target_policy_20261028.py`增加`--visual-only`/`--view-adjusted`，没有为每个姿态复制执行器。物理控制参数、输出和0.25°标准不变。所有旧冻结源码/运行/审计保留。
- **新视角经过：** 第一次纯视觉图中前景机械结构遮挡瓶身，原图保留，没有据其输出判策略错误；用户随后“视角已调整”。最终主视角红盖瓶清楚可见，腕视角仍是桌板/结构。调整后的3次真实π全部只读，没有启动/停用或接触动作。
- **证据：** [本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/P2B_VISUAL_INPUT_REVIEW_20261028.md)、[完成JSON](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_14_p2b_visual_input_20261028.json)、[策略诊断](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_visual_adjusted_policy_20261028.json)、[只读原摘要](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_visual_adjusted_pipeline_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_visual_adjusted_audit_20261028.json)。3/3响应、30行核销/15消费/15替换或过期，103份停用反馈，真实控制0；往返均212.19ms、最早源至响应均259.08ms，generation0未提升。
- **环境自动感知检查：** sysfs确认Intel RealSense Depth Camera436；机器人Python3.12.15尚无pyrealsense2及RealSense ROS包，当前只采RGB。搜索现有标定命名未找到可直接复用内外参，不能断言其他配置完全没有。没有安装软件、开深度流、重启Ubuntu或更改USB控制器。
- **下一项：** P2b.3自动视觉/深度环境约束与任务工作区，后续完整连续任务/接触监督仍未完成。不重复P1c、小动作、夹爪/J2，不再追问水瓶XYZ；旧场景与旧许可均不能自动覆盖新布置。

### 第15步：P2b.3a/b真实深度环境观测与拒绝适配（2026-10-28，子步骤完成）

- **范围：** 完成深度输入、相机坐标观测及纯计算拒绝适配，P2b.3整体/自动避碰/任务抓取仍未完成。没有改变电机增益/输出/速度/原0.25°标准，没有控制/推理或右臂读控，不重做旧电机验收。
- **实现与注释：** `inspect_depth_device.py`读取厂家能力；`capture_rgbd_environment.py`用独立SDK采RGB/深度，原始几何与纹理分开，保留原时戳；`depth_environment.py`提取候选平面/1cm占据体素并在缺外参、旧视角/旧帧、过期、未知空间或重叠时拒绝；`analyze_rgbd_environment.py`只处理保存数据，`audit_rgbd_environment.py`独立验证。当前适配器未成为活动RuntimeModelGuard完整放行依据。
- **测试与数据：** 最终5秒收到55组，三份有界有效深度75.49%/80.36%/80.37%，占据体素13,891/14,803/14,675；12项纯CPU测试通过。3,000点SDK反投影差0、全像素Z值精确符合SDK float32、体素/缺外参拒绝通过；这些是数值一致性，不是实物定位精度。
- **保留失败：** 初次审计发现SDK色彩映射的遮挡过滤把部分几何顶点置零，原失败/数据保留。改用两个点云处理器，原生几何从不map_to颜色，只补采一次5秒数据；远距离浮点舍入用全像素SDK float32运算精确验证，原有界数据误差标准不放宽。
- **依赖/配置：** 官方SDK固定2.57.7.10387放在`vendor/realsense_2_57_7_10387`，未替换原控制环境依赖；没有驱动/固件/VMX/USB修改或新增公钥。厂内深度→RGB外参只用于D436内部，不是相机→机械臂变换。现有Kinect传感器配置明确占位、ZED安装宏不是当前主相机；没有生成伪外参。
- **证据：** [报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/DEPTH_ENVIRONMENT_REVIEW_20261028.md)、[范围JSON](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_15_p2b_depth_input_20261028.json)、[最终采集](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_rgbd_capture_native_20261028.json)、[环境分析](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_environment_20261028.json)、[独立审计](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_audit_native_20261028.json)、[12项测试](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/depth_environment_tests_final_20261028.log)。大点云保留Ubuntu，未覆盖旧输出。
- **结束状态：** 半秒只读查询23份反馈，八轴停用/CAN健康，200模式/状态查询、真实控制/使能/停用0，右臂不读控；[当前状态](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/p2b_depth_post_state_20261028.json)。AutoDL未调用也未关机。
- **下一项：** P2b.3c当前相机→机械臂注册与可观测性验证，再做机器人坐标环境融合和任务扫掠；不要求水瓶XYZ，不重复电机跟踪/夹爪端点。不能把本步相机观测通过写成自动避碰或新动作范围放行。

## 第16步记录：相机注册估计与独立验证（2026-10-28）

**当前第16步（2026-10-28）：名义相机→左臂变换已建立，独立精度尚未通过。** 最终视角四个底板角真实可见，A/B/C求解、D留出误差4.135mm；图像求姿态重投影0.132–0.173px。三帧臂部核对及精确视觉三角网格中，腕部95分位仍约13.2mm，超过本次10mm诊断标准；29项CPU测试/独立审计通过不等于标定合格。候选明确`validated=false`，未装入活动控制器。最终286份查询确认八轴停用、控制/π0，原27份控制源未改。见[本步报告](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/CAMERA_REGISTRATION_REVIEW_20261028.md)和[范围记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/step_16_camera_registration_20261028.json)。下一项只复用保存数据精化和误差界验证；不重复电机验收、不要求水瓶XYZ。当前相机已改变，旧视角记录均保留为历史，不能混用外参。

**完成与断点：** 名义矩阵已保存，真实D留出及数学核验通过；精确视觉腕部95分位13.20mm未通过10mm。安装高度偏差假设经单变量诊断未解释残差，未改变698mm官方模型或零位。没有未答的瓶位/视角问题。下一项P2b.3c.3，保持相机固定，只做已有数据精化；若独立物理基准确实不足，再准备明确锚定底板的标记板。

## 9. AutoDL / π 策略何时需要开机

**2026-10-28已完成P1c本次真实闭环资格；AutoDL模型最后记录开启，本轮未关机。** 下一项复用保存数据的任务进展/包络分析不需要新推理；实际扩大策略执行范围或P3在线任务时才需要π。下表记录通用依赖，历史停机记录保留。

| 工作 | 是否需要开启 AutoDL 和 π 推理 |
|---|---|
| P0.3：末端增量到 OpenArm 连续参考转换 | 不需要，复用已有真实预测与本地模型 |
| P0.4：底层控制的离线集成、仿真/录制回放 | 不需要 |
| P0.4：新鲜双相机/当前状态→真实 checkpoint→缓冲 | **需要，这是首次重新开机节点**；先说明具体只读联调范围 |
| P0.5、P0.6：夹爪接口、记录系统的离线开发与检查 | 不需要持续开启 |
| P1：离线轨迹、负载、碰撞及故障模型检查 | 不需要 |
| P1：真实推理响应/端到端延迟复核 | 需要，可集中在进入 P2 前做 |
| P2：真正由 π 驱动的连续真机闭环 | 需要，另有对应现场与动作范围确认 |
| P3：由 π 完成瓶子任务 | 需要 |

2026-10-27 本次停机记录：

- 检查时仅模型 PID 1719 占用 GPU，没有发现其他 OpenPI 训练/评估任务。
- 精确核对命令后发送 SIGTERM，模型退出、8001 端口关闭；等待驱动释放后，GPU 进程查询为空。
- 执行官方 `/usr/bin/shutdown`，命令退出码 0；关机后的 SSH 验证返回连接关闭。没有重新开机，没有直接核验控制台计费页面。
- checkpoint 目录关机前仍在；未删除 checkpoint、数据或历史日志；没有向机器人发命令。最初的驱动释放瞬间读数单独保留，没有覆盖成另一份结果。
- 证据：[最终停机记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/autodl_shutdown_20261027.json)、[模型停止时的原始记录](D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/evidence/autodl_model_stop_20261027.json)。

平台依据：[官方命令关机说明](https://api.autodl.com/docs/save_money/)、[按量计费规则](https://api.autodl.com/docs/price/)。停止 Python 推理进程与实例关机是两件事；按量实例的运行计费以实例开关机为准，单独付费的存储等项目有各自计费规则。

后续到达真实在线联调节点时，再告知用户开机及具体用途；若 SSH 地址改变，继续使用规定的 alias 更新 helper。不为了普通离线修改要求开 GPU，也不自动续期模型公钥。
