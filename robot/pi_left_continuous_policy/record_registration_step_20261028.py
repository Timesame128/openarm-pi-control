"""Archive step 16 and update the existing Markdown handoff, local files only."""
import hashlib,json
from pathlib import Path
root=Path(__file__).resolve().parent;workspace=root.parent;e=root/'evidence'
read=lambda p:json.loads(p.read_text(encoding='utf-8'))
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
d=read(e/'registration_final_20261028.json');a=read(e/'registration_final_audit_20261028.json')
s=read(e/'registration_final_static_20261028.json');g=read(e/'registration_final_geometry_20261028.json')
v=read(e/'registration_visual_surface_audit_20261028.json');candidate=read(e/'registration_nominal_NOT_RELEASED_20261028.json')
assert a['passed'] and not a['registration_validated'] and not candidate['validated']
assert sha(e/'registration_final_20261028.json')==a['final_summary_sha256']==v['source_registration_sha256']
assert sha(e/'registration_final_static_20261028.json')==a['static_capture_sha256']
assert sha(e/'registration_final_geometry_20261028.json')==a['geometry_sha256']
assert sha(e/'registration_nominal_NOT_RELEASED_20261028.json')==a['nominal_registration_sha256']
assert v['source_sha256']==sha(root/'audit_visual_surface_difference.py')
for name,digest in a['source_snapshots_sha256'].items():assert sha(root/name)==digest,name
assert s['passed'] and a['final_query_snapshots']==286 and a['control_frames']==0
report_path=root/'CAMERA_REGISTRATION_REVIEW_20261028.md'
link='D:/Experiment/autodl-openpi-control/pi_left_continuous_policy/'
report=f'''# P2b.3c：相机→左臂坐标变换及独立核验

2026-10-28，北京时间。**名义坐标变换已建立，轴向、尺度、真实第四角和矩阵数学核验完成；完整精度验收尚未通过。** 本步没有使能电机，没有运行π，没有修改既有控制器或关节零位。当前候选明确标记`validated=false`，没有安装到活动避碰链路。

## 当前结果

| 检查 | 结果与含义 |
|---|---|
| 真实外部基准 | 官方标准底板250×190mm、厚8mm；最终视角A/B/C/D四角全部真实可见 |
| 深度几何独立验证 | A/B/C求解，D不参与拟合；D误差4.135mm |
| 图像独立求姿态 | 厂家畸变模型去畸变后、四条真实外缘求交，中心化SQPnP；没有用深度拟合图像姿态 |
| 图像重投影 | 0.132–0.173像素；这是图像一致性，不等于毫米级实物精度 |
| 坐标方向 | 深度光学帧→`openarm_left_base_link`，米，右手刚体变换，实测向上法向一致；180°反向候选的臂部偏差约0.2–0.3m，被排除 |
| 矩阵/逆变换 | SO(3)、齐次矩阵、厂家深度→彩色方向独立核对；往返最大差8.88×10⁻¹⁶m，仅为数学检查 |
| 桌面独立点 | 最终图像候选下，实际观测桌面内点Z误差95分位7.66mm；没有只比较平面参数就宣称全桌面误差 |
| 臂部碰撞网格核对 | 三份保存深度的壳体/腕部95分位约11–14mm，尚未满足本次10mm诊断标准 |
| 精确视觉三角网格核对 | 最后一帧壳体95分位9.91mm、腕部13.20mm；腕部仍未通过，不能把剩余误差全归因于网格简化 |
| 安装高度假设 | 壳体单独拟合的一维高度变化约−2.10mm、目标改善约0.4%，未消除腕部误差；原模型、安装高和零位均未改 |
| 软件验证 | 29项相关CPU测试通过；独立来源/矩阵/三帧/状态哈希链审计通过；审计通过不等于标定合格 |
| 最终硬件记录 | 286份只读反馈，2,304个模式/状态查询，控制/使能/停用0，八轴停用、CAN健康，右臂不读控；相机/编码器源时间最近配对最大8.39ms |

细指尖区域保留了更大的离群误差；背景混合、遮挡、表面反射、区域标注和模型差异尚未完全区分，没有删掉这些失败结果后宣称精确接触合格。当前也没有实物最坏误差上界，因此没有生成伪造的`position_uncertainty_bound_m`。

## 已建立的名义变换

列向量约定：`p_left_base = T_left_base_from_depth_camera @ p_depth_camera`。光学坐标X向右、Y向下、Z向前；目标坐标采用现有官方左臂基座约定。下表仅为便于审阅的舍入显示，完整精度见[名义矩阵JSON]({link}evidence/registration_nominal_NOT_RELEASED_20261028.json)，该文件明确未放行。

```text
T_left_base_from_depth_camera ≈
[[ 0.020210, -0.574755,  0.818076, -0.622983],
 [-0.999553, -0.029638,  0.003871, -0.016052],
 [ 0.022021, -0.817789, -0.575097,  0.007052],
 [ 0,         0,         0,         1       ]]
```

矩阵只对应最终固定视角`p2b_registration_static_20261028_v3_D_visible`和记录的D436序列摘要。相机再次移动就失效，不能恢复先前瓶子视角后继续套用。新一帧仍需按原接口核验相机姿态和时效，不能给旧深度重新打时间戳。

![最终四个真实底板角]({link}evidence/registration_final_actual_corners_20261028.png)

最终视角中的红盖目标未完整清楚呈现；后续π输入仍需单独检查对象可见性。标定通过之前不恢复相机去“试抓”，也不以这张画面冒充先前纯视觉输入已通过的视角。

## 本次做了什么，没有重复什么

先复用已有RGB-D和编码器构造官方CAD表面，从72个朝向搜索，发现静态表面ICP存在近似等价解。旧相机数据与编码器相隔约226秒，只作诊断，未当同步标定。随后三次5秒采集分别对应必要的静态时间配对及用户两次调整视角；每次都有独立视角和输出目录，没有重跑电机验收、标定运动、旧35°路线或π推理。

用户第一次调整后D仍被柱体遮挡，保存“延长线推算D”的失败候选；第二次调整后四角都已可见，改为真实D留出验证。旧数据、错误候选和失败进程输出均保留，没有覆盖或用后来的视角补写旧记录。源代码快照随最终审计保存。

方法参考：[OpenCV官方PnP坐标方向与多解说明](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)、[Open3D官方ICP说明](https://www.open3d.org/docs/release/tutorial/pipelines/icp_registration.html)。ICP低残差、局部满秩、低重投影误差均不能单独证明外参实物精度。

## 接续点与完成条件

- [x] P2b.3c.1：当前视角名义外参、真实底板四角、单位/坐标方向和源时间绑定。
- [x] P2b.3c.2：真实D留出、桌面、三帧臂部和官方视觉三角网格交叉检查，失败及歧义正确保留。
- [ ] P2b.3c.3：复用当前三帧，对残差作按像素/部件的误差向量分析；将拟合部件与腕部/D留出部件分开，完成精化及独立精度/误差界验证。不得把10mm改大来宣布成功。
- [ ] P2b.3c.4：仅在精度、误差界和当前帧姿态验证具备证据后，生成已验证外参并接入环境；当前`validated=false`继续由原门控拒绝。
- [ ] P2b.3d：机器人坐标环境融合、未知区域和具体任务包络/连续扫掠；精确抓瓶和新范围运动均尚未完成。

目前不需要新π，不需要测水瓶XYZ，不需要再移动机械臂。先保持当前相机固定，复用保存数据。若现有自然结构仍不足以分离误差，再准备有已知底板安装关系的独立标记板；无锚定标记板自身的相机位姿不能当相机→机械臂外参。

## 证据与入口

- [最终求解]({link}evidence/registration_final_20261028.json)、[独立审计]({link}evidence/registration_final_audit_20261028.json)、[精确视觉表面对照]({link}evidence/registration_visual_surface_audit_20261028.json)。
- [最终只读配对采集]({link}evidence/registration_final_static_20261028.json)、[查询所有者]({link}evidence/registration_final_query_owner_20261028.json)、[CAD来源]({link}evidence/registration_final_geometry_20261028.json)。
- 主求解：[register_final_baseplate.py]({link}register_final_baseplate.py)；数学模块：[camera_registration.py]({link}camera_registration.py)；独立审计：[audit_final_baseplate_registration.py]({link}audit_final_baseplate_registration.py)。这些脚本是保存数据分析，不是电机执行入口。
- 大点云、原始深度、状态日志和冻结源码在Ubuntu `/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy/runs/`，保留各个唯一目录。本地JSON是只读证据副本。
'''
with report_path.open('x',encoding='utf-8') as f:f.write(report)
step=dict(step=16,date='2026-10-28',analysis_completed=True,coordinate_estimate_established=True,
    registration_validated=False,execution_eligible=False,hardware_control=False,new_inference_requests=0,
    controller_changed=False,new_hardware_authorization=False,user_bottle_xyz_used=False,
    camera_view_fixed_epoch=d['view_epoch'],final_summary_sha256=sha(e/'registration_final_20261028.json'),
    audit_summary_sha256=sha(e/'registration_final_audit_20261028.json'),visual_surface_audit_sha256=sha(e/'registration_visual_surface_audit_20261028.json'),
    nominal_registration_sha256=sha(e/'registration_nominal_NOT_RELEASED_20261028.json'),
    tests=dict(command='python -m unittest test_camera_registration test_depth_environment -v',passed=29,failed=0,observed_exit_code=0),
    nominal_transform_not_installed=True,physical_uncertainty_bound_m=None,
    next_step='P2b.3c.3 refine saved-data calibration with D/wrist held out and establish error bounds; no threshold widening or motor retest',
    report_sha256=sha(report_path))
with (e/'step_16_camera_registration_20261028.json').open('x',encoding='utf-8') as f:json.dump(step,f,ensure_ascii=False,indent=2)
prefix=f'''**当前第16步（2026-10-28）：名义相机→左臂变换已建立，独立精度尚未通过。** 最终视角四个底板角真实可见，A/B/C求解、D留出误差4.135mm；图像求姿态重投影0.132–0.173px。三帧臂部核对及精确视觉三角网格中，腕部95分位仍约13.2mm，超过本次10mm诊断标准；29项CPU测试/独立审计通过不等于标定合格。候选明确`validated=false`，未装入活动控制器。最终286份查询确认八轴停用、控制/π0，原27份控制源未改。见[本步报告]({link}CAMERA_REGISTRATION_REVIEW_20261028.md)和[范围记录]({link}evidence/step_16_camera_registration_20261028.json)。下一项只复用保存数据精化和误差界验证；不重复电机验收、不要求水瓶XYZ。当前相机已改变，旧视角记录均保留为历史，不能混用外参。

'''
def prepend_after_heading(path,text):
    original=path.read_text(encoding='utf-8')
    if '**当前第16步（2026-10-28）' in original:raise ValueError('Step16 already present: '+str(path))
    at=original.index('\n')+1
    path.write_text(original[:at]+'\n'+text+original[at:].lstrip('\n'),encoding='utf-8')
for path in (workspace/'PI05_START_HERE.md',workspace/'docs/pi05/NEXT_STEPS.md',root/'README.md',root/'DEPTH_ENVIRONMENT_REVIEW_20261028.md'):
    prepend_after_heading(path,prefix)
todo=workspace/'docs/pi05/NEXT_STEPS.md';text=todo.read_text(encoding='utf-8')
old='- [ ] **P2b.3c：当前视角的相机→机械臂完整注册。** 现有MoveIt三维传感器配置是占位，标准ZED宏不能套用D436；目前无已验证完整外参。用保存RGB-D、当前编码器与标准机器人几何推进可观测性/独立残差/视角绑定验证，不能用单桌面平面或单位矩阵冒充完整6自由度注册。不要求人工水瓶XYZ。'
new='''- [x] **P2b.3c.1：当前视角名义外参建立。** 最终底板四角可见、单位/右手坐标/向上方向核对，图像SQPnP与深度几何分别求解，真实D留出4.135mm；候选未发布。
- [x] **P2b.3c.2：独立核验与失败归档。** 三份深度、实际桌面点、腕部/壳体和官方视觉三角表面完成核对；29项相关测试及独立来源审计通过，腕部精度不合格事实保留。
- [ ] **P2b.3c.3：外参精化、独立精度及物理误差界。** 当前名义变换已存在，不再从找SDK/采图/电机测试开始。先复用最终三帧分离残差来源，拟合与D/腕部留出分开；不得放宽10mm诊断标准或由残差杜撰最坏误差界。不要求瓶子XYZ。
- [ ] **P2b.3c.4：已验证外参发布与每帧姿态/时效绑定。** 当前`validated=false`、未知误差界继续拒绝；候选未进入控制器，P2b.3c整体尚未验收。'''
assert old in text;text=text.replace(old,new,1)
section='## 第16步记录：相机注册估计与独立验证（2026-10-28）\n\n'+prefix+'**完成与断点：** 名义矩阵已保存，真实D留出及数学核验通过；精确视觉腕部95分位13.20mm未通过10mm。安装高度偏差假设经单变量诊断未解释残差，未改变698mm官方模型或零位。没有未答的瓶位/视角问题。下一项P2b.3c.3，保持相机固定，只做已有数据精化；若独立物理基准确实不足，再准备明确锚定底板的标记板。\n\n'
marker='## 9. AutoDL / π 策略何时需要开机';assert marker in text;text=text.replace(marker,section+marker,1);todo.write_text(text,encoding='utf-8')
index=workspace/'docs/pi05/FILE_INDEX.md'
prepend_after_heading(index,prefix+f'''本步主要文件：[坐标注册报告]({link}CAMERA_REGISTRATION_REVIEW_20261028.md)、[未发布的名义矩阵]({link}evidence/registration_nominal_NOT_RELEASED_20261028.json)、[最终审计]({link}evidence/registration_final_audit_20261028.json)、[真实四角画面]({link}evidence/registration_final_actual_corners_20261028.png)。

代码接续只从`register_final_baseplate.py`、`camera_registration.py`、`audit_final_baseplate_registration.py`和`audit_visual_surface_difference.py`查看；`inspect_*`/`diagnose_*`及旧输出保留为探索记录，不是执行入口。参考[固定包README]({link}README.md)。

''')
print(json.dumps(dict(passed=True,step=16,registration_validated=False,report=str(report_path),markdown_updated=6),ensure_ascii=False))
