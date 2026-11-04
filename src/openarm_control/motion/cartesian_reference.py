"""P0.3 纯 CPU 连续关节参考提案；不编码/发送电机命令。"""
from dataclasses import dataclass, asdict
import math

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation
from openarm_control.policy.limits import POLICY_MAX_AGE_S

DEG = math.pi/180.


def finite(value, shape):
    out = np.asarray(value, dtype=float)
    if out.shape != shape or not np.isfinite(out).all():
        raise ValueError('Expected finite array '+str(shape))
    return out.copy()


def rigid(value):
    out = finite(value, (4, 4))
    r = out[:3, :3]
    if (not np.allclose(out[3], [0, 0, 0, 1], atol=1e-10)
            or not np.allclose(r.T@r, np.eye(3), atol=1e-9)
            or not np.isclose(np.linalg.det(r), 1., atol=1e-9)):
        raise ValueError('Expected a proper rigid transform')
    return out


class Registration:
    """T_A_B 把 B 中坐标映射到 A；矩阵和零位映射在运行中不可变。"""
    def __init__(self, world_from_base, tcp_to_eef, sign, offset):
        self.world_from_base = rigid(world_from_base)
        self.tcp_to_eef = rigid(tcp_to_eef)
        self.sign = finite(sign, (7,))
        self.offset = finite(offset, (7,))
        if not np.isin(self.sign, [-1., 1.]).all():
            raise ValueError('Motor signs must be +/-1')
        for a in (self.world_from_base, self.tcp_to_eef, self.sign, self.offset):
            a.setflags(write=False)

    def model_q(self, raw):
        return self.sign*finite(raw, (7,))+self.offset


def native_targets(base_tcp, action, registration):
    """保留原生目标：.05m/.5rad；不额外缩放，也不再乘一个 dt。

    ΔR 左乘策略世界中的当前 EEF。先处理工具偏移，再转换回 TCP；
    非零工具平移下，不能只交换欧拉角或只旋转平移向量来代替。
    """
    current = rigid(base_tcp)
    action = finite(action, (7,))
    scaled = np.clip(action[:6], -1., 1.)*np.array([.05]*3+[.5]*3)
    world_eef = registration.world_from_base@current@registration.tcp_to_eef
    target = world_eef.copy()
    target[:3, 3] += scaled[:3]
    target[:3, :3] = Rotation.from_rotvec(scaled[3:]).as_matrix()@world_eef[:3, :3]
    base_target = np.linalg.inv(registration.world_from_base)@target@np.linalg.inv(registration.tcp_to_eef)
    return dict(world_eef_current=world_eef, world_eef_target=target,
                base_tcp_target=base_target, native_delta=scaled,
                gripper_value=float(action[6]),
                gripper_intent='close' if action[6]>0 else 'open' if action[6]<0 else 'hold')


@dataclass(frozen=True)
class ReferenceConfig:
    # 复用保守数值做诊断，不把新映射或这组限值当作已有真机授权。
    nominal_period_s: float = .05
    maximum_interval_s: float = .1
    feedback_max_age_s: float = .1
    policy_diagnostic_max_age_s: float = POLICY_MAX_AGE_S
    speed_rad_s: tuple = (0.25*DEG,)*7
    acceleration_rad_s2: tuple = (0.25*DEG,)*7
    reference_lead_rad: tuple | None = (0.5*DEG,0.25*DEG,0.5*DEG,0.5*DEG,0.5*DEG,0.5*DEG,0.5*DEG)
    cumulative_rad: tuple = (0.5*DEG,0.25*DEG,0.5*DEG,0.5*DEG,0.5*DEG,0.5*DEG,0.5*DEG)
    task_gain_per_s: float = 2.
    rotation_weight_m: float = .15
    damping_m: float = .02
    following_pause_rad: tuple | None = None
    following_resume_rad: tuple | None = None
    following_axes: tuple = (False,)*7
    following_hard_priority: bool = False
    braking_uses_fixed_joint_bounds: bool = False

    def validate(self):
        for key in ('speed_rad_s','acceleration_rad_s2','cumulative_rad'):
            if np.any(finite(getattr(self,key),(7,))<=0):raise ValueError('Nonpositive '+key)
        if self.reference_lead_rad is not None and np.any(finite(self.reference_lead_rad,(7,))<=0):raise ValueError('Nonpositive reference_lead_rad')
        for key in ('nominal_period_s','maximum_interval_s','feedback_max_age_s',
                    'policy_diagnostic_max_age_s','task_gain_per_s','rotation_weight_m','damping_m'):
            value=getattr(self,key)
            if not math.isfinite(value) or value<=0:raise ValueError('Invalid '+key)
        if self.nominal_period_s != .05 or self.maximum_interval_s>.1 or self.feedback_max_age_s>.1:
            raise ValueError('Do not relax existing local cadence/freshness limits')
        if len(self.following_axes)!=7 or any(type(x) is not bool for x in self.following_axes):raise ValueError('Invalid following axes')
        if type(self.following_hard_priority) is not bool:raise ValueError('Invalid following boundary priority')
        if type(self.braking_uses_fixed_joint_bounds) is not bool:raise ValueError('Invalid braking boundary type')
        if self.following_pause_rad is None:
            if self.following_resume_rad is not None or any(self.following_axes):raise ValueError('Missing following thresholds')
        else:
            if self.reference_lead_rad is None:raise ValueError('Following governor requires an explicit following window')
            pause=finite(self.following_pause_rad,(7,));resume=finite(self.following_resume_rad,(7,))
            if np.any(resume<=0) or np.any(resume>=pause) or np.any(pause>np.asarray(self.reference_lead_rad)):raise ValueError('Invalid following hysteresis')


def following_velocity_bounds(q,v,actual,acceleration,dt,latched,pause,resume,axes):
    """Quality governor, NOT a replacement for tracking/torque/stop guards.

    When a reference leads measured position, require bounded deceleration of
    that outward velocity. Inward/reverse motion remains feasible. No q rebase,
    frozen timestamps, raised torque or replay of a consumed policy row.
    """
    error=np.asarray(q)-np.asarray(actual);enabled=np.asarray(axes,bool)
    active=enabled&((np.asarray(latched,bool)&(np.abs(error)>resume))|(np.abs(error)>=pause))
    low=np.repeat(-np.inf,7);high=np.repeat(np.inf,7)
    positive=active&(error>0);negative=active&(error<0)
    high[positive]=np.maximum(0.,np.asarray(v)[positive]-np.asarray(acceleration)[positive]*dt)
    low[negative]=np.minimum(0.,np.asarray(v)[negative]+np.asarray(acceleration)[negative]*dt)
    return active,low,high


def continuous_range(q0, v0, v1, dt):
    """参考段采用常加速度，不仅检查两端，还检查反向时段内的位置极值。"""
    acceleration = (v1-v0)/dt
    q1 = q0+.5*(v0+v1)*dt
    low = np.minimum(q0,q1).copy();high=np.maximum(q0,q1).copy()
    for i in range(7):
        if abs(acceleration[i])>1e-14:
            t=-v0[i]/acceleration[i]
            if 0<t<dt:
                vertex=q0[i]+v0[i]*t+.5*acceleration[i]*t*t
                low[i]=min(low[i],vertex);high[i]=max(high[i],vertex)
    return q1,low,high,acceleration


def intersect_following_bounds(hard_low,hard_high,follow_low,follow_high):
    """Project quality bounds onto the already feasible safety interval.

    Near a position limit the bounded polynomial may NEED a small reverse
    velocity to turn before the limit. A following pause must not forbid
    that mandatory brake. Empty safety intervals still fault; feedback is
    never rebased and no position, acceleration or tracking limit changes.
    """
    hard_low=finite(hard_low,(7,));hard_high=finite(hard_high,(7,))
    if np.any(hard_low>hard_high+1e-12):raise ValueError('No hard-feasible continuous reference')
    # Coalesce only the same roundoff interval accepted by the planner.
    fixed=hard_high<hard_low;hard_low[fixed]=hard_high[fixed]=(hard_low[fixed]+hard_high[fixed])/2
    follow_low=np.asarray(follow_low,float);follow_high=np.asarray(follow_high,float)
    if follow_low.shape!=(7,) or follow_high.shape!=(7,) or np.isnan(follow_low).any() or np.isnan(follow_high).any() or np.any(follow_low>follow_high):raise ValueError('Invalid following bounds')
    override=(follow_high<hard_low)|(follow_low>hard_high)
    return np.maximum(hard_low,np.clip(follow_low,hard_low,hard_high)),np.minimum(hard_high,np.clip(follow_high,hard_low,hard_high)),override


def braking_velocity_bounds(q0,v0,acceleration,dt,low,high):
    """端点还能按同一限加速度刹停；不把位置边界上的正速度留给下一周期。"""
    a=finite(acceleration,(7,));q0=finite(q0,(7,));v0=finite(v0,(7,))
    low=finite(low,(7,));high=finite(high,(7,))
    if np.any(a<=0) or not math.isfinite(dt) or dt<=0:raise ValueError('Invalid braking bounds')
    stop_high=q0+np.maximum(v0,0)**2/(2*a);stop_low=q0-np.minimum(v0,0)**2/(2*a)
    invalid=(stop_high>high+1e-10)|(stop_low<low-1e-10)
    if np.any(invalid):
        axes=np.flatnonzero(invalid)
        details=[dict(joint_id=int(i+1),q=float(q0[i]),v=float(v0[i]),lower=float(low[i]),upper=float(high[i]),
            stop_lower=float(stop_low[i]),stop_upper=float(stop_high[i])) for i in axes]
        raise ValueError('Existing reference cannot brake inside current bounds: '+repr(details))
    middle=q0+.5*dt*v0
    upper=np.where(high>=middle,-.5*a*dt+np.sqrt(np.maximum(0.,.25*a*a*dt*dt-a*dt*v0+2*a*(high-q0))),
                   2*(high-q0)/dt-v0)
    lower=np.where(low<=middle,.5*a*dt-np.sqrt(np.maximum(0.,.25*a*a*dt*dt+a*dt*v0-2*a*(low-q0))),
                   2*(low-q0)/dt-v0)
    # If the zero-end-velocity midpoint is already outside a bound, an
    # endpoint-only reverse velocity can return INSIDE after an interior
    # overshoot. Solve the turning-point inequality analytically too:
    # q_vertex=q0+dt*v0^2/(2*(v0-v1)) for a positive incoming velocity.
    turn_upper=v0-dt*v0*v0/(2*np.maximum(high-q0,1e-15))
    turn_lower=v0+dt*v0*v0/(2*np.maximum(q0-low,1e-15))
    upper=np.where((v0>0)&(middle>high),np.minimum(upper,turn_upper),upper)
    lower=np.where((v0<0)&(middle<low),np.maximum(lower,turn_lower),lower)
    return lower,upper


class ContinuousReference:
    def __init__(self, model, registration, initial_raw, *, session,
                 config=ReferenceConfig(), joint2_reference_origin=None,
                 initial_reference_velocity=None):
        config.validate()
        self.model=model;self.registration=registration;self.config=config;self.session=session
        if not isinstance(session,str) or not session:raise ValueError('Missing reference session')
        raw=finite(initial_raw,(8,))
        model.check_q(registration.model_q(raw[:7]))
        self.reference=raw[:7].copy();self.anchor=self.reference.copy()
        if joint2_reference_origin is not None:
            if not math.isfinite(joint2_reference_origin):raise ValueError('Bad J2 origin')
            self.anchor[1]=joint2_reference_origin
        self.velocity=np.zeros(7) if initial_reference_velocity is None else finite(initial_reference_velocity,(7,))
        self.speed=np.array(config.speed_rad_s);self.acceleration=np.array(config.acceleration_rad_s2)
        if np.any(np.abs(self.velocity)>self.speed+1e-12):raise ValueError('Invalid initial reference velocity')
        a=(model.lower-registration.offset)/registration.sign
        b=(model.upper-registration.offset)/registration.sign
        self.hard_low=np.minimum(a,b);self.hard_high=np.maximum(a,b)
        self.last_tick=None
        self.following_latched=np.zeros(7,bool)

    def step(self, event, feedback, now_ns, *,forward_horizon_s=None,require_braking_viability=False,
             task_speed_scale=1.,terminal_velocity_cap=None,geometry_velocity_cap=None):
        c=self.config
        if not math.isfinite(task_speed_scale) or not 0<=task_speed_scale<=1:
            raise ValueError('Invalid approach time scale')
        if type(now_ns) is not int or event.get('tick_ns')!=now_ns:
            raise ValueError('Reference must use the actual buffer tick time')
        if event.get('hardware_control') is not False or event.get('execution_eligible') is not False:
            raise ValueError('Only unarmed buffer events may enter this software proposal stage')
        if (event.get('session')!=self.session or feedback.get('session')!=self.session
                or feedback.get('interface')!='can1'
                or feedback.get('owner')!='openarm_left_runtime'):
            raise ValueError('Wrong feedback or policy session/owner')
        stamp=feedback.get('timestamp_ns')
        if type(stamp) is not int or not 0<=now_ns-stamp<=c.feedback_max_age_s*1e9:
            raise ValueError('Feedback expired or from the future')
        axes=feedback.get('axis_timestamp_ns',[stamp]*8)
        if len(axes)!=8 or any(type(t) is not int or t>now_ns for t in axes):
            raise ValueError('Feedback contains future axis information')
        raw=finite(feedback['qpos_rad'],(8,))
        actual_q=self.registration.model_q(raw[:7]);self.model.check_q(actual_q)
        elapsed=c.nominal_period_s if self.last_tick is None else (now_ns-self.last_tick)/1e9
        if not c.nominal_period_s-1e-9<=elapsed<=c.maximum_interval_s+1e-9:
            raise ValueError('Control gap or catch-up burst; do not silently reset the reference')
        dt=elapsed if forward_horizon_s is None else float(forward_horizon_s)
        if forward_horizon_s is not None and not c.nominal_period_s<=dt<=c.maximum_interval_s:
            raise ValueError('Invalid forward planning horizon')
        fixed_low=np.maximum(self.hard_low,self.anchor-np.array(c.cumulative_rad))
        fixed_high=np.minimum(self.hard_high,self.anchor+np.array(c.cumulative_rad))
        low=fixed_low.copy();high=fixed_high.copy()
        if c.reference_lead_rad is not None:
            low=np.maximum(low,raw[:7]-np.array(c.reference_lead_rad))
            high=np.minimum(high,raw[:7]+np.array(c.reference_lead_rad))
        v0=self.velocity.copy();q0=self.reference.copy()
        # q1=q0+(v0+v1)dt/2：把位置、速度和加速度约束放在同一个求解中。
        vlo=np.maximum.reduce([-self.speed,v0-self.acceleration*dt,2*(low-q0)/dt-v0])
        vhi=np.minimum.reduce([self.speed,v0+self.acceleration*dt,2*(high-q0)/dt-v0])
        if require_braking_viability:
            # Joint/component limits are fixed stopping boundaries. A moving
            # feedback-relative tracking window still bounds the entire next
            # segment; it is not a stationary obstacle for an infinite stop.
            brake_low,brake_high=braking_velocity_bounds(q0,v0,self.acceleration,dt,
                fixed_low if c.braking_uses_fixed_joint_bounds else low,
                fixed_high if c.braking_uses_fixed_joint_bounds else high)
            vlo=np.maximum(vlo,brake_low);vhi=np.minimum(vhi,brake_high)
        following_override=np.zeros(7,bool)
        if c.following_pause_rad is not None:
            self.following_latched,follow_low,follow_high=following_velocity_bounds(q0,v0,raw[:7],self.acceleration,dt,
                self.following_latched,np.asarray(c.following_pause_rad),np.asarray(c.following_resume_rad),c.following_axes)
            if c.following_hard_priority:
                vlo,vhi,following_override=intersect_following_bounds(vlo,vhi,follow_low,follow_high)
            else:
                vlo=np.maximum(vlo,follow_low);vhi=np.minimum(vhi,follow_high)
        if terminal_velocity_cap is not None:
            cap=finite(terminal_velocity_cap,(7,))
            if np.any(cap<0):raise ValueError('Invalid renewal braking envelope')
            vlo=np.maximum(vlo,-cap);vhi=np.minimum(vhi,cap)
        if np.any(vlo>vhi+1e-12):
            raise ValueError('No continuous reference within all bounds; feedback may have jumped')
        geometry_override=np.zeros(7,bool)
        if geometry_velocity_cap is not None:
            cap=finite(geometry_velocity_cap,(7,))
            if np.any(cap<0):raise ValueError('Invalid geometry warning speed envelope')
            # Warning-speed caps cannot forbid a small reverse velocity that
            # the existing position/braking interval REQUIRES near a limit.
            # Keep the full future geometry guard as final dispatch authority.
            vlo,vhi,geometry_override=intersect_following_bounds(vlo,vhi,-cap,cap)
        fixed=vhi-vlo<=1e-12;vlo[fixed]=(vlo[fixed]+vhi[fixed])/2;vhi[fixed]=vlo[fixed]
        targets=None;projection=None;singular=None;free_velocity=np.zeros(7)
        kind=event.get('kind')
        if kind=='action_shadow':
            observation_ns=event.get('observation_ns');received_ns=event.get('received_ns')
            if (type(observation_ns) is not int or type(received_ns) is not int
                    or not observation_ns<=received_ns<=now_ns
                    or not 0<=now_ns-observation_ns<=c.policy_diagnostic_max_age_s*1e9
                    or event.get('native_action_scale')!=1.):
                raise ValueError('Policy source age/scale invalid')
            pose,jac=self.model.fk_jacobian(actual_q)
            targets=native_targets(pose,event['original_action'],self.registration)
            target=targets['base_tcp_target']
            error=np.r_[target[:3,3]-pose[:3,3],
                        Rotation.from_matrix(target[:3,:3]@pose[:3,:3].T).as_rotvec()]
            requested_twist=c.task_gain_per_s*error
            twist=requested_twist*task_speed_scale
            # 求解变量是原始电机角速度；符号映射必须同时作用于 Jacobian。
            jac=finite(jac,(6,7))*self.registration.sign[None,:]
            weights=np.array([1.,1.,1.]+[c.rotation_weight_m]*3)
            weighted=weights[:,None]*jac
            matrix=np.vstack([weighted,c.damping_m*np.eye(7)])
            rhs=np.r_[weights*twist,np.zeros(7)]
            free_velocity=np.linalg.lstsq(matrix,rhs,rcond=None)[0]
            velocity=np.zeros(7);velocity[fixed]=vlo[fixed]
            free=~fixed
            if free.any():
                solved=lsq_linear(matrix[:,free],rhs-matrix[:,fixed]@velocity[fixed],
                    bounds=(vlo[free],vhi[free]),tol=1e-10,max_iter=100)
                if not solved.success:raise ValueError('Bounded differential IK did not converge')
                velocity[free]=solved.x
            singular=float(np.linalg.svd(weighted,compute_uv=False)[-1])
            denominator=float(np.dot(weights*requested_twist,weights*requested_twist))
            if denominator>1e-20:
                projection=float(np.dot(weights*(jac@velocity),weights*requested_twist)/denominator)
        elif kind=='hold':
            # 保持事件只限加速度地制动已有参考；不把缺失预测变成新 TCP 目标。
            velocity=np.clip(np.zeros(7),vlo,vhi)
        else:raise ValueError('Only buffer action/hold events may generate references')
        q1,range_low,range_high,accel=continuous_range(q0,v0,velocity,dt)
        if (np.any(range_low<low-1e-10) or np.any(range_high>high+1e-10)
                or np.any(np.abs(velocity)>self.speed+1e-10)
                or np.any(np.abs(accel)>self.acceleration+1e-10)):
            raise ValueError('Continuous segment violates a position/velocity/acceleration bound')
        self.model.check_q(self.registration.model_q(q1))
        result=dict(kind='continuous_reference_shadow',tick_ns=now_ns,session=self.session,
            source_kind=kind,sequence=event.get('sequence'),row=event.get('row'),
            observation_generation=event.get('generation'),feedback_generation=feedback.get('generation'),
            observation_ns=event.get('observation_ns'),feedback_ns=stamp,feedback_age_ns=now_ns-stamp,
            dt_s=dt,elapsed_control_s=elapsed,reference_start_raw=q0.tolist(),reference_raw=q1.tolist(),
            reference_interval_start_ns=now_ns if forward_horizon_s is not None else now_ns-round(dt*1e9),
            reference_interval_end_ns=now_ns+round(dt*1e9) if forward_horizon_s is not None else now_ns,
            reference_velocity_start_raw=v0.tolist(),reference_velocity_raw=velocity.tolist(),
            reference_acceleration_raw=accel.tolist(),continuous_min_raw=range_low.tolist(),
            continuous_max_raw=range_high.tolist(),position_lower_raw=low.tolist(),position_upper_raw=high.tolist(),
            task_speed_scale=task_speed_scale,
            gripper_intent=targets['gripper_intent'] if targets else 'hold',
            gripper_value=targets['gripper_value'] if targets else 0.,
            motor8_reference_generated=False,native_action_scale=1.,
            following_paused_axes=self.following_latched.tolist(),following_error_raw=(q0-raw[:7]).tolist(),
            following_safety_override_axes=following_override.tolist(),
            geometry_safety_override_axes=geometry_override.tolist(),
            reference_limited=bool(targets is not None and np.max(np.abs(velocity-free_velocity))>1e-8),
            task_twist_projection_fraction=projection,weighted_jacobian_smallest_singular_value=singular,
            hardware_control=False,execution_eligible=False,actions_executed=0,
            collision_checked=False,dynamic_load_checked=False,sdk_encoded=False)
        if targets is not None:
            predicted=self.model.fk(self.registration.model_q(q1));goal=targets['base_tcp_target']
            result.update(original_action=list(event['original_action']),received_ns=event.get('received_ns'),
                prediction_timing=event.get('prediction_timing'),
                world_eef_target=targets['world_eef_target'].tolist(),base_tcp_target=goal.tolist(),
                native_delta=targets['native_delta'].tolist(),
                reference_target_position_residual_m=float(np.linalg.norm(goal[:3,3]-predicted[:3,3])),
                reference_target_rotation_residual_rad=float(np.linalg.norm(
                    Rotation.from_matrix(goal[:3,:3]@predicted[:3,:3].T).as_rotvec())))
        # 所有检查完成后才提交状态；异常不能留下半更新的参考或时间戳。
        self.reference=q1;self.velocity=velocity;self.last_tick=now_ns
        return result

    def profile(self):
        return asdict(self.config)|dict(reference_origin_raw=self.anchor.tolist(),
            scope='kinematic_proposal_only_not_LIBERO_OSC_dynamics_or_hardware_authorization')
