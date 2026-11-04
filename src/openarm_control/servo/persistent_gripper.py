"""P0.5 持续空载端点意图；纯计算，不能创建 CAN 或授权物体接触。

新鲜策略行只负责准入一个有界本地事务，随后由本地反馈逐周期监管。
缺少新预测不等于模型零动作；重复意图不重建轨迹、不续期保护窗口。
反向和显式零动作先制动原参考，绝不把参考重定位到可能卡住的测量值。
"""
from collections import deque
import math

import numpy as np
from openarm_control.policy.limits import POLICY_MAX_AGE_NS


class PersistentGripper:
    def __init__(self, modules, initial_reference, now_ns, session, *, mode='empty_endpoints'):
        if mode != 'empty_endpoints':
            raise ValueError('Object contact requires a separate qualified contact supervisor')
        self.m=modules;self.plan=modules['plan']
        self.profile=modules['gripper_execution'].execution_profile(self.plan)
        self.control=modules['gripper_control'].IntegratedGripper(self.plan)
        self.reference=float(initial_reference);self.velocity=0.
        self._position(self.reference)
        self.start_ns=self.last_ns=now_ns;self.session=session
        self.phase='idle_hold';self.intent='hold';self.pending='hold'
        self.deadline_ns=None;self.origin=None;self.latest=None;self.latest_value=None
        self.path=None;self.path_start=None;self.path_goal=None
        self.complete=False;self.fault=None;self.recent=deque(maxlen=10)
        self.path_starts=0;self.fresh_rows=0;self.repeated_intents=0;self.last={};self.ticks=0
        self.local_hold_reason=None;self.local_move_reason=None;self.local_gain_cap=None

    def request_local_hold(self,reason):
        """唯一所有者的受控停机请求；不是伪造一行新鲜模型零动作。"""
        if not isinstance(reason,str) or not reason:raise ValueError('Local hold requires a reason')
        if self.local_move_reason is not None and self.complete and self.phase=='endpoint_settling' and abs(self.velocity)<1e-12:
            # A qualified task move has finished. Its motion deadline does
            # not belong to the following stationary arm-positioning phase.
            self.deadline_ns=None
        self.local_hold_reason=reason
        self.local_move_reason=None

    def begin_local_move(self,goal,now_ns,actual,reason,*,gain_cap=15.):
        """Bounded task preshape/release, distinct from a fabricated policy row."""
        self._position(float(goal))
        if abs(self.velocity)>1e-10:raise ValueError('Local jaw move requires a stopped reference')
        if not isinstance(reason,str) or not reason or gain_cap!=15.:raise ValueError('Unreviewed local jaw move')
        self.local_hold_reason=None;self.local_move_reason=reason;self.local_gain_cap=gain_cap
        start=np.zeros(8);start[7]=self.reference;end=start.copy();end[7]=goal
        before=start.copy();before[7]=actual
        path=self.m['deployment_geometry'].reviewed_path([start,end],90.,gripper_execution=self.profile)[0]
        self.control.begin(before,start,end,path,(now_ns-self.start_ns)/1e9)
        if self.control.arrival is None:self.control.arrival=self.m['qualified_hold'].QualifiedHold(actual,goal)
        self.control.ready=True;self.path_start=start;self.path_goal=end;self.path=path
        self.deadline_ns=now_ns+90_000_000_000;self.path_starts+=1;self.complete=False
        self.phase='following' if self.control.clock is not None else 'endpoint_settling'
        self.intent=self.pending='hold';self.origin=dict(source_kind='task_local_move',reason=reason,started_ns=now_ns)

    def _position(self, value):
        if not math.isfinite(value) or not self.profile['closed_rad']<=value<=self.profile['open_rad']:
            raise ValueError('Gripper commanded reference outside measured interval')

    def _begin(self, now_ns, actual):
        goal=self.profile['closed_rad'] if self.pending=='close' else self.profile['open_rad']
        if self.deadline_ns is None or self.complete:
            self.deadline_ns=now_ns+round(self.profile['maximum_motion_s']*1e9)
            self.origin=dict(self.last_source)
        self.complete=False
        start=np.zeros(8);start[7]=self.reference
        end=start.copy();end[7]=goal
        before=start.copy();before[7]=actual
        # 冻结版本的 quintic 规划、时钟证明、增益和到位判定均直接复用。
        path=self.m['deployment_geometry'].reviewed_path(
            [start,end],90.,gripper_execution=self.profile)[0]
        self.control.begin(before,start,end,path,(now_ns-self.start_ns)/1e9)
        self.path_start=start;self.path_goal=end;self.path=path
        self.path_starts+=1
        if self.control.arrival is None:
            # 原地重复端点也必须通过稳定样本；不能因为行程接近零就无限续期。
            self.control.arrival=self.m['qualified_hold'].QualifiedHold(actual,goal)
        self.control.ready=True
        self.phase='following' if self.control.clock is not None else 'endpoint_settling'

    def _advance(self, now_ns, actual, limited):
        dt=(now_ns-self.last_ns)/1e9
        if self.phase=='following':
            self.control.limited=bool(limited)
            desired=self.path_start.copy();desired[7]=self.reference
            q=desired.copy();q[7]=actual
            virtual=self.control.advance((now_ns-self.start_ns)/1e9,
                                         self.path_start,self.path_goal,desired,q)
            clock=self.control.clock;u=min(virtual/clock.duration,1.)
            self.reference=float(self.m['gripper_execution'].reference_at(
                self.path_start,self.path_goal,virtual,clock.duration)[7])
            self.velocity=float((self.path_goal[7]-self.path_start[7])*
                                30*u*u*(1-u)*(1-u)/clock.duration*clock.rate)
            if virtual>=clock.duration:
                self.velocity=0.;self.control.end_follow();self.phase='endpoint_settling'
        elif self.phase=='braking':
            # 在一个 tick 内就刹停时，只积分到停止时刻；余下时间保持原位。
            speed=abs(self.velocity);a=self.profile['acceleration_rad_s2']
            used=min(dt,speed/a);direction=math.copysign(1.,self.velocity)
            self.reference+=self.velocity*used-.5*direction*a*used*used
            self.velocity=direction*max(0.,speed-a*used)
            if abs(self.velocity)<1e-12:
                self.velocity=0.;self.phase='interior_hold'
                if self.pending!='hold':self._begin(now_ns,actual)
        self._position(self.reference)

    def _admit(self, sample, now_ns, actual):
        if sample['source_kind']=='hold':return
        if sample['source_kind']!='action_shadow':raise ValueError('Unknown gripper source event')
        source={k:sample.get(k) for k in ('session','sequence','row','observation_generation','observation_ns')}
        if source['session']!=self.session:raise ValueError('Foreign gripper intent session')
        for name in ('sequence','row','observation_generation','observation_ns'):
            if type(source[name]) is not int or source[name]<0:
                raise ValueError('Missing gripper source identity: '+name)
        if source['observation_generation']<1 or not 0<=now_ns-source['observation_ns']<=POLICY_MAX_AGE_NS:
            raise ValueError('Expired gripper intent at admission')
        value=sample.get('gripper_value')
        if type(value) not in (int,float) or not math.isfinite(value):
            raise ValueError('Nonfinite or missing model gripper action')
        identity=tuple(source[k] for k in ('observation_generation','sequence','row','observation_ns'))
        if self.latest is not None:
            if identity==self.latest:
                if value!=self.latest_value:raise ValueError('Gripper source row changed after admission')
                return
            if (identity[:3]<=self.latest[:3] or identity[0]<self.latest[0]
                    or identity[1]<self.latest[1] or source['observation_ns']<self.latest[3]):
                raise ValueError('Replayed or out-of-order gripper intent')
        self.latest=identity;self.latest_value=value;self.last_source=source;self.fresh_rows+=1
        intent='hold' if abs(value)<=1e-6 else 'close' if value>0 else 'open'
        if intent==self.intent:
            self.repeated_intents+=1
            return
        self.intent=self.pending=intent
        if abs(self.velocity)>1e-12:
            self.phase='braking';self.control.end_follow();self.control.arrival=None
        elif intent=='hold':
            self.phase='interior_hold';self.control.end_follow();self.control.arrival=None
        else:self._begin(now_ns,actual)

    def step(self, sample, actual, velocity, *, previous_limited=False):
        if self.fault is not None:raise RuntimeError('Persistent gripper fault is latched: '+self.fault)
        try:return self._step(sample,actual,velocity,previous_limited)
        except Exception as exc:
            self.fault=repr(exc);raise

    def _step(self, sample, actual, velocity, limited):
        now_ns=sample['sampled_ns'];dt=(now_ns-self.last_ns)/1e9
        if (type(now_ns) is not int or now_ns<self.start_ns or
                (self.ticks and not 0<dt<=.1)):
            raise ValueError('Original100ms gripper control clock violated')
        if not all(math.isfinite(x) for x in (actual,velocity)):
            raise ValueError('Nonfinite gripper feedback')
        if self.deadline_ns is not None and now_ns>self.deadline_ns:
            raise ValueError('Original90second gripper transaction deadline reached')
        # 先积分已有轨迹，再准入当前才可用的行，禁止用新指令改写过去区间。
        if dt:self._advance(now_ns,actual,limited)
        if self.local_move_reason is not None:pass
        elif self.local_hold_reason is None:self._admit(sample,now_ns,actual)
        else:
            self.intent=self.pending='hold'
            if abs(self.velocity)>1e-12:
                self.phase='braking';self.control.end_follow();self.control.arrival=None
            else:
                self.phase='interior_hold';self.control.end_follow();self.control.arrival=None
        self.recent.append(actual);age=(now_ns-self.start_ns)/1e9
        qualified=False
        if age==0:
            kp=kd=0.  # 编码链首帧无正 dt，下一帧才开始原 gain ramp。
        else:
            kd=.1
            if self.phase in ('following','endpoint_settling'):
                kp,qualified=self.control.command(self.reference,actual,velocity,age,list(self.recent))
            else:
                # 显式零动作的内部保持不获得空载端点例外，仍受原两秒保护。
                kp=self.control.gain.choose(self.reference,actual,velocity,age,False)
            self.complete=bool(qualified and self.phase=='endpoint_settling')
        if self.local_gain_cap is not None:
            kp=min(kp,self.local_gain_cap);self.control.gain.previous_kp=float(kp)
        endpoint=bool(self.path_goal is not None and any(abs(self.path_goal[7]-x)<1e-10 for x in (self.profile['closed_rad'],self.profile['open_rad'])))
        self.last_ns=now_ns;self.ticks+=1
        self.last=dict(mode='persistent_empty_endpoint_intent_v1',phase=self.phase,intent=self.intent,
            reference_rad=self.reference,reference_velocity_rad_s=self.velocity,
            qualified_endpoint_hold=bool(qualified and (self.local_move_reason is None or endpoint)),endpoint_complete=self.complete,
            kp=float(kp),kd=kd,feedforward_nm=0.,path_starts=self.path_starts,
            fresh_rows=self.fresh_rows,repeated_intents=self.repeated_intents,
            transaction_origin=self.origin,transaction_deadline_ns=self.deadline_ns,
            latest_source=getattr(self,'last_source',None),latest_model_action=self.latest_value,
            local_hold_reason=self.local_hold_reason,
            local_move_reason=self.local_move_reason,local_move_complete=bool(self.local_move_reason and self.complete),
            contact_qualified=False,contact_branch='separate_supervisor_required',
            gain=dict(self.control.gain.last),clock=dict(self.control.clock.last) if self.control.clock else None,
            hold_metrics=dict(self.control.arrival.metrics) if self.control.arrival else None)
        return dict(self.last)
