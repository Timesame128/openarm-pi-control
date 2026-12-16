"""假运行的真实参考计算接线：原生buffer/IK及本地有界制动/回程。无网络。"""
import numpy as np

from openarm_control.policy.buffer_binding import load_buffer
from openarm_control.motion.cartesian_reference import ContinuousReference
from openarm_control.motion.control_clock import reserve_policy_headroom,schedule_reference,sample_reference


class NativeFixtureProvider:
    def __init__(self,modules,model,registration,session):
        self.m=modules;self.session=session;self.closed=False;self.segment=None;self.offered=False
        self.home=np.array(modules['plan']['home_raw'])
        self.reference=ContinuousReference(model,registration,self.home,session=session,
            joint2_reference_origin=modules['plan']['joint2_reference_anchor_raw'])
        self.frozen=load_buffer();self.buffer=self.frozen.RollingShadow(session,diagnostic_max_age_ns=600_000_000)
        # 输入夹具本身数值很小；没有新增输出衰减。完整10x7保存为合成来源。
        self.actions=[[.01,0.,0.,0.,0.,0.,-1.] for _ in range(10)]
    def sample(self,now,state):
        if self.closed:raise ValueError('Closed policy provider cannot restart')
        first=not self.offered
        if first:
            receipt=dict(sequence=1,observation_ns=now-100_000_000,received_ns=now)
            self.buffer.offer(self.frozen.Chunk.from_response(self.session,receipt,self.actions),now)
            self.offered=True
        event=self.buffer.tick(now);event.update(session=self.session,tick_ns=now,generation=1,
            payload_sha256='0'*64,source_mode='synthetic_runtime_fixture_not_checkpoint')
        effective,reason=reserve_policy_headroom(event,50_000_000,600_000_000)
        reference=self.reference.step(effective,state,now)
        self.segment=schedule_reference(reference,now,reason)
        result=sample_reference(self.segment,now);result['valid_until_ns']=self.segment['end_ns']
        result['buffer_event']=event;result['reference_proposal']=reference
        if first:result['synthetic_full_model_chunk']=self.actions
        return result
    def peek(self,now):
        if self.segment is None:raise ValueError('No published policy reference to brake from')
        result=sample_reference(self.segment,now)
        result['source_kind']='hold'
        result['local_reason']='controlled_return_activation_no_new_policy_row'
        return result
    def close(self):
        self.closed=True
        return dict(unused_active_rows=list(range(self.buffer.row,10)) if self.buffer.active else [],
                    pending_sequence=self.buffer.pending.sequence if self.buffer.pending else None)


class ReviewedReturn:
    """先制动最后已发布参考；停止后再生成独立回程，不把q当新参考原点。"""
    def __init__(self,modules,model,seed,state,now_mono):
        self.m=modules;self.model=model;self.start_ns=now_mono;self.phase='BRAKING';self.complete=False
        self.session=seed['session']
        self.q0=np.array(seed['q'],float);self.v0=np.array(seed['velocity'],float)
        self.home=np.array(modules['plan']['home_raw']);self.a=np.repeat(np.deg2rad(.25),7)
        if (self.q0.shape!=(7,) or self.v0.shape!=(7,) or not np.isfinite(self.q0).all()
                or not np.isfinite(self.v0).all() or np.any(np.abs(self.v0)>np.deg2rad(.25)+1e-10)):
            raise ValueError('Invalid bounded return handoff')
        self.stop_times=np.abs(self.v0)/self.a
        self.stopped=self.q0+.5*self.v0*self.stop_times
        self._review(self.stopped);self.path=None;self.path_ns=None;self.hold_ns=None
        self.maximum_velocity=0.;self.maximum_acceleration=0.
    def _review(self,q):
        self.model.check_q(q)
        envelope=np.repeat(np.deg2rad(.5),7);envelope[1]=np.deg2rad(.25)
        if np.any(np.abs(q-self.home[:7])>envelope+1e-10):raise ValueError('Return brake exceeds original small policy envelope')
        # 这里只证明假设备数值范围。实物场景/负载/当前姿态路线仍须另行验收。
    def sample(self,now_mono,wall):
        elapsed=(now_mono-self.start_ns)/1e9
        if elapsed<0:raise ValueError('Return clock went backwards')
        used=np.minimum(elapsed,self.stop_times)
        q=self.q0+self.v0*used-.5*np.sign(self.v0)*self.a*used*used
        v=np.sign(self.v0)*np.maximum(0.,np.abs(self.v0)-self.a*used)
        if self.path is None and elapsed>=float(np.max(self.stop_times)):
            start=self.home.copy();start[:7]=self.stopped;goal=self.home.copy()
            self.path=self.m['deployment_geometry'].reviewed_path([start,goal],90.,
                gripper_execution=self.m['plan']['gripper_execution'])[0]
            self.path_ns=now_mono;self.phase='RETURNING'
        if self.path is not None:
            age=(now_mono-self.path_ns)/1e9;duration=self.path['duration_s'];u=min(age/duration,1.)
            q=self.stopped+(self.home[:7]-self.stopped)*(10*u**3-15*u**4+6*u**5)
            v=(self.home[:7]-self.stopped)*30*u*u*(1-u)*(1-u)/duration
            if age>=duration:
                if self.hold_ns is None:self.hold_ns=now_mono
                self.phase='RETURN_HOLD';q=self.home[:7].copy();v=np.zeros(7)
                self.complete=now_mono-self.hold_ns>=5_000_000_000
        self._review(q);self.maximum_velocity=max(self.maximum_velocity,float(np.max(np.abs(v))))
        return dict(q=q,velocity=v,source_kind='hold',session=self.session,sequence=None,row=None,
            observation_ns=None,published_ns=wall,sampled_ns=wall,valid_until_ns=wall+50_000_000,
            local_reason='reviewed_fake_return',collision_qualified=False,dynamics_qualified=False)
