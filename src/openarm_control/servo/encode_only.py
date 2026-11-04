"""冻结控制组件的编码适配器。无CAN所有者、无发送接口、无使能入口。"""
from contextlib import contextmanager
import importlib
import json
from pathlib import Path
import socket
import sys

import numpy as np
from openarm_control.policy.limits import POLICY_MAX_AGE_NS


class GeometryStop(ValueError):
    """Geometry rejected a task goal before any actuator state advanced."""


@contextmanager
def forbid_hardware_io():
    """离线进程中禁止 SDK I/O 构造器与 Python AF_CAN；Motor/Encoder保持可用。"""
    import openarm_can as oa
    attempts=[];saved=[]
    names=('OpenArm','CANSocket','CANDevice','CANDeviceCollection','DMDeviceCollection',
           'ArmComponent','GripperComponent','MotorDeviceCan')
    def forbidden(*args,**kwargs):
        attempts.append('sdk_hardware_constructor')
        raise RuntimeError('Hardware I/O is forbidden in encode-only mode')
    original_socket=socket.socket
    class SocketGuard(original_socket):
        def __new__(cls,family=socket.AF_INET,*args,**kwargs):
            if family==socket.AF_CAN:
                attempts.append('AF_CAN')
                raise RuntimeError('CAN sockets are forbidden in encode-only mode')
            return original_socket.__new__(cls,family,*args,**kwargs)
        def __init__(self,family=socket.AF_INET,*args,**kwargs):
            if family==socket.AF_CAN:
                attempts.append('AF_CAN')
                raise RuntimeError('CAN sockets are forbidden in encode-only mode')
            super().__init__(family,*args,**kwargs)
    try:
        for module in (oa,getattr(oa,'openarm_can',None)):
            if module is None:continue
            for name in names:
                if hasattr(module,name):
                    saved.append((module,name,getattr(module,name)));setattr(module,name,forbidden)
        socket.socket=SocketGuard
        yield attempts
    finally:
        socket.socket=original_socket
        for module,name,value in reversed(saved):setattr(module,name,value)


def frozen_components(manifest):
    from openarm_control.validation.baseline import verify_manifest
    checked=verify_manifest(manifest)
    if not checked['passed']:raise ValueError('Frozen control baseline changed')
    data=json.loads(Path(manifest).read_text());root=Path(data['robot_root'])
    source=root/data['accepted_control']['source_directory']
    sys.path[:0]=[str(source),str(root),str(root/'pi_left_offline_adapter_20261021_v2'),
                  str(root/'pi_left_adapter_20261019'),str(root/'pi_left_libero_contract_20261020')]
    modules={}
    for name in ('execution_core','deployment_bridge','joint2_control','j2_contract','deployment_geometry',
                 'gripper_execution','gripper_control','qualified_hold','compliant_gain',
                 'progress_clock','gripper_arrival'):
        module=importlib.import_module(name)
        if Path(module.__file__).resolve()!=(source/(name+'.py')).resolve():
            raise ValueError('Foreign module would replace a frozen component: '+name)
        modules[name]=module
    modules.update(root=root,source=source,
                   plan=json.loads((root/data['accepted_control']['plan']).read_text()))
    return modules


class EncodeOnlyOwner:
    """以真实历史命令作warm handoff，不声称恢复了未记录的私有方向记忆。

    只复用控制计算和真实SDK编码，不调用 Mission、read_feedback、NativeFeedback、
    看门狗或任何硬件生命周期方法。默认8号只占位；显式选项接纯软件持续意图。
    """
    def __init__(self, modules, model, initial_row, initial_reference, dynamics, *, persistent_gripper=False,runtime_scope=None):
        self.runtime_scope=runtime_scope
        self.m=modules;self.core=modules['execution_core'];self.plan=modules['plan']
        self.dynamics=dynamics;self.model=model
        self.initial=initial_row;self.start_ns=initial_row['timestamp_ns']
        self.session=initial_row['feedback']['session'];self.fault=None
        self.last_ns=None;self.desired=np.r_[np.asarray(initial_reference,float),initial_row['feedback']['qpos_rad'][7]]
        self.fixed_gripper=float(self.desired[7]);self.seed_wire=np.array(initial_row['wire_raw'],float)
        self.gripper=None
        if persistent_gripper:
            from openarm_control.servo.persistent_gripper import PersistentGripper
            self.gripper=PersistentGripper(modules,float(initial_row['desired'][7]),self.start_ns,self.session)
        self.last_wire=self.seed_wire.copy();self.last_ff=np.array(initial_row['ff_nm'],float)
        self.last_limited=np.zeros(8,bool);self.frames=0
        padding=np.r_[np.repeat(1.55*self.core.DEG,7),.012]
        reviewed=np.vstack([self.plan['staged_targets'],self.plan.get('initial_return_route',[self.plan['home_raw']])])
        profile=self.plan['gripper_execution']
        low=np.maximum(np.r_[model.lower,profile['closed_rad']],reviewed.min(axis=0)-padding)
        high=np.minimum(np.r_[model.upper,profile['open_rad']],reviewed.max(axis=0)+padding)
        low[7]=profile['closed_rad'];high[7]=profile['open_rad']
        low[1]=max(low[1],self.plan['joint2_origin_raw']-modules['j2_contract'].PARAMETERS['actual_envelope_rad'])
        high[1]=min(high[1],self.plan['joint2_origin_raw']+modules['j2_contract'].PARAMETERS['actual_envelope_rad'])
        if runtime_scope is not None:low,high=runtime_scope.guard_bounds(modules,model)
        self.guard=self.core.VectorGuard(initial_row['feedback']['qpos_rad'],low,high,
            profile=self.plan['actuator_profile'],gripper_execution=profile)
        if runtime_scope is not None:
            # Set the immutable plan speeds before the FIRST history entry.
            # The frozen encoder still applies all-pair slew, budgets and codes.
            if self.guard.history:raise ValueError('Cannot change speed of an active guard')
            self.guard.speed=runtime_scope.wire_speed.copy()
        axes=np.r_[np.max(np.abs(np.array(self.plan['staged_targets'])[:,:7]-np.array(self.plan['home_raw'])[:7]),axis=0)>25/65535/2,False]
        axes[1]=False
        if runtime_scope is not None:axes=np.array([True,False,True,True,True,True,True,False])
        gravity=dynamics.gravity(initial_row['feedback']['qpos_rad'])
        # 将已有承载支持含在wire基线中，不再重复加入历史trim。
        self.bridge=modules['deployment_bridge'].DeploymentBridge(
            self.desired,self.seed_wire,gravity,self.last_ff,0.,trim_axes=axes)
        self.joint2=modules['joint2_control'].Joint2Driver(self.desired,self.plan['joint2_origin_raw'])
        self.joint2.bridge.wire=self.seed_wire.copy()
        if abs(self.last_ff[1])>1e-12:raise ValueError('J2 warm source is not zero-feedforward')

    def encode(self, sample, row):
        if self.fault is not None:raise RuntimeError('Encode-only owner fault is latched: '+self.fault)
        try:return self._encode(sample,row)
        except GeometryStop:
            # No gripper/bridge/encoder state has advanced at this rejection.
            # The active owner alone may latch a local brake-and-hold response.
            raise
        except Exception as exc:
            self.fault=repr(exc)
            raise

    def command_candidates(self,desired,gravity,age,q,moving):
        """原warm审计路径；运行层可覆写启动过渡，不复制整套编码/保护。"""
        if self.frames==0:return self.seed_wire.copy(),self.last_ff.copy(),0.
        wire,ff=self.bridge.update(desired,gravity,age,q,moving,self.last_limited)
        wire[1],direction=self.joint2.command(desired,q,age,self.last_limited)
        ff[1]=0.
        return wire,ff,direction

    def gain_arrays(self,age):return self.core.KP.copy(),self.core.KD.copy()

    def review_reference(self,sample,row,desired,gravity):return None

    def progress_axes(self,moving,desired,actual):
        return modules_progress_axes(self.m,self.bridge.trim_axes,moving,desired,actual)

    def check_actuator_feedback(self,state,desired):
        self.guard.feedback_ok(state,desired,True);self.joint2.feedback_ok(state,desired)

    def _encode(self, sample, row):
        state=row['feedback'];now_ns=row['timestamp_ns']
        if (state.get('owner')!='openarm_left_runtime' or state.get('interface')!='can1'
                or state.get('session')!=self.session):raise ValueError('Wrong feedback owner/session')
        if self.last_ns is not None and not 0<now_ns-self.last_ns<=100_000_000:
            raise ValueError('Controller clock gap or catch-up burst')
        if not 0<=now_ns-state['timestamp_ns']<=100_000_000:
            raise ValueError('Feedback expired before SDK encoding')
        if sample['published_ns']>now_ns or sample['sampled_ns']!=now_ns:
            raise ValueError('Future reference reached the controller')
        if sample['source_kind']=='action_shadow':
            source=sample.get('observation_ns')
            if type(source) is not int or not 0<=now_ns-source<=POLICY_MAX_AGE_NS:
                raise ValueError('Policy source expired at the actual control sample')
        q=np.array(state['qpos_rad']);v=np.array(state['qvel_rad_s'])
        desired=np.r_[sample['q'],self.gripper.reference if self.gripper else self.fixed_gripper]
        self.check_actuator_feedback(state,desired)
        gravity=self.dynamics.gravity(q)
        model_ceiling=self.core.BUDGET[:7]
        if self.runtime_scope is not None and self.runtime_scope.value['schema']=='pi05_robot_task_scope_v1':
            model_ceiling=np.asarray(self.plan['command_budget_nm'])[:7]
        if np.any(np.abs(gravity[:7])>model_ceiling):raise ValueError('Model load exceeds bound model ceiling')
        if abs(gravity[1])>.85*self.guard.budget[1]:raise ValueError('J2 model load ceiling')
        age=(now_ns-self.start_ns)/1e9
        # Reject geometry before advancing any actuator state. The geometry
        # review already includes the jaw's bounded forward travel margin.
        model_review=self.review_reference(sample,row,desired,gravity)
        grip=self.gripper.step(sample,float(q[7]),float(v[7]),
            previous_limited=bool(self.last_limited[7])) if self.gripper else None
        desired[7]=grip['reference_rad'] if grip else self.fixed_gripper
        moving=np.r_[np.abs(sample['velocity'])>1e-10,
                     abs(grip['reference_velocity_rad_s'])>1e-10 if grip else False]
        direction=np.where(moving,np.sign(desired-self.desired),0.)
        wire,ff,j2_direction=self.command_candidates(desired,gravity,age,q,moving)
        wire[7]=desired[7];ff[7]=float(grip.get('feedforward_nm',0.)) if grip else 0.
        wire_candidate=wire.copy();wire_saturated=np.zeros(8,bool)
        if self.runtime_scope is not None and self.runtime_scope.value['schema']=='pi05_robot_task_scope_v1':
            # Gravity/support offsets are command candidates. Saturate these
            # offsets at the registered device envelope; the policy reference
            # and the encoder's bounds, budgets and slew checks remain intact.
            wire=np.clip(wire,self.guard.lower,self.guard.upper)
            wire_saturated=wire!=wire_candidate
        gains,damping=self.gain_arrays(age)
        gains[7]=grip['kp'] if grip else 0.;damping[7]=grip['kd'] if grip else 0.
        encoded=self.guard.encode_vector(wire,q,v,gains,damping,ff,age)
        for i,item in enumerate(encoded):
            if wire_saturated[i]:item['limited']=True
        self.joint2.check_progress(encoded[1],q,desired,age,j2_direction)
        requested=self.progress_axes(moving,desired,q)
        requested[1]=False
        self.guard.check_progress(encoded,q,desired,age,requested,direction,
            qualified_gripper_hold=bool(grip and grip['qualified_endpoint_hold']))
        # 不分发packet或param对象。数据只转换为审计字节，调用方没有send接口。
        packets=[dict(motor_id=i+1,can_id=int(item['packet'].send_can_id),
            payload_hex=bytes(item['packet'].data).hex(),position_code=int(item['code']),
            decoded_position_rad=float(item['q']),wire_requested_rad=float(item['wire_q']),
            decoded_kp=float(item['kp']),decoded_kd=float(item['kd']),
            decoded_velocity_target_rad_s=float(item['v']),decoded_ff_nm=float(item['ff']),
            nominal_nm=float(item['nominal']),effort_limited=bool(item['effort_limited']),
            limited=bool(item['limited']),selected_for_arm_audit=i<7,
            selected_for_gripper_audit=bool(i==7 and self.gripper)) for i,item in enumerate(encoded)]
        result=dict(kind='sdk_encode_only_vector',timestamp_ns=now_ns,age_s=age,
            reference_published_ns=sample['published_ns'],reference_source_kind=sample['source_kind'],
            sequence=sample.get('sequence'),row=sample.get('row'),
            policy_suppression_reason=sample.get('source_suppression_reason'),
            sampled_reference_raw=desired.tolist(),sampled_reference_velocity_rad_s=sample['velocity'].tolist(),
            wire_raw=[x['wire_q'] for x in encoded],feedforward_nm=ff.tolist(),
            wire_candidate_raw=wire_candidate.tolist(),wire_envelope_saturation=wire_saturated.tolist(),
            body_trim_rad=self.bridge.trim.tolist(),j2_trim_rad=self.joint2.bridge.trim.tolist(),
            packets=packets,command_budget_nm=self.guard.budget.tolist(),
            feedback_stop_nm=self.guard.feedback_stop.tolist(),
            selected_arm_motor_ids=list(range(1,8)),motor8_control_integrated=self.gripper is not None,
            persistent_gripper=grip,
            model_review=model_review,
            static_model_ceiling_nm=np.asarray(model_ceiling).tolist(),
            hardware_control=False,execution_eligible=False,frames_transmitted=0,
            collision_checked=False,physical_dynamics_validated=False)
        self.last_wire=np.array([x['wire_q'] for x in encoded]);self.last_ff=ff.copy()
        self.last_limited=np.array([x['limited'] for x in encoded]);self.desired=desired.copy()
        self.last_ns=now_ns;self.frames+=1
        return result


def modules_progress_axes(modules,axes,moving,desired,actual):
    return modules['deployment_bridge'].progress_axes(axes,moving,desired,actual)
