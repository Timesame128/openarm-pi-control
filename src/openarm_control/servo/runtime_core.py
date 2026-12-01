"""P0.4b 冷启动至持续编码的纯计算桥。仍无设备或发送接口。"""
import numpy as np

from openarm_control.servo.encode_only import EncodeOnlyOwner
from openarm_control.runtime.task_configuration import ARM_ARRIVAL_TOLERANCE_RAD
from openarm_control.sensing.active_keyboard_profile import KEYBOARD_HOLD_REASONS, validate_keyboard_event


class FaultHoldJaw:
    """Brake the accepted jaw reference and retain its existing support output."""
    def __init__(self,jaw,accepted,profile):
        self.reference=float(accepted['reference_rad']);self.velocity=float(accepted['reference_velocity_rad_s'])
        self.last_ns=jaw.last_ns;self.profile=profile;self.accepted=dict(accepted)
        self.acceleration=profile['acceleration_rad_s2']
    def step(self,sample,actual,velocity,*,previous_limited=False):
        now=sample['sampled_ns'];dt=(now-self.last_ns)/1e9
        if not 0<dt<=.1:raise ValueError('Fault hold jaw control gap')
        used=min(dt,abs(self.velocity)/self.acceleration)
        self.reference+=self.velocity*used-.5*np.sign(self.velocity)*self.acceleration*used**2
        self.velocity=float(np.sign(self.velocity)*max(0.,abs(self.velocity)-self.acceleration*dt))
        if not self.profile['closed_rad']<=self.reference<=self.profile['open_rad']:
            raise ValueError('Fault hold jaw brake outside measured interval')
        self.last_ns=now
        return dict(self.accepted,phase='geometry_fault_hold',reference_rad=self.reference,
            reference_velocity_rad_s=self.velocity,qualified_endpoint_hold=False)


class RuntimeActuationCore(EncodeOnlyOwner):
    def __init__(self,modules,model,row,dynamics,*,runtime_scope=None,model_guard=None,episode_contract=None,source_identity=None):
        self.runtime_scope=runtime_scope;self.model_guard=model_guard
        if runtime_scope is not None:
            if model_guard is None:raise ValueError('Scoped runtime requires the model guard')
            modules=dict(modules,plan=runtime_scope.bind_plan(modules['plan']))
        self.episode_contract=episode_contract
        self.source_identity=source_identity
        self.keyboard_profile_sha256=(episode_contract or {}).get('action_source',{}).get('profile_sha256')
        if episode_contract is not None:
            if runtime_scope is None:raise ValueError('Episode requires a scoped runtime')
            from openarm_control.runtime.episode_contract import bind_episode
            modules=dict(modules,plan=bind_episode(modules['plan'],episode_contract))
        home=np.asarray(modules['plan']['home_raw'],float)
        row=dict(row,desired=home.tolist(),wire_raw=home.tolist(),ff_nm=[0.]*8)
        super().__init__(modules,model,row,home[:7],dynamics,persistent_gripper=True,runtime_scope=runtime_scope)
        if self.is_robot_task():
            from openarm_control.runtime.task_configuration import task_actuator_profile
            profile=task_actuator_profile(modules)
            if (self.guard.history or self.plan.get('task_actuator_profile')!=profile['name']
                    or any(self.plan[k]!=profile[k] for k in ('command_budget_nm','feedback_stop_nm'))):
                raise ValueError('Unbound task actuator load profile')
            # The frozen guard retains SDK coding, slew and directed-progress
            # checks. Apply the scope-bound numeric profile before preload.
            self.guard.budget=np.asarray(profile['command_budget_nm'],float)
            self.guard.feedback_stop=np.asarray(profile['feedback_stop_nm'],float)
        self.support_ready=False;self.handoff=None;self.continuous_support=None;self.fresh_policy_context=False;self.local_hold_context=False
        self.analytic_stage_context=False
        self.geometry_stop_context=False;self.last_encoded=None
        self.configure_task_support()
        if episode_contract is not None and episode_contract.get('intent_mode') in ('hold_current','supported_bottle','pick_bottle'):
            self.gripper.request_local_hold('task_configuration_hold_current')

    def encode(self,sample,row):
        if hasattr(self.gripper,'set_feedback'):self.gripper.set_feedback(row['feedback'],getattr(self,'last_jaw_nominal_nm',0.))
        if self.runtime_scope is not None:
            try:self._validate_source(sample,row)
            except Exception as exc:self.fault=repr(exc);raise
        self.fresh_policy_context=sample['source_kind']=='action_shadow'
        self.analytic_stage_context=bool(sample['source_kind']=='hold' and sample.get('local_reason') in
            ('bottle_return_to_contact_pose','scoped_current_start_return'))
        event=sample.get('buffer_event',{})
        self.local_hold_context=bool(not self.analytic_stage_context and sample['source_kind']=='hold' and row['feedback'].get('phase')=='RUNNING'
            and (sample.get('arm_suppression_reason')=='supported_grasp_arm_hold'
                 or event.get('kind')=='hold' and (event.get('reason') in ('no_unused_prediction','source_cannot_cover_original_forward_window')
                    or self.is_robot_task() and (self.episode_contract or {}).get('intent_mode')=='hold_current'
                    and self.keyboard_profile_sha256 is not None and event.get('source_kind')=='keyboard' and event.get('reason') in KEYBOARD_HOLD_REASONS)))
        result=super().encode(sample,row)
        self.last_jaw_nominal_nm=float(result['packets'][7]['nominal_nm'])
        self.last_jaw_kp=float(result['packets'][7]['decoded_kp'])
        result['continuous_support']=self.continuous_support.last_report if self.continuous_support is not None else None
        result['reference_tracking_stop_applied']=not self.is_robot_task()
        result['reference_tracking_error_rad']=(np.asarray(row['feedback']['qpos_rad'])-np.asarray(result['sampled_reference_raw'])).tolist()
        result['j4_within_analytic_arrival_tolerance']=bool(self.is_robot_task() and self.analytic_stage_context
            and abs(result['reference_tracking_error_rad'][3])<=ARM_ARRIVAL_TOLERANCE_RAD)
        result['j4_within_reviewed_arrival_tolerance']=bool(self.is_robot_task() and (self.analytic_stage_context or self.reviewed_local_hold())
            and abs(result['reference_tracking_error_rad'][3])<=ARM_ARRIVAL_TOLERANCE_RAD)
        self.last_encoded=result
        return result

    def begin_geometry_stop(self):
        if not self.is_robot_task() or not self.support_ready or self.last_encoded is None or self.fault is not None:
            raise ValueError('Geometry hold requires an established healthy task support bridge')
        accepted=self.last_encoded['persistent_gripper']
        self.gripper=FaultHoldJaw(self.gripper,accepted,self.plan['gripper_execution'])
        # Preserve the live bridge, its feedforward, trim, encoder history and
        # J2 component. A cold restart here would remove the existing support.
        self.geometry_stop_context=True

    def is_robot_task(self):
        return self.runtime_scope is not None and self.runtime_scope.value['schema']=='pi05_robot_task_scope_v1'

    def configure_task_support(self):
        if self.is_robot_task():
            profile=self.runtime_scope.value['native_reference_support']
            self.bridge.trim_cap[0]=profile['joint1_trim_cap_rad']
            self.bridge.trim_cap[3]=profile['joint4_trim_cap_rad']
            self.bridge.trim_cap[6]=profile['joint7_trim_cap_rad']

    def reviewed_local_hold(self):
        support=self.continuous_support
        return bool(self.local_hold_context and support is not None and support.accepted_reference
                    and support.profile.get('local_hold_requires_prior_policy'))

    def check_actuator_feedback(self,state,desired):
        if not self.is_robot_task():return super().check_actuator_feedback(state,desired)
        # Task references carry policy intent. Request saturation and directed
        # progress checks supervise their execution; no reference-relative
        # angle threshold is added to the actual actuator feedback checks.
        q,v,tau=[self.core.array8(state[k]) for k in ('qpos_rad','qvel_rad_s','qtorque_nm')]
        if state['motor_status_codes']!=[1]*8:raise ValueError('Motor status disagrees with executor state')
        if np.any(np.abs(tau)>self.guard.feedback_stop):raise ValueError('Feedback torque stop')
        if np.any(q<self.guard.lower-.003) or np.any(q>self.guard.upper+.003):raise ValueError('Feedback outside stage envelope')
        p=self.m['j2_contract'].PARAMETERS
        if abs(q[1]-self.joint2.origin)>p['actual_envelope_rad'] or abs(v[1])>p['feedback_velocity_stop_rad_s']:
            raise ValueError('Integrated J2 actual position/velocity stop')
        if self.geometry_stop_context:
            self.guard.feedback_ok(state,desired,True)

    def _validate_source(self,sample,row):
        if self.runtime_scope is None:return None
        if sample.get('session')!=self.session:raise ValueError('Foreign scoped reference session')
        if sample.get('scope_sha256')!=self.runtime_scope.sha256:raise ValueError('Unbound scoped reference')
        event=sample.get('buffer_event')
        if event is not None:
            validate_keyboard_event(event,row['feedback'],self.keyboard_profile_sha256,self.source_identity)
        elif self.keyboard_profile_sha256 is not None and sample['source_kind']=='action_shadow':
            raise ValueError('Keyboard action lacks prepared source identity')
        if sample['source_kind']=='action_shadow':
            generation=row['feedback'].get('generation')
            if type(generation) is not int or generation<1 or sample.get('observation_generation')!=generation:
                raise ValueError('Policy generation differs from active owner')
    def review_reference(self,sample,row,desired,gravity):
        if self.runtime_scope is None:return None
        if self.episode_contract is not None:
            from openarm_control.runtime.episode_contract import check_episode_reference
            check_episode_reference(self.episode_contract,self.runtime_scope.start,desired)
        return self.model_guard.review(sample,row,desired,gripper_velocity=self.gripper.velocity,
            braking_only=self.geometry_stop_context)

    def progress_axes(self,moving,desired,actual):
        if self.geometry_stop_context:
            # A stationary load-bearing hold requests no arm progress. Its
            # feedback envelope, tracking, torque and packet budgets stay live.
            return np.asarray(moving,bool).copy()
        requested=super().progress_axes(moving,desired,actual)
        if self.reviewed_local_hold():
            # The additional hold learning must not escape the existing2s
            # high-output/no-progress check merely because v_reference=0.
            requested|=self.bridge.trim_axes&(np.abs(desired-actual)>=2*25/65535-1e-12)
        if (self.is_robot_task() and (self.analytic_stage_context or self.reviewed_local_hold())
                and abs(desired[3]-actual[3])<=ARM_ARRIVAL_TOLERANCE_RAD):
            # A reviewed waypoint/hold already accepts this measured position.
            # Outside the same arrival tolerance the original2s rule applies.
            requested[3]=False
        return requested

    def startup_ready(self,state,recent):
        if self.runtime_scope is None:return True
        return self.arrival_ok(state,recent)

    def arrival_ok(self,state,recent):
        if self.runtime_scope is None:return True
        q=np.asarray(state['qpos_rad']);goal=np.asarray(self.plan['home_raw'])
        if len(recent)<10:return False
        values=np.asarray([x['qpos_rad'] for x in recent])
        return bool(np.max(np.abs(q[:7]-goal[:7]))<=.003 and
            np.max(np.ptp(values[:,:7],axis=0))<=2*25/65535+1e-10 and
            self.joint2.stable(goal,state,values))

    def gain_arrays(self,age):
        ramp=self.core.smooth(age/2.) if age<8. else 1.
        return self.core.KP*ramp,self.core.KD*ramp

    def command_candidates(self,desired,gravity,age,q,moving):
        if age<8.:
            # 与冻结Mission._tick相同的承载公式。J2/夹爪随后独立处理，
            # 不把模型重力上限提升到更大的请求预算。
            alpha=self.core.smooth((age-2.)/2.)
            bias=alpha*(1-self.core.smooth((age-4.)/4.))
            limits=np.minimum(self.core.BUDGET,2.95)
            ff=np.clip(.65*gravity,-limits,limits)*alpha;ff[7]=0.
            home_gravity=self.dynamics.gravity(self.plan['home_raw'])
            wire=desired-bias*np.clip(.65*home_gravity,-limits,limits)/self.core.KP
        elif not self.support_ready:
            # 继承最后一次输出和一直保持的参考，不重新锚定到承载偏差中的q。
            axes=self.bridge.trim_axes.copy()
            self.bridge=self.m['deployment_bridge'].DeploymentBridge(
                desired,self.last_wire,gravity,self.last_ff,age,trim_axes=axes)
            self.configure_task_support()
            wire=self.last_wire.copy();ff=self.last_ff.copy();self.support_ready=True
            self.handoff=dict(age_s=age,wire_inherited=True,feedforward_inherited=True,
                              joint2_state_preserved=True,gripper_state_preserved=True,
                              reference_rebased_to_feedback=False)
            if self.runtime_scope is not None and 'continuous_support' in self.runtime_scope.value:
                from openarm_control.servo.continuous_support import ContinuousSupport
                self.continuous_support=ContinuousSupport(self.bridge,profile=self.runtime_scope.value['continuous_support'])
        elif self.continuous_support is not None:
            wire,ff=self.continuous_support.update(desired,gravity,age,q,moving,self.last_limited,
                fresh_policy=self.fresh_policy_context,local_hold=self.local_hold_context,
                reviewed_native_reference=bool(self.is_robot_task() and self.analytic_stage_context))
        else:wire,ff=self.bridge.update(desired,gravity,age,q,moving,self.last_limited)
        wire[1],direction=self.joint2.command(desired,q,age,self.last_limited)
        ff[1]=0.
        return wire,ff,direction

    def preload(self,state):
        """停用状态下预装载零增益。返回审计字节，不调用enable或send。"""
        home=np.asarray(self.plan['home_raw'],float)
        self.guard.feedback_ok(state,home,False)
        encoded=self.guard.encode_vector(home,np.array(state['qpos_rad']),np.array(state['qvel_rad_s']),
            np.zeros(8),np.zeros(8),np.zeros(8),0.)
        return [dict(motor_id=i+1,can_id=int(p['packet'].send_can_id),
            payload_hex=bytes(p['packet'].data).hex(),decoded_kp=float(p['kp']),
            decoded_kd=float(p['kd']),nominal_nm=float(p['nominal']),wire_requested_rad=float(p['wire_q']))
            for i,p in enumerate(encoded)]
