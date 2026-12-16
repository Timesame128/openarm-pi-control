"""P1b immutable, plan-bound numeric scope. Not a hardware authorization."""
import copy
import hashlib
import json
import numpy as np

DEG=np.pi/180.


def canonical(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def proposed_scope(modules,start,*,seed_sha256,scene_sha256,reference_speed_deg_s=.5,return_settle_deadline_s=5.,following_governor=False,continuous_support=False,continuous_support_version='v2'):
    if type(reference_speed_deg_s) not in (int,float) or reference_speed_deg_s not in (.25,.5,.75,1.):raise ValueError('Unsupported offline reference speed candidate')
    if return_settle_deadline_s not in (5.,10.):raise ValueError('Unreviewed return settling deadline')
    if type(following_governor) is not bool:raise ValueError('Invalid following profile selection')
    if type(continuous_support) is not bool:raise ValueError('Invalid continuous support selection')
    if continuous_support_version not in ('v1','v2'):raise ValueError('Invalid continuous support version')
    p=modules['plan'];start=np.asarray(start,float)
    value=dict(schema='pi05_p1b_current_pose_v1',base_plan_sha256=p['plan_sha256'],
        seed_sha256=seed_sha256,scene_sha256=scene_sha256,start_raw=start.tolist(),
        reference_speed_choice_deg_s=float(reference_speed_deg_s),
        reference_speed_rad_s=np.r_[reference_speed_deg_s*DEG,.25*DEG,np.repeat(reference_speed_deg_s*DEG,5)].tolist(),
        reference_acceleration_rad_s2=np.r_[(1 if reference_speed_deg_s==.25 else 2)*DEG,.25*DEG,np.repeat((1 if reference_speed_deg_s==.25 else 2)*DEG,5)].tolist(),
        wire_speed_rad_s=np.r_[DEG,.25*DEG,np.repeat(DEG,5),.025].tolist(),
        reference_envelope_rad=np.r_[.5*DEG,.25*DEG,np.repeat(.5*DEG,5)].tolist(),
        startup_ramp_s=8.,startup_deadline_s=12.,return_hold_s=5.,extra_model_clearance_m=.002,
        command_budget_nm=p['command_budget_nm'],feedback_stop_nm=p['feedback_stop_nm'],
        hardware_approved=False,return_target='scoped_start_arm_only_gripper_controlled_hold')
    if return_settle_deadline_s!=5.:value['return_settle_deadline_s']=float(return_settle_deadline_s)
    if following_governor:value['following_governor']=dict(mode='measured_error_pause_v1',axes=[True,False,True,True,True,True,True],pause_rad=.1*DEG,resume_rad=.05*DEG)
    if continuous_support:
        from openarm_control.servo.continuous_support import PROFILE,LEGACY_PROFILE
        value['continuous_support']=copy.deepcopy(LEGACY_PROFILE if continuous_support_version=='v1' else PROFILE)
    value['scope_sha256']=canonical(value);return value


class RuntimeScope:
    def __init__(self,value,modules):
        self.value=copy.deepcopy(value);v=copy.deepcopy(value);digest=v.pop('scope_sha256',None)
        if digest!=canonical(v):raise ValueError('Runtime scope hash changed')
        version='v1' if v.get('continuous_support',{}).get('mode')=='quiet_joint_continuous_reference_bootstrap_v1' else 'v2'
        expected=proposed_scope(modules,v['start_raw'],seed_sha256=v['seed_sha256'],scene_sha256=v['scene_sha256'],reference_speed_deg_s=v['reference_speed_choice_deg_s'],return_settle_deadline_s=v.get('return_settle_deadline_s',5.),following_governor='following_governor' in v,continuous_support='continuous_support' in v,continuous_support_version=version)
        if value!=expected:raise ValueError('Unreviewed runtime speed/budget/startup scope')
        for key in ('seed_sha256','scene_sha256'):
            if len(v[key])!=64:raise ValueError('Missing scope evidence identity')
        self._load_state(value,modules,digest)

    def _load_state(self,value,modules,digest):
        self.value=copy.deepcopy(value);v=self.value
        self.start=np.asarray(v['start_raw'],float)
        if self.start.shape!=(8,) or not np.isfinite(self.start).all():raise ValueError('Invalid scoped start')
        profile=modules['plan']['gripper_execution']
        if not profile['closed_rad']<=self.start[7]<=profile['open_rad']:raise ValueError('Scoped jaw outside measured endpoints')
        self.speed=np.asarray(v['reference_speed_rad_s']);self.acceleration=np.asarray(v['reference_acceleration_rad_s2'])
        self.wire_speed=np.asarray(v['wire_speed_rad_s'])
        self.j2_anchor=v.get('joint2_reference_anchor_raw',modules['plan']['joint2_reference_anchor_raw'])
        self.j2_origin=v.get('joint2_origin_raw',modules['plan']['joint2_origin_raw'])
        self.lower=self.start[:7]-np.asarray(v['reference_envelope_rad']);self.upper=self.start[:7]+np.asarray(v['reference_envelope_rad'])
        self.lower[1]=self.j2_anchor-.25*DEG;self.upper[1]=self.j2_anchor+.25*DEG
        if 'reference_lower_raw' in v:
            self.lower=np.asarray(v['reference_lower_raw'],float);self.upper=np.asarray(v['reference_upper_raw'],float)
            if self.lower.shape!=(7,) or self.upper.shape!=(7,) or not np.isfinite([self.lower,self.upper]).all() or np.any(self.lower>=self.upper):raise ValueError('Invalid robot operating bounds')
        if np.any(self.start[:7]<self.lower) or np.any(self.start[:7]>self.upper):raise ValueError('Scoped start outside registered operating bounds')
        self.sha256=digest
    def guard_bounds(self,modules,model):
        p=modules['plan'];grip=p['gripper_execution']
        lower=np.r_[np.maximum(model.lower,self.lower-.75*DEG),grip['closed_rad']]
        upper=np.r_[np.minimum(model.upper,self.upper+.75*DEG),grip['open_rad']]
        lower[1]=max(lower[1],self.j2_origin-modules['j2_contract'].PARAMETERS['actual_envelope_rad'])
        upper[1]=min(upper[1],self.j2_origin+modules['j2_contract'].PARAMETERS['actual_envelope_rad'])
        return lower,upper
    def bind_plan(self,original):
        # A NEW plan identity, retaining only the consumed component profiles.
        # Do not carry the old Mission routes/qualification or present a changed
        # home under the accepted plan's old content hash.
        if original['plan_sha256']!=self.value['base_plan_sha256']:raise ValueError('Wrong base plan for runtime binding')
        keys=['actuator_profile','command_budget_nm','feedback_stop_nm','joint2_origin_raw','joint2_reference_anchor_raw',
              'joint2_control','gripper_execution','gripper_control']
        p={k:copy.deepcopy(original[k]) for k in keys}
        p.update(schema='pi05_p1b_runtime_plan_v1',base_plan_sha256=original['plan_sha256'],home_raw=self.start.tolist(),
            staged_targets=[self.start.tolist()],initial_return_route=[self.start.tolist()],
            runtime_scope_sha256=self.sha256,scene_sha256=self.value['scene_sha256'],runtime_scope=copy.deepcopy(self.value))
        if self.value['schema']=='pi05_robot_task_scope_v1':
            p['schema']='pi05_task_runtime_plan_v1'
            p['joint2_origin_raw']=self.j2_origin;p['joint2_reference_anchor_raw']=self.j2_anchor
            for key in ('task_actuator_profile','command_budget_nm','feedback_stop_nm','native_reference_support'):
                p[key]=copy.deepcopy(self.value[key])
        p['plan_sha256']=canonical(p)
        return p
    def require_native_binding(self,authorization,scene_sha256):
        if authorization.get('runtime_scope_sha256')!=self.sha256 or scene_sha256!=self.value['scene_sha256']:
            raise PermissionError('Native authorization does not bind new runtime scope')
