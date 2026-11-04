"""Use the accepted motor2 adapter inside the single eight-axis CAN owner."""
import numpy as np
from deployment_contract import canonical_hash
from execution_core import array8
from j2_bridge import J2Bridge
from j2_progress import J2Progress
from j2_contract import PARAMETERS as P,Q

PROFILE=dict(mode='integrated_j2_static_bias_v1',
    accepted_component_plan_sha256='51628e8c95a091875135642d414aaa5d925ded336d0df070203aefa841981e73',
    parameters={k:P[k] for k in ('kp','kd','command_budget_nm','feedback_stop_nm','high_effort_nm','no_progress_s',
        'tracking_stop_rad','actual_envelope_rad','feedback_velocity_stop_rad_s','trim_cap_rad','trim_step_rad',
        'trim_period_s','trim_deadband_rad','capture_unwind_rad_s','endpoint_tolerance_rad','stable_span_rad')},
    policy_cumulative_reference_rad=P['delta_rad'],zero_feedforward=True)


def control_profile(plan):
    value=plan.get('joint2_control')
    if value is not None and value!=PROFILE:raise ValueError('Unreviewed J2 control profile')
    return value


def goal_in_scope(plan,goal):
    if control_profile(plan) is None:return True
    return bool(abs(array8(goal)[1]-plan['joint2_reference_anchor_raw'])<=P['delta_rad']+1e-10)


def load_qualification(report,profile):
    if profile is None:return report
    control_profile({'joint2_control':profile})
    load=max(report['dynamics']['peak_model_torque_nm'][1],
        report['dynamics'].get('governed_peak_model_torque_nm',[0.,0.])[1])
    ceiling=.85*P['command_budget_nm']
    report['joint2_load']=dict(passed=bool(load<=ceiling),peak_model_nm=float(load),ceiling_nm=ceiling)
    report['passed']=bool(report['passed'] and report['joint2_load']['passed']);return report


class Joint2Driver:
    def __init__(self,home,origin):
        home=array8(home);self.origin=float(origin);axes=np.zeros(8,bool);axes[1]=True
        self.bridge=J2Bridge(home,home,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        self.bridge.trim_cap[1]=P['trim_cap_rad'];self.bridge.trim_step_rad[1]=P['trim_step_rad']
        self.bridge.trim_deadband_rad[1]=P['trim_deadband_rad'];self.progress=J2Progress(home[1])
        self.last_reference=home.copy()
        self.bound_limited=False

    def feedback_ok(self,state,desired):
        q,v,tau=[array8(state[k]) for k in ('qpos_rad','qvel_rad_s','qtorque_nm')]
        if (abs(q[1]-self.origin)>P['actual_envelope_rad'] or abs(q[1]-desired[1])>P['tracking_stop_rad']
            or abs(v[1])>P['feedback_velocity_stop_rad_s'] or abs(tau[1])>P['feedback_stop_nm']):
            raise ValueError('Integrated J2 position/tracking/velocity/torque stop')

    def command(self,desired,actual,age,limited):
        moving=np.abs(array8(desired)-self.last_reference)>1e-10
        limited=np.asarray(limited,bool).copy();limited[1]|=self.bound_limited
        wire,_=self.bridge.update(desired,np.zeros(8),age,actual,moving,limited)
        direction=float(np.sign(desired[1]-self.last_reference[1]));self.last_reference=array8(desired).copy()
        bounded=float(np.clip(wire[1],self.origin-P['actual_envelope_rad'],self.origin+P['actual_envelope_rad']))
        self.bound_limited=abs(bounded-wire[1])>1e-12
        return bounded,direction

    def check_progress(self,item,actual,desired,age,direction):
        self.progress.check(item,float(actual[1]),float(desired[1]),age,direction)

    def stable(self,goal,state,recent):
        values=np.asarray(recent,float)
        return bool(len(values)>=10 and abs(state['qpos_rad'][1]-goal[1])<=2*Q+1e-10
            and np.ptp(values[:,1])<=Q+1e-10 and abs(state['qvel_rad_s'][1])<=.05)


def planning_start_ok(plan,start,state,recent):
    """Static reference error differs from actual motion since observation.

    The temporal drift contract remains unchanged; only use the already
    required stable endpoint tolerance for the reference-to-gripper check.
    """
    start=array8(start);q=array8(state['qpos_rad'])
    if np.max(np.abs(start[:7]-q[:7]))>.002:return False
    tolerance=.003
    if plan.get('gripper_control') is not None:
        from gripper_execution import execution_profile,endpoint_stable
        profile=execution_profile(plan)
        if (profile is not None and endpoint_stable(recent,profile)
            and abs(state['qvel_rad_s'][7])<=profile['stable_speed_rad_s']):
            tolerance=profile['endpoint_tolerance_rad']
    return bool(abs(start[7]-q[7])<=tolerance)
