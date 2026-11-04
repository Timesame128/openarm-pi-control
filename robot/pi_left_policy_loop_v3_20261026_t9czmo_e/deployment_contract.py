"""Deployment timing contract: cloud delay is distinct from local control health."""
from dataclasses import dataclass,asdict
import hashlib
import json
import math
import numpy as np

CHECKPOINT='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999'

@dataclass(frozen=True)
class DeploymentContract:
    observation_max_age_s:float=.600
    feedback_max_age_s:float=.100
    arm_start_drift_rad:float=math.pi/180*.10
    gripper_start_drift_rad:float=.003
    policy_arm_step_rad:float=math.pi/180*.5
    policy_gripper_step_rad:float=.00125
    control_period_s:float=.05

    def validate(self):
        if any(not math.isfinite(v) or v<=0 for v in asdict(self).values()):raise ValueError('Invalid deployment contract')
        if not .2<=self.observation_max_age_s<=1.:raise ValueError('Observation budget bounded to 0.2-1 second')
        if self.feedback_max_age_s>.1 or self.control_period_s!=.05:raise ValueError('Do not relax local feedback or control cadence')
        if self.arm_start_drift_rad>math.pi/180*.15 or self.gripper_start_drift_rad>.003:raise ValueError('Start drift too large')
        if self.policy_arm_step_rad>math.pi/180*.5 or self.policy_gripper_step_rad>.00125:raise ValueError('First policy prefix is bounded')

    def receipt(self,observation_ns,received_ns,now_ns):
        self.validate()
        if any(not isinstance(v,(int,np.integer)) or v<=0 for v in (observation_ns,received_ns,now_ns)):raise ValueError('Original positive timestamps required')
        ordered=observation_ns<=received_ns<=now_ns
        age=(now_ns-observation_ns)/1e9
        return dict(passed=bool(ordered and age<=self.observation_max_age_s),observation_age_s=age,
            maximum_age_s=self.observation_max_age_s,reason=None if ordered and age<=self.observation_max_age_s else 'timestamps_out_of_order' if not ordered else 'observation_expired')

    def admit(self,proposal,feedback,now_ns,last_sequence,session):
        timing=self.receipt(proposal['observation_ns'],proposal['received_ns'],now_ns)
        reasons=[] if timing['passed'] else [timing['reason']]
        if not 0<=now_ns-feedback['timestamp_ns']<=self.feedback_max_age_s*1e9:reasons.append('feedback_expired')
        if proposal['sequence']<=last_sequence:reasons.append('proposal_replayed')
        if proposal.get('session')!=session or feedback.get('session')!=session:reasons.append('wrong_session')
        if proposal.get('generation')!=feedback.get('generation'):reasons.append('old_hold_generation')
        if feedback.get('phase')!='waiting_policy':reasons.append('not_holding_for_policy')
        if feedback.get('motor_status_codes')!=[1]*8:reasons.append('motors_not_enabled')
        if proposal.get('model_metadata',{}).get('checkpoint')!=CHECKPOINT or proposal.get('model_metadata',{}).get('num_steps')!=10:reasons.append('wrong_checkpoint_contract')
        reference=np.asarray(proposal['observation_raw'],float);current=np.asarray(feedback['qpos_rad'],float)
        if reference.shape!=(8,) or current.shape!=(8,) or not np.isfinite(reference).all() or not np.isfinite(current).all():raise ValueError('Malformed state')
        if np.max(np.abs(reference[:7]-current[:7]))>self.arm_start_drift_rad or abs(reference[7]-current[7])>self.gripper_start_drift_rad:reasons.append('state_moved_since_observation')
        return dict(passed=not reasons,reasons=reasons,timing=timing)

def canonical_hash(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def policy_motion_result(start,goal,before,after):
    start,goal,before,after=[np.asarray(v,float) for v in (start,goal,before,after)]
    if any(v.shape!=(8,) or not np.isfinite(v).all() for v in (start,goal,before,after)):raise ValueError('Malformed motion result')
    quantum=25/65535
    requested=goal-start;measured=after-before
    active=np.abs(requested)>=1.5*quantum
    minimum=np.maximum(quantum,np.abs(requested)-np.r_[np.repeat(.002,7),.01])
    direction=bool(np.any(active) and np.all(np.sign(measured[active])==np.sign(requested[active])))
    amplitude=bool(np.any(active) and np.all(np.abs(measured[active])>=minimum[active]-1e-10))
    return dict(passed=direction and amplitude,direction_correct=direction,amplitude_verified=amplitude,
        requested_delta_rad=requested.tolist(),measured_delta_rad=measured.tolist(),qualified_axes=np.flatnonzero(active).tolist())

def policy_motion_feasible(start,goal,before):
    """Even perfect target tracking must be able to pass actual-motion checks."""
    return policy_motion_result(start,goal,before,goal)

def verify_return_bridge(record,plan,session,proposal_sha256,start,goal):
    """Verify a CPU-prequalified direct return; never admit a new policy action."""
    from gripper_execution import execution_profile,goal_in_scope,validate_policy_trajectory
    profile=execution_profile(plan)
    value=dict(record);digest=value.pop('return_bridge_sha256')
    if canonical_hash(value)!=digest:raise ValueError('Changed return bridge')
    if (record.get('scope')!='post_policy_direct_return' or record.get('session')!=session
        or record.get('plan_sha256')!=plan['plan_sha256'] or record.get('source_code_sha256')!=plan['source_code_sha256']
        or record.get('proposal_sha256')!=proposal_sha256):raise ValueError('Wrong return bridge identity')
    start,goal=[np.asarray(q,float) for q in (start,goal)]
    path=record['trajectory'];positions=np.asarray(path['positions'],float);times=np.asarray(path['times_s'],float)
    if (start.shape!=(8,) or goal.shape!=(8,) or positions.ndim!=2 or positions.shape[1]!=8 or len(positions)<2
        or times.shape!=(len(positions),) or not np.isfinite(positions).all() or not np.isfinite(times).all()
        or not np.isfinite(start).all() or not np.isfinite(goal).all() or not np.all(np.diff(times)>0)):
        raise ValueError('Malformed return bridge')
    if (np.max(np.abs(positions[0]-start))>1e-10 or np.max(np.abs(positions[-1]-goal))>1e-10
        or np.max(np.abs(np.asarray(record['start_raw'])-start))>1e-10
        or np.max(np.abs(np.asarray(record['goal_raw'])-goal))>1e-10):raise ValueError('Return bridge endpoint changed')
    if (np.any(positions<np.minimum(start,goal)-1e-9) or np.any(positions>np.maximum(start,goal)+1e-9)
        or np.max(np.abs(goal[:7]-start[:7]))>math.radians(3.5)+1e-10
        or not goal_in_scope(start[7],goal[7],profile,.00125)):raise ValueError('Return bridge outside reviewed short segment')
    velocity=np.asarray(path['analytic_peak_velocity_rad_s'],float);acceleration=np.asarray(path['analytic_peak_acceleration_rad_s2'],float)
    if (velocity.shape!=(8,) or acceleration.shape!=(8,) or not np.isfinite(velocity).all() or not np.isfinite(acceleration).all()
        or np.any(velocity<0) or np.any(acceleration<0) or max(velocity[:7])>math.radians(.25)+1e-10
        or velocity[7]>(.002 if profile is None else profile['speed_rad_s'])+1e-10 or max(acceleration[:7])>math.radians(.25)+1e-10
        or acceleration[7]>.05+1e-10):raise ValueError('Return bridge changes speed budget')
    if profile is not None:validate_policy_trajectory(path,start,goal,profile)
    q=record['qualification']
    if not (q.get('passed') and q['continuous']['passed'] and q['dynamics']['passed']):raise ValueError('Return bridge not qualified')
    return True


