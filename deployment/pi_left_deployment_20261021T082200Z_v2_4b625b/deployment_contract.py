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


