"""One-action receding-horizon adapter; never converts model output to raw CAN."""
import numpy as np
from offline_adapter import finite
from scipy.spatial.transform import Rotation
from fast_kinematics import solve_ik
from deployment_contract import DeploymentContract
from deployment_geometry import reviewed_path,qualify_path,trajectory_record

def plan_policy_step(g,dynamics,observation_raw,current_raw,actions,contract=DeploymentContract()):
    from adapter import libero_delta_target
    contract.validate();observed=finite(observation_raw,(8,));current=finite(current_raw,(8,));actions=finite(actions,(10,7))
    q=g.calibration.arm_q(current);g.model.check_q(q);g.gripper.check_position(float(current[7]))
    eef=g.calibration.policy_from_base@g.model.fk(g.calibration.arm_q(observed))@g.calibration.tcp_to_eef
    lower=np.maximum(g.model.lower,q-contract.policy_arm_step_rad);upper=np.minimum(g.model.upper,q+contract.policy_arm_step_rad)
    rejected=[]
    # Scale only the continuous arm delta; discrete gripper intent is unchanged.
    for scale in (.02,.01,.005):
        target_eef=libero_delta_target(eef,actions[0],scale)
        target=np.linalg.inv(g.calibration.policy_from_base)@target_eef@np.linalg.inv(g.calibration.tcp_to_eef)
        reach=g.reach_certificate(target)
        if reach['outside_distance_m']>5e-5:rejected.append(dict(scale=scale,reason='outside_certified_outer_reach'));continue
        path_limits=reviewed_path([current,current],20.)[1]
        solved=solve_ik(g,target,q,lower,upper,path_limits,max_evaluations=40,restarts=False)
        if not solved['reached']:rejected.append(dict(scale=scale,reason='no_ik_in_half_degree_envelope'));continue
        grip=g.gripper.next_target(float(current[7]),float(actions[0,6]),dt_s=.05,observation_age_s=0)['motor_rad']
        goal=np.r_[g.calibration.raw_q(solved['q']),grip]
        if abs(goal[7]-current[7])>contract.policy_gripper_step_rad+1e-10:raise ValueError('Unexpected gripper amplification')
        try:g.calibration.state(g.model,goal)
        except ValueError:rejected.append(dict(scale=scale,reason='rotation_chart_invalid'));continue
        path,limits=reviewed_path([current,goal],20.)
        qualification=qualify_path(g,dynamics,path,current,limits)
        if not qualification['passed']:rejected.append(dict(scale=scale,reason='path_or_load_rejected'));continue
        return dict(passed=True,selected_policy_rows=[0],unexecuted_policy_rows=list(range(1,10)),arm_action_scale=scale,
            gripper_sign_scaled=False,observation_raw=observed.tolist(),start_raw=current.tolist(),goal_raw=goal.tolist(),
            solution=solved,qualification=qualification,trajectory=trajectory_record(path),rejected_scales=rejected,
            hardware_control=False,actions_executed=0)
    return dict(passed=False,rejection_reason='no_valid_bounded_first_action',rejected_scales=rejected,hardware_control=False,actions_executed=0)

