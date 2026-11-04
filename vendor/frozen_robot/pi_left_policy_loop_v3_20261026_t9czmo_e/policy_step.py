"""One-action receding-horizon adapter; never converts model output to raw CAN."""
import numpy as np
from offline_adapter import finite
from scipy.spatial.transform import Rotation
from fast_kinematics import solve_ik
from deployment_contract import DeploymentContract,policy_motion_feasible
from deployment_geometry import reviewed_path,qualify_path,trajectory_record

def plan_policy_step(g,dynamics,observation_raw,current_raw,actions,contract=DeploymentContract(),anchor_raw=None,gripper_execution=None,gripper_control=None,joint2_control=None,joint2_reference_anchor_raw=None,endpoint_tube=None):
    from adapter import libero_delta_target
    from gripper_execution import execution_profile,intent_record,goal_in_scope
    profile=execution_profile({'gripper_execution':gripper_execution})
    contract.validate();observed=finite(observation_raw,(8,));current=finite(current_raw,(8,));actions=finite(actions,(10,7))
    q=g.calibration.arm_q(current);g.model.check_q(q);g.gripper.check_position(float(current[7]))
    eef=g.calibration.policy_from_base@g.model.fk(g.calibration.arm_q(observed))@g.calibration.tcp_to_eef
    lower=np.maximum(g.model.lower,q-contract.policy_arm_step_rad);upper=np.minimum(g.model.upper,q+contract.policy_arm_step_rad)
    if anchor_raw is not None:
        anchor=finite(anchor_raw,(8,));anchor_q=g.calibration.arm_q(anchor)
        lower=np.maximum(lower,anchor_q-contract.policy_arm_step_rad)
        upper=np.minimum(upper,anchor_q+contract.policy_arm_step_rad)
        if np.any(lower>upper):raise ValueError('Current hold left the cumulative envelope')
    rejected=[]
    if joint2_control is not None:
        from joint2_control import control_profile
        control_profile({'joint2_control':joint2_control})
        if joint2_reference_anchor_raw is None:raise ValueError('Qualified J2 anchor required')
        radius=joint2_control['policy_cumulative_reference_rad'];center=float(joint2_reference_anchor_raw)
        lower[1]=max(lower[1],center-radius);upper[1]=min(upper[1],center+radius)
        if lower[1]>upper[1]:raise ValueError('J2 cumulative scope exhausted')
    # Scale only the continuous arm delta; discrete gripper intent is unchanged.
    for scale in ((.005,.01,.02) if endpoint_tube is not None else (.02,.01,.005)):
        target_eef=libero_delta_target(eef,actions[0],scale)
        target=np.linalg.inv(g.calibration.policy_from_base)@target_eef@np.linalg.inv(g.calibration.tcp_to_eef)
        reach=g.reach_certificate(target)
        if reach['outside_distance_m']>5e-5:rejected.append(dict(scale=scale,reason='outside_certified_outer_reach'));continue
        path_limits=reviewed_path([current,current],20.)[1]
        solved=solve_ik(g,target,q,lower,upper,path_limits,max_evaluations=40,restarts=False)
        if not solved['reached']:rejected.append(dict(scale=scale,reason='no_ik_in_half_degree_envelope'));continue
        intent=None
        if profile is None:
            grip=g.gripper.next_target(float(current[7]),float(actions[0,6]),dt_s=.05,observation_age_s=0)['motor_rad']
        else:
            intent=intent_record(g.gripper,float(current[7]),float(actions[0,6]),profile)
            grip=intent['endpoint_rad']
        if anchor_raw is not None and profile is None:
            grip=float(np.clip(grip,anchor[7]-contract.policy_gripper_step_rad,anchor[7]+contract.policy_gripper_step_rad))
        goal=np.r_[g.calibration.raw_q(solved['q']),grip]
        if anchor_raw is not None and (np.max(np.abs(goal[:7]-anchor[:7]))>contract.policy_arm_step_rad+1e-10
            or not goal_in_scope(anchor[7],goal[7],profile,contract.policy_gripper_step_rad)):
            rejected.append(dict(scale=scale,reason='outside_cumulative_envelope'));continue
        if not goal_in_scope(current[7],goal[7],profile,contract.policy_gripper_step_rad):raise ValueError('Unexpected gripper amplification')
        if not policy_motion_feasible(current,goal,observed)['passed']:
            rejected.append(dict(scale=scale,reason='target_cannot_verify_motion_from_actual_start'));continue
        try:g.calibration.state(g.model,goal)
        except ValueError:rejected.append(dict(scale=scale,reason='rotation_chart_invalid'));continue
        path,limits=reviewed_path([current,goal],20. if profile is None else profile['maximum_motion_s'],gripper_execution=profile)
        qualification=qualify_path(g,dynamics,path,current,limits,gripper_execution=profile,gripper_control=gripper_control,joint2_control=joint2_control,endpoint_tube=endpoint_tube)
        if not qualification['passed']:rejected.append(dict(scale=scale,reason='path_or_load_rejected'));continue
        return dict(passed=True,selected_policy_rows=[0],unexecuted_policy_rows=list(range(1,10)),arm_action_scale=scale,
            gripper_sign_scaled=False,observation_raw=observed.tolist(),start_raw=current.tolist(),goal_raw=goal.tolist(),
            solution=solved,qualification=qualification,trajectory=trajectory_record(path,gripper_execution=profile),gripper_intent=intent,rejected_scales=rejected,
            hardware_control=False,actions_executed=0)
    return dict(passed=False,rejection_reason='no_valid_bounded_first_action',rejected_scales=rejected,hardware_control=False,actions_executed=0)

