"""Bounded rolling acceptance, with one fixed envelope and return corridor."""
import numpy as np

def policy_count(plan):
    count=plan.get('maximum_policy_steps',1)
    if type(count) is not int or not 0<=count<=3:
        raise ValueError('Only zero to three reviewed policy steps are supported')
    return count

def envelope_ok(plan,goal,contract):
    from gripper_execution import execution_profile,goal_in_scope
    profile=execution_profile(plan)
    anchor=np.asarray(plan['staged_targets'][-1],float);goal=np.asarray(goal,float)
    return bool(anchor.shape==(8,) and goal.shape==(8,) and np.isfinite(goal).all()
        and np.max(np.abs(goal[:7]-anchor[:7]))<=contract.policy_arm_step_rad+1e-10
        and goal_in_scope(anchor[7],goal[7],profile,contract.policy_gripper_step_rad))

def observer_owner_mode(phase,rolling):
    if phase in ('returning_home','home_hold','disabled'):return 'exit'
    if phase=='policy_motion':return 'pause' if rolling else 'exit'
    return 'observe'

def mission_passed(stats,plan):
    count=policy_count(plan)
    return bool(count>0 and stats['initialization_qualified']
        and stats['checkpoint_actions_executed']==count
        and stats['checkpoint_steps_dispatched']==count
        and stats['return_completed'] and stats.get('all_left_motors_disabled_after')
        and not stats['error'])
