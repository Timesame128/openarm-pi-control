"""Proposed supported-bottle task scope, not a hardware authorization."""
import numpy as np

NAME='supported_bottle_j1_5p5_j4_4p5_v1'
BUDGET=np.array([5.5,1.5,3.,4.5,.6,.6,.6,.2])
FEEDBACK_STOP=np.array([5.6,1.7,3.,4.6,.7,.7,.7,.35])
PROFILE=dict(mode=NAME,command_budget_nm=BUDGET.tolist(),
             feedback_stop_nm=FEEDBACK_STOP.tolist(),
             arm_speed_deg_s=.25,arm_acceleration_deg_s2=.25,
             j1_trim_cap_deg=.8,j1_high_effort_nm=2.25,j4_high_effort_nm=1.35,
             maximum_policy_steps=0,cumulative_policy_arm_deg=0.,
             support_height_m=.125,platform_front_from_initial_tcp_m=.215,
             bottle_forward_from_initial_tcp_m=.25,bottle_diameter_m=.065,
             bottle_height_m=.20,supported_contact_only=True,lift_authorized=False,
             session_maximum_s=2400.,outward_soft_deadline_s=1200.,alignment_wait_maximum_s=60.,
             operator_alignment_valid_s=90.,contact_hold_after_qualified_s=5.,
             policy_intent_wait_maximum_s=35.,policy_arm_actions_executed=False,
             policy_scope='fresh_first_row_gripper_close_intent_after_local_alignment')
