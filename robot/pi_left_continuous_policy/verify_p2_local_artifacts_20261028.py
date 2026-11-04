"""Check copied analysis identities and actionable document links; no I/O to devices."""
import hashlib
import json
import ast
from pathlib import Path
import re
import sys

root = Path(__file__).resolve().parent
read = lambda p: json.loads(p.read_text(encoding='utf-8'))
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
if '--check-prompt-scope' in sys.argv:
    prep = read(root / 'runs/p1c_preparation_20261028_v11/preparation.json')
    snapshot = root / 'runs/p1c_preparation_20261028_v11/sources/active_runtime.py'
    assert sha(snapshot) == prep['source_sha256']['active_runtime.py']
    def without_prompt(path):
        tree = ast.parse(path.read_text(encoding='utf-8'))
        tree.body = [node for node in tree.body if not (isinstance(node, ast.Assign)
            and any(isinstance(t, ast.Name) and t.id == 'PROMPT' for t in node.targets))]
        return ast.dump(tree, include_attributes=False)
    executed=root/'evidence/executed_policy_sources_20261029'
    if not executed.is_dir():executed=root/'runs/p2b_direct_policy_preparation_20261029_v1/sources'
    assert without_prompt(snapshot) == without_prompt(executed / 'active_runtime.py')
    for name, digest in prep['source_sha256'].items():
        if name != 'active_runtime.py': assert sha(executed / name) == digest, name
    print(json.dumps(dict(passed=True, only_HISTORICAL_prepared_program_change_is_task_prompt=True,
                         current_program_changed_in_step20_requires_new_binding=True,
                         old_source_snapshot_preserved=True, other_bound_sources_unchanged=27,
                         hardware_opened=False)))
    raise SystemExit(0)
a = read(root / 'evidence/p2_task_progress_final_20261028.json')
audit = read(root / 'evidence/p2_task_progress_audit_20261028.json')
done = read(root / 'evidence/step_13_p2_progress_analysis_20261028.json')
assert a['passed'] and audit['passed'] and done['analysis_completed']
assert sha(root / 'evidence/p2_task_progress_final_20261028.json') == audit['analysis_sha256'] == done['analysis_sha256']
assert sha(root / 'evidence/p2_task_progress_trace_20261028.jsonl') == a['trace_sha256'] == audit['trace_sha256'] == done['trace_sha256']
assert sha(root / 'analyze_p2_task_progress_20261028.py') == a['analyzer_sha256'] == done['analyzer_sha256']
assert sha(root / 'audit_p2_task_progress_20261028.py') == audit['auditor_sha256'] == done['auditor_sha256']
for image in a['exported_saved_frames']:
    assert sha(root / 'evidence' / image['file']) == image['sha256']
files = [root / 'P2_TASK_PROGRESS_REVIEW_20261028.md', root / 'P1C_RESULT_20261028.md', root / 'README.md',
         root.parent / 'PI05_START_HERE.md', root.parent / 'docs/pi05/NEXT_STEPS.md', root.parent / 'docs/pi05/FILE_INDEX.md',
         root / 'P2B_VISUAL_INPUT_REVIEW_20261028.md',root / 'DEPTH_ENVIRONMENT_REVIEW_20261028.md',
         root / 'CAMERA_REGISTRATION_REVIEW_20261028.md',root / 'REGISTRATION_REFINEMENT_REVIEW_20261029.md',
         root / 'BASE_REFERENCE_AND_POLICY_READINESS_20261029.md',root / 'DIRECT_POLICY_RESULT_20261029.md',
         root / 'DIRECT_POLICY_EXECUTION_REVIEW_20261029.md',root/'CONTINUOUS_EXECUTION_FIX_20261029.md',
         root/'CONTINUOUS_FIX_HARDWARE_RESULT_20261029.md',root/'STARTUP_FEEDBACK_EPOCH_FIX_20261029.md',
         root/'STARTUP_EPOCH_HARDWARE_RESULT_20261029.md',root/'STARTUP_EPOCH_HARDWARE_REVIEW_20261029.md',root/'SUPPLY_SCALE_FIX_20261029.md',
         root/'SUPPLY_SCALE_HARDWARE_RESULT_20261029.md',root/'SUPPLY_SCALE_HARDWARE_REVIEW_20261029.md',
         root/'TASK_SCALE_REVIEW_20261029.md',root/'TASK_ENTRY_RESULT_20261029.md',
         root/'BOTTLE_SCENE_INPUT_RESULT_20261029.md',
         root/'DIRECT_BOTTLE_TASK_REVIEW_20261029.md',root/'DIRECT_BOTTLE_TASK_RESULT_20261029.md']
links = []
for file in files:
    for path in re.findall(r'\]\((D:/[^)]+)\)', file.read_text(encoding='utf-8')):
        assert Path(path).is_file(), (str(file), path)
        links.append(path)
assert not a['hardware_control'] and not done['controller_changed'] and not done['new_hardware_authorization']
v = read(root / 'evidence/p2b_visual_adjusted_policy_20261028.json')
va = read(root / 'evidence/p2b_visual_adjusted_audit_20261028.json')
vd = read(root / 'evidence/step_14_p2b_visual_input_20261028.json')
assert v['passed'] and va['passed']
assert sha(root / 'evidence/p2b_visual_adjusted_policy_20261028.json') == va['diagnosis_sha256'] == vd['policy_diagnosis_sha256']
assert sha(root / 'evidence/p2b_visual_adjusted_pipeline_20261028.json') == v['input_summary_sha256'] == vd['source_pipeline_sha256']
assert v['prompt'] == vd['policy_prompt'] == 'Grasp the upright empty red-cap water bottle.'
assert not v['operator_target_coordinates_used_by_policy'] and not va['given_point_dot_product_used_for_task_success']
assert va['control_frames'] == 0 and va['original_generation_preserved'] == 0
for frame in v['images']:
    alias = frame['file'].replace('policy_target_', 'visual_adjusted_')
    assert sha(root / 'evidence' / alias) == frame['sha256']
depth_capture=read(root/'evidence/p2b_rgbd_capture_native_20261028.json')
depth_scene=read(root/'evidence/p2b_depth_environment_20261028.json')
depth_audit=read(root/'evidence/p2b_depth_audit_native_20261028.json')
depth_done=read(root/'evidence/step_15_p2b_depth_input_20261028.json')
depth_state=read(root/'evidence/p2b_depth_post_state_20261028.json')
assert depth_capture['passed'] and depth_scene['passed'] and depth_audit['passed']
assert sha(root/'evidence/p2b_rgbd_capture_native_20261028.json')==depth_scene['capture_summary_sha256']==depth_done['capture_summary_sha256']
assert sha(root/'evidence/p2b_depth_environment_20261028.json')==depth_audit['analysis_summary_sha256']==depth_done['environment_summary_sha256']
assert sha(root/'evidence/p2b_depth_audit_native_20261028.json')==depth_done['independent_audit_file_sha256']
assert sha(root/'evidence/p2b_depth_post_state_20261028.json')==depth_done['post_capture_state_sha256']
assert depth_state['final']['motor_status_codes']==[0]*8 and depth_state['control_frames_transmitted']==0
for name,h in depth_scene['source_sha256'].items():assert sha(root/name)==h
assert sha(root/'evidence/rgbd_environment_rgb_native_20261028.png')==depth_capture['samples'][-1]['image_sha256']
assert sha(root/'evidence/rgbd_environment_depth_native_20261028.png')==depth_scene['samples'][-1]['diagnostic_depth_image_sha256']
assert not depth_done['entire_automatic_robot_collision_stage_complete'] and not depth_audit['motion_clearance_qualified']
registration=read(root/'evidence/registration_final_20261028.json')
registration_audit=read(root/'evidence/registration_final_audit_20261028.json')
registration_done=read(root/'evidence/step_16_camera_registration_20261028.json')
registration_nominal=read(root/'evidence/registration_nominal_NOT_RELEASED_20261028.json')
registration_visual=read(root/'evidence/registration_visual_surface_audit_20261028.json')
assert sha(root/'evidence/registration_final_20261028.json')==registration_audit['final_summary_sha256']==registration_done['final_summary_sha256']==registration_visual['source_registration_sha256']
assert sha(root/'evidence/registration_final_audit_20261028.json')==registration_done['audit_summary_sha256']
assert sha(root/'evidence/registration_nominal_NOT_RELEASED_20261028.json')==registration_audit['nominal_registration_sha256']==registration_done['nominal_registration_sha256']
assert sha(root/'CAMERA_REGISTRATION_REVIEW_20261028.md')==registration_done['report_sha256']
assert registration_audit['passed'] and registration_done['coordinate_estimate_established']
assert not registration_done['registration_validated'] and not registration_nominal['validated'] and not registration_audit['qualification_passed']
assert registration_audit['final_query_snapshots']==286 and registration_audit['control_frames']==0
assert registration['all_four_outer_corners_observed'] and registration['depth_fit']['heldout_D_passed']
assert registration_done['tests']['passed']==29 and registration_done['physical_uncertainty_bound_m'] is None
for name,h in registration_audit['source_snapshots_sha256'].items():assert sha(root/name)==h,name
assert sha(root/'audit_visual_surface_difference.py')==registration_visual['source_sha256']
refinement_done=read(root/'evidence/step_17_registration_refinement_20261029.json')
near=read(root/'evidence/reference_near_analysis_20261029.json')
near_audit=read(root/'evidence/reference_near_audit_20261029.json')
refinement_audit=read(root/'evidence/registration_refinement_audit_20261029.json')
assert refinement_done['analysis_completed'] and refinement_done['near_reference_consistency_completed']
assert not refinement_done['entire_camera_robot_registration_completed'] and not refinement_done['registration_validated']
assert not refinement_done['controller_changed'] and refinement_done['new_can_queries']==0 and refinement_done['inference_requests']==0
assert near['all_three_detected'] and near_audit['passed'] and refinement_audit['passed']
assert sha(root/'evidence/reference_near_analysis_20261029.json')==near_audit['analyzer_summary_sha256']==refinement_done['near_analysis_sha256']
assert sha(root/'evidence/reference_near_audit_20261029.json')==refinement_done['near_audit_sha256']
assert sha(root/'evidence/registration_refinement_audit_20261029.json')==refinement_done['refinement_audit_sha256']
assert sha(root/'REGISTRATION_REFINEMENT_REVIEW_20261029.md')==refinement_done['report_sha256']
assert near['capture_summary_sha256']==near_audit['capture_summary_sha256']==refinement_done['near_capture_summary_sha256']
assert not near_audit['depth_correction_installed'] and near_audit['board_to_base_unknown']
assert near_audit['physical_uncertainty_bound_m'] is None and not near_audit['camera_to_robot_transform_validated']
assert near['checks'][1]['image_sha256']==sha(root/'evidence/reference_near_corners_20261029.png')
for name,h in near_audit['sources_sha256'].items():assert sha(root/name)==h,name
for name,h in refinement_done['source_sha256'].items():assert sha(root/name)==h,name
assert refinement_done['tests']['new_layout_passed']==3 and refinement_done['tests']['prior_refinement_passed_reused']==10
assert all(not c['adopted'] and c['parameter_limit_reached'] for c in refinement_audit['candidates'])
base_done=read(root/'evidence/step_18_base_reference_policy_readiness_20261029.json')
base_validation=read(root/'evidence/base_reference_validation_20261029.json')
base_owner=read(root/'evidence/base_reference_owner_20261029.json')
direct=read(root/'evidence/direct_policy_preparation_20261029.json')
assert base_done['base_reference_nominal_established'] and base_done['current_view_validation_completed']
assert not base_done['registration_validated'] and not base_done['execution_eligible']
assert base_done['physical_baseplate_measured_mm']==[250,190]
assert not base_done['policy_uses_new_depth_camera_registration'] and not base_done['independent_readonly_capability_evaluation_mandatory']
assert base_done['depth_collision_gate_not_bypassed'] and base_done['old_task_tool_registration_retained']
for name,h in base_done['source_sha256'].items():assert sha(root/name)==h,name
for name,h in base_done['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'BASE_REFERENCE_AND_POLICY_READINESS_20261029.md')==base_done['report_sha256']
assert base_owner['distinct_snapshots']==290 and base_owner['control_frames_transmitted']==0
assert base_owner['final']['motor_status_codes']==[0]*8 and not base_owner['right_arm_read']
assert base_validation['analysis_completed'] and not base_validation['registration_validated']
assert all(not r['heldout_checks_passed'] for r in base_validation['results'])
assert direct['passed'] and not direct['hardware_authorized'] and direct['preparation_sha256']==base_done['direct_preparation_sha256']
# Executed evidence binds its own archived program, not today's repaired one.
for name,h in direct['source_sha256'].items():assert sha(root/'evidence/executed_policy_sources_20261029'/name)==h,name
current=read(root/'evidence/step_19_direct_policy_motion_shortfall_20261029.json')
actual_run=read(root/'evidence/direct_policy_hardware_20261029.json')
motion=read(root/'evidence/direct_policy_motion_analysis_20261029.json')
motion_audit=read(root/'evidence/direct_policy_hardware_audit_failed_20261029.json')
assert current['actual_policy_motor_run_completed'] and not current['hardware_qualification_passed'] and not current['task_grasp_completed']
assert actual_run['passed'] and actual_run['owner']['disabled_confirmed'] and actual_run['owner']['return_completed']
assert not motion_audit['passed'] and not motion['hardware_qualification_passed'] and motion['qualified_same_direction_axes']==[]
assert current['human_observation']=='正常，但是手臂几乎没动' and not current['automatic_retry']
assert actual_run['pipeline']['responses']==current['real_policy_responses']==24 and actual_run['actual_can_frames']==3184
assert motion['effective_arm_policy_ticks']==35 and motion['suppressed_for_forward_source_age']==38
assert sha(root/'analyze_direct_policy_motion_20261029.py')==current['analyzer_sha256']==motion['source_sha256']
for name,h in current['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'DIRECT_POLICY_RESULT_20261029.md')==current['report_sha256']
assert sha(root/'DIRECT_POLICY_EXECUTION_REVIEW_20261029.md')==current['execution_review_sha256']
fix=read(root/'evidence/step_20_continuous_execution_fix_20261029.json')
assert fix['software_repair_completed'] and fix['offline_validation_passed']
assert not fix['real_hardware_following_verified'] and not fix['new_hardware_authorization']
assert fix['control_frames_transmitted']==fix['new_inference_requests']==0
assert fix['effective_policy_ticks_before_after']==[35,84]
for name,h in fix['source_sha256'].items():
    snapshot=root/'evidence/continuous_fix_20261029/sources'/name
    if not snapshot.is_file():snapshot=root/'evidence/continuous_fix_20261029'/name
    assert sha(snapshot)==h,name
for name,h in fix['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'CONTINUOUS_EXECUTION_FIX_20261029.md')==fix['report_sha256']
newprep=read(root/'evidence/continuous_fix_20261029/preparation.json')
assert not newprep['hardware_authorized'] and 'continuous_support' in newprep['scope']
assert newprep['scope']['command_budget_nm']==direct['scope']['command_budget_nm']
assert newprep['scope']['feedback_stop_nm']==direct['scope']['feedback_stop_nm']
for name,h in newprep['source_sha256'].items():
    # Step20/21 evidence names its archived program. Step22 intentionally
    # changes only native_can.py; validate today's program separately below.
    assert h==sha(root/'evidence/continuous_fix_20261029/sources'/name),name
assert read(root/'evidence/continuous_fix_20261029/lifecycle.json')['passed']
assert read(root/'evidence/continuous_fix_20261029/replay_audit.json')['passed']
startup=read(root/'evidence/step_22_startup_feedback_epoch_20261029.json')
assert startup['software_repair_completed'] and startup['offline_validation_passed']
assert not startup['physical_following_verified'] and not startup['new_hardware_authorization']
assert startup['can_opened']==startup['camera_opened']==False and startup['new_inference_requests']==0
assert startup['tests_passed']==22 and startup['changed_production_files']==['native_can.py']
for name,h in startup['source_sha256'].items():
    snapshot=root/'evidence/startup_epoch_fix_20261029/sources'/name
    if not snapshot.is_file():snapshot=root/name
    assert sha(snapshot)==h,name
for name,h in startup['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'STARTUP_FEEDBACK_EPOCH_FIX_20261029.md')==startup['report_sha256']
latest=read(root/'evidence/startup_epoch_fix_20261029/preparation.json')
assert latest['hardware_authorized']==False
for name,h in latest['source_sha256'].items():
    assert h==sha(root/'evidence/startup_epoch_fix_20261029/sources'/name),name
assert [n for n,h in latest['source_sha256'].items() if h!=newprep['source_sha256'][n]]==['native_can.py']
assert latest['scope']['command_budget_nm']==newprep['scope']['command_budget_nm']
assert latest['scope']['feedback_stop_nm']==newprep['scope']['feedback_stop_nm']
trial=read(root/'evidence/step_23_startup_epoch_hardware_20261029.json')
trial_run=read(root/'evidence/startup_epoch_hardware_20261029/hardware.json')
trial_analysis=read(root/'evidence/startup_epoch_hardware_20261029/analysis.json')
assert trial['startup_epoch_hardware_check_passed'] and not trial['hardware_qualification_passed']
assert trial['all_eight_disabled'] and trial['returned'] and trial['human_observation']=='几乎没动'
assert not trial_run['passed'] and trial_run['software_and_return_passed'] and not trial_run['owner']['fault']
assert trial_run['owner']['return_completed'] and trial_run['owner']['disabled_confirmed']
assert trial_analysis['evidence_consistency_passed'] and not trial_analysis['motion_effectiveness']['passed']
assert trial_analysis['effective_policy_ticks']==19 and trial_run['actual_can_frames']==3136
for name,h in trial['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'analyze_startup_epoch_hardware_20261029.py')==trial['analyzer_sha256']==trial_analysis['source_sha256']
assert sha(root/'STARTUP_EPOCH_HARDWARE_RESULT_20261029.md')==trial['report_sha256']
assert sha(root/'STARTUP_EPOCH_HARDWARE_REVIEW_20261029.md')==trial['review_sha256']
executed=read(root/'evidence/startup_epoch_hardware_20261029/preparation.json')
assert executed['source_sha256']==latest['source_sha256']
for name,h in executed['source_sha256'].items():assert sha(root/'evidence/startup_epoch_hardware_20261029/sources'/name)==h,name
supply=read(root/'evidence/step_24_supply_scale_20261029.json')
assert supply['software_changes_completed'] and supply['offline_validation_passed']
assert not supply['physical_following_verified'] and not supply['new_hardware_authorization']
assert supply['tests_passed']==44 and supply['can_opened']==supply['camera_opened']==False and supply['new_inference_requests']==0
for name,h in supply['source_sha256'].items():
    snapshot=root/'evidence/supply_scale_20261029/sources'/name
    if not snapshot.is_file():snapshot=root/name
    assert sha(snapshot)==h,name
for name,h in supply['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'SUPPLY_SCALE_FIX_20261029.md')==supply['report_sha256']
current_prep=read(root/'evidence/supply_scale_20261029/preparation.json')
assert not current_prep['hardware_authorized'] and current_prep['scope']['continuous_support']['mode']=='quiet_joint_continuous_reference_bootstrap_v2'
for name,h in current_prep['source_sha256'].items():assert h==sha(root/'evidence/supply_scale_20261029/sources'/name),name
assert sorted(n for n,h in current_prep['source_sha256'].items() if h!=executed['source_sha256'][n])==supply['changed_production_files']
assert current_prep['scope']['command_budget_nm']==executed['scope']['command_budget_nm']
assert current_prep['scope']['feedback_stop_nm']==executed['scope']['feedback_stop_nm']
assert read(root/'evidence/supply_scale_20261029/baseline_replay.json')['baseline_payload_mismatches']==0
assert read(root/'evidence/supply_scale_20261029/fake_lifecycle.json')['passed']
assert read(root/'evidence/supply_scale_20261029/hold_replay.json')['reference_differences']==0
# A later numerical pass must not rewrite earlier failures or imply visible
# task motion. Preserve the exact human answer separately from raw audit flags.
actual=read(root/'evidence/step_25_supply_scale_hardware_20261029.json')
bundle=root/'evidence/supply_scale_hardware_20261029'
run25=read(bundle/'hardware.json');audit25=read(bundle/'audit.json')
analysis25=read(bundle/'analysis.json');prep25=read(bundle/'preparation.json')
operator25=read(bundle/'operator_observation.json');consumed25=read(bundle/'consumed.json')
assert actual['hardware_execution_count']==1 and actual['authorization_consumed'] and not actual['automatic_retry']
assert actual['numerical_bounded_qualification_passed'] and actual['independent_audit_passed']
assert not actual['hardware_qualification_passed'] and not actual['task_visible_motion_completed'] and not actual['task_grasp_completed']
assert actual['human_observation']==operator25['answer']=='动作太小了，看不到'
assert not operator25['visible_motion_confirmed'] and operator25['normal_direction_stop_and_no_abnormality_confirmed'] is None
assert run25['passed'] and run25['owner']['return_completed'] and run25['owner']['disabled_confirmed']
assert audit25['passed'] and audit25['physical_qualification_pending_operator']
assert audit25['measured_policy_reference_same_direction_axes']==actual['qualified_same_direction_axes']==[5]
assert run25['actual_can_frames']==audit25['independent_decoded_packets']==actual['new_mit_frames']==3328
assert audit25['observations']==audit25['requests']==audit25['responses']==24
assert audit25['consumed_rows']==actual['effective_policy_ticks']==91 and audit25['rows_accounted']==240
assert analysis25['maximum_arm_tracking_deg']<0.25 and analysis25['effective_ticks_before_after']==[19,91]
assert analysis25['qualified_local_hold_ticks']==21 and analysis25['local_hold_learning_updates_by_axis']==[0]*8
assert not analysis25['analysis_can_opened'] and not analysis25['analysis_camera_opened'] and analysis25['hardware_io_attempts']==[]
assert sha(bundle/'hardware.json')==audit25['run_summary_sha256']==consumed25['run_summary_sha256']
assert sha(bundle/'authorization.json')==consumed25['authorization_sha256']
assert sha(root/'evidence/task_entry_before_20261029/audit_active_runtime.py')==audit25['auditor_sha256']
assert sha(root/'summarize_supply_scale_hardware_20261029.py')==actual['analyzer_sha256']==analysis25['source_sha256']
assert prep25['source_sha256']==current_prep['source_sha256'] and len(prep25['source_sha256'])==31
for name,h in prep25['source_sha256'].items():assert h==sha(bundle/'sources'/name),name
assert prep25['scope']['command_budget_nm']==current_prep['scope']['command_budget_nm']
assert prep25['scope']['feedback_stop_nm']==current_prep['scope']['feedback_stop_nm']
for name,h in read(bundle/'manifest.json').items():assert sha(bundle/name)==h,name
for name,h in actual['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'SUPPLY_SCALE_HARDWARE_RESULT_20261029.md')==actual['report_sha256']
assert sha(root/'SUPPLY_SCALE_HARDWARE_REVIEW_20261029.md')==actual['review_sha256']
# Task-scale planning preserves a rejected route as rejected, rather than
# promoting successful kinematics/unit tests into physical scene clearance.
task=read(root/'evidence/step_26_task_scale_20261029.json')
task_bundle=root/'evidence/task_scale_20261029'
task_plan=read(task_bundle/'plan.json');task_audit=read(task_bundle/'audit.json')
assert task['planning_completed'] and task['independent_audit_passed'] and task['new_tests_passed']==6
assert not task['task_scale_route_qualified'] and not task['physical_scene_validated']
assert not task['native_task_contract_integrated'] and not task['actual_task_motion_executed']
assert task['new_control_frames']==task['new_CAN_queries']==task['new_inference_requests']==task['new_camera_frames']==0
assert not task['existing_31_runtime_sources_changed'] and not task['old_component_tests_repeated']
assert task_plan['selected_offline_candidate'] is None and task_audit['updated_scene_rejections_preserved']
assert task_audit['passed'] and task_audit['checked_windows']==1624 and len(task_plan['candidates'])==4
assert all(not c['all_windows_model_passed'] and c['native_loader_rejected'] for c in task_plan['candidates'])
assert task_plan['exploratory_scene_update']['latest_platform_height_m']==.165
assert not task_plan['exploratory_scene_update']['physical_scene_validated']
assert sha(task_bundle/'plan.json')==task_audit['plan_summary_sha256']
for name,h in task['source_sha256'].items():assert sha(root/name)==h==sha(task_bundle/'sources'/name),name
for name,h in task['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'evidence/task_scale_stage1_sources_20261029/task_scale_planner_20261029.py')==task['historical_stage1_planner_sha256']
assert sha(root/'TASK_SCALE_REVIEW_20261029.md')==task['report_sha256']
# The new task entry uses one current program, while all historical evidence
# above continues to identify its archived program and original outcome.
entry=read(root/'evidence/step_27_task_entry_20261029.json')
entry_bundle=root/'evidence/task_entry_20261029'
entry_prep=read(entry_bundle/'preparation.json');entry_verify=read(entry_bundle/'verification.json')
entry_metrics=read(entry_bundle/'metrics.json')
assert entry['software_integration_completed'] and entry['task_configuration_runtime_connected']
assert entry['normal_fake_task_passed'] and entry['input_fault_return_passed'] and entry_verify['passed']
assert entry['new_unit_tests_passed']==10 and entry['affected_timing_cases_passed']==6
assert not entry['real_robot_task_executed'] and not entry['hardware_authorization_generated']
assert entry['new_real_CAN_frames']==entry['new_real_camera_frames']==entry['new_real_inference_requests']==0
assert entry_metrics['normal_sdk_packets']==6168 and entry_metrics['fault_sdk_packets']==2480
assert entry_metrics['normal_rows_consumed']==168 and entry_metrics['normal_responses']==39
assert entry_metrics['actual_packet_gap_ms']['maximum']<=100. and entry_metrics['actual_all_pairs_slew_excess_rad']==0.
assert max(entry_metrics['normal_policy_range_deg'][i] for i in (0,2,3,4,5,6))>2.
assert entry_metrics['maximum_arm_tracking_deg']<.25 and abs(entry_metrics['normal_policy_range_deg'][7])<1e-8
assert entry_prep['execution_kind']=='task' and entry_prep['contract']['maximum_policy_s']==9.
assert entry_prep['scope']['schema']=='pi05_robot_task_scope_v1' and not entry_prep['hardware_authorized']
assert len(entry_prep['source_sha256'])==32
assert set(entry_prep['source_sha256'])==set(prep25['source_sha256'])|{'task_configuration.py'}
for name,h in entry_prep['source_sha256'].items():assert h==sha(entry_bundle/'sources'/name),name
for name,h in entry['verification_source_sha256'].items():assert sha(root/name)==h==sha(entry_bundle/'verification_sources'/name),name
for name,h in entry['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
assert sha(root/'TASK_ENTRY_RESULT_20261029.md')==entry['report_sha256']
assert sha(root/'task_bottle.json')==entry['task_configuration_sha256']
# Step28 adds scene data to the current task program. Step27 remains a
# historical software/fake-device result tied to its own32 source snapshots.
bottle=read(root/'evidence/step_28_bottle_scene_20261029.json')
bottle_bundle=root/'evidence/bottle_scene_20261029/binding'
bottle_prep=read(bottle_bundle/'preparation.json');bottle_audit=read(bottle_bundle/'audit.json')
bottle_scene=read(bottle_bundle/'scene_context.json')
bottle_policy=read(bottle_bundle/'policy_input.json')
assert bottle['current_bottle_view_connected'] and bottle['task_scene_runtime_connected']
assert bottle['preparation_passed'] and bottle['new_unit_tests_passed']==3
assert not bottle['old_component_tests_repeated'] and not bottle['new_hardware_authorization']
assert bottle['new_motor_control_frames']==bottle_policy['control_frames_transmitted']==0
assert bottle['real_policy_requests']==bottle_policy['camera_pipeline']['responses']==3
assert bottle['real_policy_action_rows']==30 and bottle['total_real_model_requests']==7
assert not bottle['actual_bottle_approach_executed'] and not bottle_prep['hardware_authorized']
assert bottle_policy['query_owner']['final']['motor_status_codes']==[0]*8
assert bottle['original_policy_state_mapping_retained'] and not bottle['policy_target_xyz_supplied']
assert not bottle['camera_robot_registration_validated']
assert bottle_audit['passed'] and bottle_audit['current_start_model_review']['passed']
assert bottle_audit['hardware_io_attempts']==[]
assert abs(bottle['tcp_below_platform_m']-(.165-bottle['tcp_height_above_metal_table_m']))<1e-12
assert bottle_prep['source_sha256']==bottle['runtime_source_sha256']
assert len(bottle_prep['source_sha256'])==33
assert set(bottle_prep['source_sha256'])==set(entry_prep['source_sha256'])|{'task_scene_input.py'}
assert {n for n,h in entry_prep['source_sha256'].items() if h!=bottle_prep['source_sha256'][n]}=={'active_runtime.py','main.py'}
for name,h in bottle_prep['source_sha256'].items():assert sha(root/name)==h==sha(bottle_bundle/'sources'/name),name
for name,h in bottle['helper_source_sha256'].items():assert sha(root/name)==h,name
for name,h in bottle['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
for name,h in read(bottle_bundle/'manifest.json').items():assert sha(bottle_bundle/name)==h,name
for name,h in read(root/'evidence/bottle_scene_20261029/inputs/manifest.json').items():assert sha(root/'evidence/bottle_scene_20261029/inputs'/name)==h,name
assert sha(root/'BOTTLE_SCENE_INPUT_RESULT_20261029.md')==bottle['report_sha256']
assert bottle_prep['preparation_sha256']==bottle_audit['preparation_sha256']==bottle['preparation_sha256']
assert bottle_scene['scene_sha256']==bottle['task_scene_sha256']
assert sha(bottle_bundle/'scene_context.json')==bottle_prep['external_source_sha256'][bottle_prep['task_scene_context']]
# The direct60s attempt is recorded as a failed task attempt, despite its
# real inference and well-tracked joint motion. Preserve the operator result.
direct_task=read(root/'evidence/step_29_direct_bottle_task_20261029.json')
dt=root/'evidence/direct_bottle_task_20261029';recorded=dt/'recorded'
dt_run=read(recorded/'hardware.json');dt_analysis=read(recorded/'analysis.json')
dt_prep=read(recorded/'preparation.json');dt_human=read(dt/'operator_observation.json')
assert direct_task['hardware_execution_count']==1 and direct_task['authorization_consumed']
assert not direct_task['automatic_retry'] and not direct_task['task_approach_completed']
assert not direct_task['hardware_qualification_passed'] and not dt_run['passed']
assert direct_task['all_eight_disabled'] and dt_run['owner']['disabled_confirmed']
assert not direct_task['returned'] and not dt_run['owner']['return_completed']
assert direct_task['human_observation']==dt_human['answer']=='没看到，原地颤抖'
assert dt_human['stopped_confirmed_by_operator'] and dt_human['shaking_only_during_execution']
assert dt_run['actual_can_frames']==dt_analysis['byte_decoded_packets']==direct_task['new_mit_packets']==8720
assert dt_analysis['record_checks_passed'] and dt_analysis['decoded_nominal_error_nm']==0.
assert dt_analysis['real_policy_responses']==direct_task['real_policy_responses']==232
assert dt_analysis['consumed_buffer_rows']==917 and dt_analysis['effective_arm_ticks']==916
assert dt_analysis['offered_rows_without_encoded_policy_dispatch']==1
assert dt_analysis['rejected_bound_keys']==['table_height_m']
assert dt_analysis['rejected_model_lower_bounds_m']['table_height_m']<.036
assert dt_analysis['original_error']==dt_run['error']
assert dt_analysis['maximum_arm_tracking_deg']<.25
assert dt_analysis['effective_native_negative_X_fraction']>.9 and dt_analysis['effective_native_negative_Z_fraction']>.8
assert dt_analysis['nominal_FK_TCP_delta_mm'][0]<-30.
assert dt_analysis['hardware_io_attempts']==[] and dt_analysis['new_CAN_frames']==dt_analysis['new_inference_requests']==0
assert not direct_task['fixed_work_pose_is_mandatory'] and not direct_task['production_controller_changed']
assert dt_prep['source_sha256']==bottle_prep['source_sha256']
assert dt_prep['contract']['maximum_policy_s']==60. and dt_prep['contract']['intent_mode']=='hold_current'
for name,h in direct_task['evidence_sha256'].items():assert sha(root/'evidence'/name)==h,name
for name,h in read(recorded/'manifest.json').items():assert sha(recorded/name)==h,name
assert sha(root/'analyze_direct_bottle_task_20261029.py')==direct_task['analyzer_sha256']==dt_analysis['source_sha256']
assert sha(root/'DIRECT_BOTTLE_TASK_RESULT_20261029.md')==direct_task['report_sha256']
assert sha(root/'DIRECT_BOTTLE_TASK_REVIEW_20261029.md')==direct_task['review_sha256']
assert sha(recorded/'hardware.json')==read(dt/'authorization_consumed.json')['run_summary_sha256']
print(json.dumps(dict(passed=True, checked_documents=len(files), existing_local_links=len(links),
                     evidence_identities_matched=True, pixel_export_hashes=12,
                     visual_only_policy_verified=True, depth_stage_boundaries_verified=True,
                     registration_established_but_not_released_verified=True,
                     near_reference_only_not_robot_registration_verified=True,
                     base_reference_failed_precision_not_a_policy_input_gate=True,
                     stage18_preparation_preserved=True,
                     current_run_actual_but_effective_motion_NOT_qualified_verified=True,
                     step20_software_repair_evidence_verified=True,step20_physical_following_still_unverified=True,
                     step22_disabled_epoch_fix_verified=True,step22_no_hardware_authorization=True,
                     step23_startup_hardware_passed_but_motion_shortfall_preserved=True,
                     step24_supply_scale_software_only_verified=True,
                     step25_numerical_and_independent_pass_verified=True,
                     step25_human_motion_not_visible_preserved=True,
                     step25_actual_mit_packets=3328,step25_automatic_retry=False,
                     step26_offline_task_scale_planning_verified=True,
                     step26_route_rejections_and_native_integration_pending_preserved=True,
                     step26_new_control_frames=0,
                     step27_task_entry_and_fake_fault_return_verified=True,
                     step28_current_bottle_input_and_scene_verified=True,
                     step28_real_model_requests=7,step28_new_motor_control_frames=0,
                     current_runtime_sources=33,step27_new_real_CAN_frames=0,
                     step29_direct_task_failure_and_human_shaking_preserved=True,
                     step29_actual_mit_packets=8720,step29_disabled=True,step29_returned=False,
                     historical_step19_actual_mit_packets=3184,step23_actual_mit_packets=3136,
                     verification_control_frames=0), ensure_ascii=False))
