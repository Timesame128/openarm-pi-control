"""Seal local evidence references, not a calibration or hardware entry point."""
import hashlib,json
from pathlib import Path

root=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text(encoding='utf-8'))
near=read(root/'evidence/reference_near_analysis_20261029.json')
audit=read(root/'evidence/reference_near_audit_20261029.json')
assert near['all_three_detected'] and audit['passed']
sources=('prepare_registration_refinement.py','analyze_refinement_baseline.py','registration_refinement.py',
    'fit_registration_refinement.py','augment_registration_metric_anchors.py','validate_registration_refinement.py',
    'test_registration_refinement.py','inspect_reference_marker_20261029.py','chessboard_cell_reference.py',
    'charuco_reference_detection.py','inspect_chessboard_depth_reference_20261029.py',
    'test_charuco_reference_detection.py','audit_near_reference_20261029.py','audit_registration_refinement_20261029.py')
result=dict(step=17,date_beijing='2026-10-29',scope='P2b.3c.3 refinement diagnosis and near-board reference',
    analysis_completed=True,near_reference_consistency_completed=True,entire_camera_robot_registration_completed=False,
    registration_validated=False,execution_eligible=False,physical_uncertainty_bound_m=None,
    near_analysis_sha256=sha(root/'evidence/reference_near_analysis_20261029.json'),
    near_audit_sha256=sha(root/'evidence/reference_near_audit_20261029.json'),
    refinement_audit_sha256=sha(root/'evidence/registration_refinement_audit_20261029.json'),
    near_capture_summary_sha256=near['capture_summary_sha256'],
    report_sha256=sha(root/'REGISTRATION_REFINEMENT_REVIEW_20261029.md'),
    source_sha256={n:sha(root/n) for n in sources},
    tests=dict(new_layout_passed=3,prior_refinement_passed_reused=10,prior_registration_passed_reused=29,
               new_layout_log_sha256=sha(root/'evidence/reference_layout_tests_20261029.log')),
    hardware_control=False,new_can_queries=0,right_arm_read=False,right_arm_commanded=False,controller_changed=False,
    inference_requests=0,depth_correction_installed=False,old_camera_robot_transform_installed=False,
    next_step='P2b.3c.4 known base-fixed reference and current-view registration; prepare mounting geometry before capture',
    do_not_repeat=['near hand-held capture','167mm measurement','same rejected rigid candidates','motor/gripper/J2 acceptance'],
    requires_pi_now=False,board_to_base_relation_unknown=True,old_robot_registration_view_not_current=True)
target=root/'evidence/step_17_registration_refinement_20261029.json'
with target.open('x',encoding='utf-8') as f:json.dump(result,f,ensure_ascii=False,indent=2)
print(json.dumps(dict(passed=True,record=str(target),source_files=len(sources),registration_validated=False)))
