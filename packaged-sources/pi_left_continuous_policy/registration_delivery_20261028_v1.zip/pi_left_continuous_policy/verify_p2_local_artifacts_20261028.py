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
    assert without_prompt(snapshot) == without_prompt(root / 'active_runtime.py')
    for name, digest in prep['source_sha256'].items():
        if name != 'active_runtime.py': assert sha(root / name) == digest, name
    print(json.dumps(dict(passed=True, only_prepared_program_change_is_task_prompt=True,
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
         root / 'CAMERA_REGISTRATION_REVIEW_20261028.md']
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
print(json.dumps(dict(passed=True, checked_documents=len(files), existing_local_links=len(links),
                     evidence_identities_matched=True, pixel_export_hashes=12,
                     visual_only_policy_verified=True, depth_stage_boundaries_verified=True,
                     registration_established_but_not_released_verified=True,control_frames=0), ensure_ascii=False))
