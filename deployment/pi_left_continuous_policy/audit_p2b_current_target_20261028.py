"""Audit already closed new-target diagnostic; files only, no new inference."""
import json
import argparse
from pathlib import Path
import numpy as np
from audit_live_shadow import audit_live_shadow
from audit_p2_task_progress_20261028 import decode_exported_png
from encode_only import forbid_hardware_io
from observations import sha256


def main(visual_only=False, view_adjusted=False):
    root = Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
    if view_adjusted and not visual_only: raise ValueError('Adjusted view requires visual-only task')
    run = root / ('runs/p2b_visual_only_policy_20261028_v2_view' if view_adjusted else 'runs/p2b_visual_only_policy_20261028_v1' if visual_only else 'runs/p2b_current_target_policy_20261028_v1')
    out = root / ('runs/p2b_visual_only_audit_20261028_v2_view' if view_adjusted else 'runs/p2b_visual_only_audit_20261028_v1' if visual_only else 'runs/p2b_current_target_audit_20261028_v1')
    with forbid_hardware_io() as attempts:
        base = audit_live_shadow(run, out)
        d = json.loads((run / 'target_diagnosis.json').read_text())
        assert base['passed'] and d['passed'] and base['control_frames'] == 0
        for filename, digest in d['source_hashes'].items(): assert sha256(filename) == digest
        assert sha256(run / 'summary.json') == d['input_summary_sha256']
        actions = []
        for item in d['response_diagnostics']:
            a = np.load(run / f"pipeline/buffer/actions_{item['sequence']}.npy", allow_pickle=False)
            actions.append(a)
            assert int(np.sum(a[:, 0] > 0)) == item['x_forward_rows']
            assert int(np.sum(a[:, 6] > 1e-6)) == item['gripper_close_rows']
        a = np.vstack(actions)
        assert a.shape == (30, 7) and int(np.sum(a[:, 0] > 0)) == d['x_forward_rows']
        assert int(np.sum(a[:, 0] < 0)) == d['x_backward_rows']
        assert int(np.sum(a[:, 6] < -1e-6)) == d['gripper_open_rows']
        assert int(np.sum(a[:, 6] > 1e-6)) == d['gripper_close_rows']
        if visual_only:
            # Audit the recorded task version, not today's changing default.
            # Both explicitly reviewed descriptions contain no target location.
            assert d['prompt'] in ('Grasp the upright empty red-cap water bottle.',
                'Grasp the upright empty water bottle with the red cap and red body label.')
            assert d['visual_only_task_prompt'] and not d['operator_target_coordinates_used_by_policy']
            assert not d['given_point_dot_product_used_for_task_success']
            for path in (run / 'pipeline/observations').glob('observation_*.json'):
                assert json.loads(path.read_text())['prompt'] == d['prompt']
        assert all(r['generation'] == 0 for r in d['original_receipts'])
        for frame in d['images']:
            path = run / frame['file']; assert sha256(path) == frame['sha256']
            npz = run / f"pipeline/observations/request_{frame['sequence']}.npz"
            assert sha256(npz) == frame['original_npz_sha256']
            with np.load(npz, allow_pickle=False) as z:
                view = 'main_rgb' if '_main_' in path.name else 'wrist_rgb'
                np.testing.assert_array_equal(decode_exported_png(path), z[view])
        report = dict(passed=True, scope='P2b current visible target, query-only source and policy direction audit',
            base_audit_sha256=sha256(out / 'summary.json'), diagnosis_sha256=sha256(run / 'target_diagnosis.json'),
            real_responses=3, complete_native_rows=30, shadow_consumed_rows=base['consumed_rows'],
            rows_accounted=30, discarded_rows=base['discarded_rows'],
            original_generation_preserved=0, kernel_disabled_feedback_samples=base['owner_journal']['records'],
            x_forward_rows=d['x_forward_rows'], x_backward_rows=d['x_backward_rows'],
            gripper_open_rows=d['gripper_open_rows'], gripper_close_rows=d['gripper_close_rows'],
            visual_only_task_prompt=visual_only, operator_target_coordinates_used_by_policy=not visual_only,
            given_point_dot_product_used_for_task_success=False,
            source_payloads_and_timestamps_verified=True, exported_images_pixel_exact=4,
            hardware_control=False, control_frames=0, actions_executed=0,
            hardware_io_attempts=attempts, physical_motion_qualification=False,
            current_scene_collision_qualification=False,
            operator_geometry=d['operator_geometry_update'], auditor_sha256=sha256(__file__),
            inference_RTT_ms=base['timing_statistics']['roundtrip_ms'],
            source_to_response_ms=base['timing_statistics']['source_age_at_response_ms'])
        with (out / 'target_audit.json').open('x', encoding='utf-8') as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
    print(json.dumps(report, ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--visual-only', action='store_true')
    parser.add_argument('--view-adjusted', action='store_true')
    args = parser.parse_args(); main(visual_only=args.visual_only, view_adjusted=args.view_adjusted)
