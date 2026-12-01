"""Three fresh current-target policy responses, query-only and no actuation.

Generation0 remains generation0. Direction statistics concern native targets,
not commands or measured task progress. No obstacle model is changed here.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
import json
import argparse
from pathlib import Path
import numpy as np
from native_camera_shadow import native_camera_shadow
from observations import read_published, sha256
from analyze_p2_task_progress_20261028 import write_rgb_png


def stats(values):
    a = np.asarray(values, float)
    return dict(minimum=float(a.min()), median=float(np.median(a)), mean=float(a.mean()), maximum=float(a.max()))


def main(visual_only=False, view_adjusted=False):
    root = Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
    if view_adjusted and not visual_only:
        raise ValueError('Adjusted-view diagnosis must retain the visual-only task')
    run_name = ('p2b_visual_only_policy_20261028_v2_view' if view_adjusted else
                'p2b_visual_only_policy_20261028_v1' if visual_only else 'p2b_current_target_policy_20261028_v1')
    output = root / 'runs' / run_name
    context_file = root / 'runs/p2b_target_capture_20261028_v1/target_context.json'
    context = json.loads(context_file.read_text())
    if visual_only:
        from active_runtime import PROMPT
        prompt = PROMPT
    else:
        assert context['support'] == 'wooden platform' and context['forward_distance_m_approx'] == .15
        prompt = context['prompt']
    result = native_camera_shadow(
        manifest=root / 'baseline_manifest.json',
        geometry=root.parent / 'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/geometry/geometry.urdf',
        prompt=prompt, endpoint='ws://127.0.0.1:18901', output=output,
        duration_s=6., max_requests=3, diagnostic_max_age_ns=600_000_000,
        capture_only=False)
    diagnosis = dict(passed=False, stage='P2b new-target direction diagnostic only',
        hardware_control=False, execution_eligible=False, control_frames_transmitted=0,
        actions_executed=0, generation_promoted=False, right_arm_read=False,
        current_target_context_sha256=sha256(context_file), input_summary_sha256=sha256(output / 'summary.json'),
        prompt=prompt, visual_only_task_prompt=visual_only,
        operator_target_coordinates_used_by_policy=not visual_only,
        given_point_dot_product_used_for_task_success=False,
        operator_view_adjustment_confirmed=view_adjusted,
        new_scene_collision_qualified=False,
        operator_geometry_update=dict(support_height_m_approx=.165, near_edge_forward_m_approx=.20,
            source='16.5cm，大概20cm', bottle_forward_m_approx=.15,
            old_support_height_12p5cm_superseded=True,
            old_near_edge_21p5cm_superseded=True,
            bottle_and_edge_reference_consistency_unresolved=True,
            metadata_only_not_a_policy_TCP_target=True),
        policy_is_not_assumed_to_grasp_zero_shot=True,
        source_hashes={}, observations=[], response_diagnostics=[], images=[], error=None)
    try:
        if not result['passed']:
            raise RuntimeError('Read-only pipeline failed: ' + str(result.get('error')) + str(result.get('camera_pipeline')))
        assert result['control_frames_transmitted'] == 0
        assert result['query_owner']['final']['motor_status_codes'] == [0] * 8
        events = [json.loads(line) for line in (output / 'pipeline/buffer/ingress_trace.jsonl').read_text().splitlines()]
        # The stream's established trace schema includes worker receipts. Do
        # not guess filenames, promote timestamps or manufacture active data.
        receipts = [e for e in events if e.get('kind') == 'response_received']
        if len(receipts) != 3:
            raise ValueError('Expected three original protocol receipts')
        for response in receipts:
            r = response['receipt']
            assert r['generation'] == 0 and r['session'] == result['session']
            assert r['model_metadata']['checkpoint'] == '/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999'
            assert r['model_metadata']['num_steps'] == 10
        observations = sorted((output / 'pipeline/observations').glob('observation_*.json'),
                              key=lambda p: int(p.stem.split('_')[-1]))
        for path in observations:
            ob = read_published(path)
            assert ob.generation == 0
            diagnosis['source_hashes'][str(path)] = sha256(path)
            diagnosis['source_hashes'][str(ob.input_path)] = ob.payload_sha256
            diagnosis['observations'].append(ob.identity())
        action_paths = sorted((output / 'pipeline/buffer').glob('actions_*.npy'), key=lambda p: int(p.stem.split('_')[-1]))
        if len(action_paths) != 3:
            raise ValueError('Expected three independently saved complete action chunks; inspect existing pipeline outputs')
        actions = []
        for path in action_paths:
            a = np.load(path, allow_pickle=False)
            assert a.shape == (10, 7) and np.isfinite(a).all()
            seq = int(path.stem.split('_')[-1]); actions.append(a)
            response = next(e for e in receipts if e['receipt']['sequence'] == seq)
            assert sha256(path) == response['actions_sha256']
            np.testing.assert_array_equal(a, response['original_actions'])
            diagnosis['source_hashes'][str(path)] = sha256(path)
            diagnosis['response_diagnostics'].append(dict(sequence=seq,
                translation_x_mm=stats(np.clip(a[:, 0], -1, 1) * 50),
                translation_y_mm=stats(np.clip(a[:, 1], -1, 1) * 50),
                translation_z_mm=stats(np.clip(a[:, 2], -1, 1) * 50),
                x_forward_rows=int(np.sum(a[:, 0] > 0)), x_backward_rows=int(np.sum(a[:, 0] < 0)),
                gripper_open_rows=int(np.sum(a[:, 6] < -1e-6)), gripper_close_rows=int(np.sum(a[:, 6] > 1e-6)),
                first_original_action=a[0].tolist()))
        actions = np.vstack(actions)
        for seq in (diagnosis['response_diagnostics'][0]['sequence'], diagnosis['response_diagnostics'][-1]['sequence']):
            path = output / 'pipeline/observations' / f'observation_{seq}.json'
            ob = read_published(path)
            with np.load(ob.input_path, allow_pickle=False) as z:
                for view in ('main_rgb', 'wrist_rgb'):
                    dest = output / f'policy_target_{view}_{seq}.png'
                    write_rgb_png(dest, z[view])
                    diagnosis['images'].append(dict(file=dest.name, sha256=sha256(dest), sequence=seq,
                                                   original_npz_sha256=ob.payload_sha256))
        diagnosis.update(passed=True, response_count=3, original_action_rows=30,
            original_receipts=[e['receipt'] for e in receipts],
            x_forward_rows=int(np.sum(actions[:, 0] > 0)), x_backward_rows=int(np.sum(actions[:, 0] < 0)),
            translation_x_mm=stats(np.clip(actions[:, 0], -1, 1) * 50),
            translation_y_mm=stats(np.clip(actions[:, 1], -1, 1) * 50),
            translation_z_mm=stats(np.clip(actions[:, 2], -1, 1) * 50),
            gripper_open_rows=int(np.sum(actions[:, 6] < -1e-6)), gripper_close_rows=int(np.sum(actions[:, 6] > 1e-6)),
            kernel_disabled_feedback_samples=result['query_owner']['distinct_snapshots'],
            frame_audit=result['query_owner']['frame_audit'], final_disabled=result['query_owner']['final'],
            raw_pipeline=result['camera_pipeline'],
            limitation=('Action-axis statistics are descriptive only; no hand-entered point defines direction success, recognition or grasp. No explicit object pose/bounding box is returned by this seven-action policy.' if visual_only else
                        'Horizontal +X is compared with the operator-reported forward target only; no 3D bottle localization or current collision certification is claimed.'))
    except Exception as exc:
        diagnosis['error'] = repr(exc)
    with (output / 'target_diagnosis.json').open('x', encoding='utf-8') as f:
        json.dump(diagnosis, f, ensure_ascii=False, indent=2)
    print(json.dumps({k: v for k, v in diagnosis.items() if k not in ('source_hashes', 'observations', 'raw_pipeline')}, ensure_ascii=False))
    return 0 if diagnosis['passed'] else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--visual-only', action='store_true', help='Only identify the bottle by appearance; no supplied position in prompt')
    parser.add_argument('--view-adjusted', action='store_true', help='New scene after the human confirmed camera view adjustment; preserve earlier run')
    args = parser.parse_args()
    raise SystemExit(main(visual_only=args.visual_only, view_adjusted=args.view_adjusted))
