"""One bounded new-scene capture; query-only CAN, zero model requests/motion.

This is a new task input, not a repeat of motor/component qualification. The
latest human correction supersedes the intermediate 'not on platform' answer.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
import json
from pathlib import Path
from native_camera_shadow import native_camera_shadow
from observations import read_published, sha256
from analyze_p2_task_progress_20261028 import write_rgb_png
import numpy as np


def main():
    root = Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
    output = root / 'runs/p2b_target_capture_20261028_v1'
    prompt = 'Grasp the upright empty red-cap water bottle on the wooden platform approximately 15 cm in front of the current gripper.'
    result = native_camera_shadow(
        manifest=root / 'baseline_manifest.json',
        geometry=root.parent / 'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/geometry/geometry.urdf',
        prompt=prompt, endpoint='ws://127.0.0.1:18901', output=output,
        duration_s=3., max_requests=1, diagnostic_max_age_ns=600_000_000,
        capture_only=True)
    context = dict(schema='pi05_p2b_latest_operator_target_context_v1',
        latest_operator_statement='更新一下，瓶在木台上',
        retained_operator_statement='在夹爪前方15cm处，能被主相机看到',
        identity='same upright empty red-cap bottle', bottle_height_m_approx=.20,
        bottle_diameter_m_approx=.065, forward_distance_m_approx=.15,
        support='wooden platform',
        support_height_m_approx=.125, support_height_basis='historical approximate value, not reconfirmed this turn',
        intermediate_not_on_platform_statement_superseded=True,
        old_25cm_bottle_target_not_current=True,
        old_platform_edge_21p5cm_not_reconfirmed=True,
        coordinates_or_obstacles_rebased_to_arm=False,
        requires_new_scene_before_task_motion=True,
        prompt=prompt, hardware_authorized=False, object_contact_authorized=False,
        capture_summary_sha256=sha256(output / 'summary.json'),
        images=[], capture_passed=result['passed'])
    if result['passed']:
        assert result['control_frames_transmitted'] == 0
        assert result['query_owner']['final']['motor_status_codes'] == [0] * 8
        paths = sorted((output / 'pipeline/observations').glob('observation_*.json'),
                       key=lambda p: int(p.stem.split('_')[-1]))
        for path in (paths[0], paths[-1]):
            ob = read_published(path)
            with np.load(ob.input_path, allow_pickle=False) as z:
                for view in ('main_rgb', 'wrist_rgb'):
                    dest = output / f'target_{view}_{ob.sequence}.png'
                    write_rgb_png(dest, z[view])
                    context['images'].append(dict(file=dest.name, sha256=sha256(dest),
                        observation_sequence=ob.sequence, original_npz_sha256=ob.payload_sha256,
                        source_observation_ns=ob.observation_ns))
    with (output / 'target_context.json').open('x', encoding='utf-8') as f:
        json.dump(context, f, ensure_ascii=False, indent=2)
    print(json.dumps(dict(passed=result['passed'], error=result['error'],
        camera=result.get('camera_pipeline'), query_error=result.get('query_owner', {}).get('error'),
        control_frames=result['control_frames_transmitted'],
        final=result.get('query_owner', {}).get('final'), context=context), ensure_ascii=False))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
