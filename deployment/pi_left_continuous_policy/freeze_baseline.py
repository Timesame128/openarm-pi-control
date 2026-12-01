"""一次性生成基线清单；仅对历史文件求哈希，不修改或导入它们。"""
import argparse
import json
from pathlib import Path

from baseline import (ACCEPTED_PLAN_SHA256, COMPONENTS, SCHEMA, canonical_hash,
                      contained, digest, verify_manifest)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    args = p.parse_args()
    root = args.root.resolve()
    source = 'pi_left_policy_loop_v3_20261026_t9czmo_e'
    plan_relative = source + '/preparation/plan.json'
    plan = json.loads(contained(root, plan_relative).read_text())
    value = dict(plan)
    claimed = value.pop('plan_sha256')
    if claimed != ACCEPTED_PLAN_SHA256 or canonical_hash(value) != claimed:
        raise ValueError('The accepted plan is missing or changed')
    files = {source + '/' + name: sha for name, sha in plan['source_code_sha256'].items()}
    # 本次固定组件选择；不包含尚未真机执行的 coarse-arrival/bottle 控制改动。
    buffer = 'pi_left_native_shadow_20261027_iifyhc54'
    acceptance = 'pi_left_continuous_policy/accepted_evidence.json'
    summary = ('pi_left_policy_reconnect_20261027_i_58dtph/'
               'mission_20261027T013014Z_b4d3b4/summary.json')
    extras = [plan_relative, acceptance, summary, 'read_feedback.py',
              buffer + '/rolling_shadow.py', buffer + '/test_rolling_shadow.py']
    for relative in extras:
        files[relative] = digest(contained(root, relative))
    manifest = dict(schema=SCHEMA, robot_root=str(root),
        accepted_control=dict(source_directory=source, plan=plan_relative,
                              plan_sha256=claimed,
                              source_code_sha256=plan['source_code_sha256']),
        acceptance_evidence=acceptance, accepted_summary=summary,
        rolling_buffer_directory=buffer,
        component_roles=COMPONENTS, file_sha256=files,
        shared_reader_scope='current_dependency_hash_recorded_not_separate_hardware_acceptance',
        new_entry='pi_left_continuous_policy/main.py',
        hardware_entry_implemented=False, continuous_actuator_integrated=False)
    # 不覆盖已有清单：后续版本变更要明确记录，不能悄悄重做基线来消除漂移。
    destination = Path(__file__).with_name('baseline_manifest.json')
    with destination.open('x', encoding='utf-8') as f:
        json.dump(manifest, f, ensure_ascii=False, indent=2)
    result = verify_manifest(destination)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
