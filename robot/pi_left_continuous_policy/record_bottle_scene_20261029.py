"""Record step28 source/evidence identities and update the Markdown handoff.

This administrative helper uses saved files only. It never opens a camera,
CAN device or model connection. Prior step27 source snapshots remain intact.
"""
import hashlib
import json
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent
EVIDENCE = ROOT / 'evidence/bottle_scene_20261029'
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
read = lambda p: json.loads(p.read_text(encoding='utf-8'))


def record():
    archive = EVIDENCE / 'input_files.tar.gz'
    assert sha(archive) == 'dcc3da0d3ad7929efb36993c852c844392a29bf35fd56b0be4564912807bb4dd'
    inputs = EVIDENCE / 'inputs'
    inputs.mkdir(exist_ok=False)
    # Extraction is confined to the new evidence directory; no links allowed.
    with tarfile.open(archive) as package:
        for member in package.getmembers():
            p = Path(member.name)
            if p.is_absolute() or '..' in p.parts or member.issym() or member.islnk():
                raise ValueError(member.name)
        package.extractall(inputs, filter='data')
    for name, digest in read(inputs / 'manifest.json').items():
        assert sha(inputs / name) == digest, name
    binding = EVIDENCE / 'binding'
    for name, digest in read(binding / 'manifest.json').items():
        assert sha(binding / name) == digest, name
    prep = read(binding / 'preparation.json')
    audit = read(binding / 'audit.json')
    assert audit['passed'] and prep['hardware_authorized'] is False
    for name, digest in prep['source_sha256'].items():
        assert sha(ROOT / name) == digest == sha(binding / 'sources' / name), name
    source_names = ['build_bottle_scene_20261029.py', 'test_task_scene_input.py',
                    'check_bottle_task_frame.py', 'record_bottle_scene_20261029.py']
    value = dict(
        step=28, date_beijing='2026-10-29',
        status='current_bottle_input_and_nominal_scene_integrated',
        current_bottle_view_connected=True, task_scene_runtime_connected=True,
        preparation_passed=True, new_unit_tests_passed=3,
        old_component_tests_repeated=False, all_eight_disabled_at_last_query=True,
        real_policy_requests=3, real_policy_action_rows=30,
        offline_saved_image_model_requests=4, total_real_model_requests=7,
        new_motor_control_frames=0, new_hardware_authorization=False,
        actual_bottle_approach_executed=False,
        camera_robot_registration_validated=False, policy_target_xyz_supplied=False,
        original_policy_state_mapping_retained=True,
        read_only_state_samples_before=172, read_only_state_samples_after=161,
        dual_camera_observations_after=47,
        platform_height_m=.165,
        tcp_height_above_metal_table_m=audit['robot_tcp_above_metal_table_m'],
        tcp_below_platform_m=audit['tcp_below_platform_m'],
        preparation_sha256=prep['preparation_sha256'],
        task_scene_sha256=audit['task_scene_sha256'],
        runtime_source_sha256=prep['source_sha256'],
        helper_source_sha256={n: sha(ROOT / n) for n in source_names},
        evidence_sha256={p.relative_to(ROOT / 'evidence').as_posix(): sha(p)
                         for p in sorted(EVIDENCE.rglob('*')) if p.is_file()},
        report_sha256=sha(ROOT / 'BOTTLE_SCENE_INPUT_RESULT_20261029.md'),
        remote_preparation='/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy/runs/bottle_task_preparation_20261029_v1/preparation.json',
        next_step='plan and integrate a work-ready posture above the platform, then the visual policy approach',
    )
    (ROOT / 'evidence/step_28_bottle_scene_20261029.json').write_text(
        json.dumps(value, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    prefix = 'D:/Experiment/autodl-openpi-control/'
    report = prefix + 'pi_left_continuous_policy/BOTTLE_SCENE_INPUT_RESULT_20261029.md'
    state = prefix + 'pi_left_continuous_policy/evidence/step_28_bottle_scene_20261029.json'
    top = (
        '**当前第28步（2026-10-29）：瓶子观测与场景已接入通用任务入口。** '
        '新视角可同时看到红盖瓶和夹爪；3次真实π响应、30行动作、3项新增用例及当前起点模型检查通过。'
        '木台／瓶子场景数据与33份运行源码已绑定，本轮电机控制帧0，最后查询八轴停用。'
        '当前TCP高107.8mm、台面高165mm，下一项为台面上方的工作姿态准备与策略接近。'
        f'见[本步报告]({report})和[本步状态]({state})。\n\n'
    )
    todo = (
        '**当前待办，以此处为准：**\n\n'
        '- [x] 通用任务入口及正常／中断回程的软件整合。\n'
        '- [x] 当前瓶子双相机、状态、真实π和名义场景接入。\n'
        '- [ ] 规划并接入台面上方的工作姿态准备段及回程。\n'
        '- [ ] 具体路线和当前现场确认后，执行实际策略接近并记录任务进展。\n'
        '- [ ] 对准后接入接触保持、释放及任务结束。\n\n'
        '复用已完成的J2、夹爪和原调试结果；后续按同一任务入口推进。'
        '本步场景采用名义几何，原状态／动作坐标映射保持原值。\n\n'
        '以下保留各步当时的进度与待办。\n\n---\n\n'
    )
    for name in ('PI05_START_HERE.md', 'docs/pi05/NEXT_STEPS.md',
                 'docs/pi05/FILE_INDEX.md', 'pi_left_continuous_policy/README.md'):
        path = BASE / name
        text = path.read_text(encoding='utf-8')
        title, body = text.split('\n', 1)
        intro = top + (todo if name.endswith('NEXT_STEPS.md') else '')
        path.write_text(title + '\n\n' + intro + body.lstrip('\n'), encoding='utf-8')
    # Keep the reusable interface locations current; historical reports are
    # left untouched and refer to their archived source versions.
    p = ROOT / 'README.md'
    t = p.read_text(encoding='utf-8')
    t = t.replace('`runtime_model_guard.py`及场景文件', '`runtime_model_guard.py`、`task_scene_input.py`及场景文件')
    t = t.replace('`active_runtime.py`、`runtime_scope.py`、`episode_contract.py` | 任务时长',
                  '`task_configuration.py`、`task_bottle.json`、`active_runtime.py` | 任务时长')
    p.write_text(t, encoding='utf-8')
    print(json.dumps(dict(passed=True, runtime_sources=len(prep['source_sha256']),
                          evidence_files=len(value['evidence_sha256']), motor_control_frames=0)))


if __name__ == '__main__':
    record()
