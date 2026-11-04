"""只读源码基线校验；不导入旧执行器、SDK、ROS 或 CAN 模块。"""
from pathlib import Path
import hashlib
import json

SCHEMA = 'pi05_continuous_control_baseline_v1'
ACCEPTED_PLAN_SHA256 = '1f9aec0c824fd0867950957ffefba62a6ab4bced464087752008e00829d3442c'

# 这些是拟复用的组件，尚未接入连续动作循环。旧 Mission.run() 不是新入口。
COMPONENTS = {
    'sole_owner_lifecycle_reference': ['mission_executor.py'],
    'sdk_packet_guard': ['execution_core.py'],
    'gravity_and_bias': ['deployment_bridge.py'],
    'feedback_and_bus_health': ['native_feedback.py', 'can_health.py'],
    'independent_watchdog_reference': ['execute_stage.py'],
    'joint2': ['joint2_control.py', 'j2_bridge.py', 'j2_contract.py', 'j2_progress.py'],
    'gripper': ['gripper_control.py', 'gripper_execution.py', 'compliant_gain.py',
                'qualified_hold.py', 'progress_clock.py'],
    'timing_and_telemetry': ['control_timing.py', 'telemetry_writer.py'],
    'observation_and_inference_reference': ['live_observation.py', 'policy_worker.py',
                                         'shared_frame.py'],
}


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def canonical_hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def contained(root, relative):
    """先检查路径范围再读文件，拒绝绝对路径、.. 和越出根目录的符号链接。"""
    if not isinstance(relative, str) or not relative or '\\' in relative:
        raise ValueError('Expected a nonempty relative POSIX path')
    parts = relative.split('/')
    if relative.startswith('/') or any(p in ('', '.', '..') or ':' in p for p in parts):
        raise ValueError('Baseline path must stay inside the robot root')
    root = Path(root).resolve()
    path = root.joinpath(*parts).resolve()
    path.relative_to(root)
    return path


def verify_manifest(manifest_path, *, robot_root=None):
    """校验返回通过也不授予运动权限；所有文件均作为字节或 JSON 读取。"""
    manifest = json.loads(Path(manifest_path).read_text(encoding='utf-8'))
    if manifest.get('schema') != SCHEMA:
        raise ValueError('Unknown baseline schema')
    root = Path(manifest['robot_root'] if robot_root is None else robot_root)
    files = manifest['file_sha256']
    errors = []
    for relative, expected in files.items():
        try:
            path = contained(root, relative)
            if not path.is_file() or digest(path) != expected:
                errors.append({'file': relative, 'reason': 'missing_or_changed'})
        except (OSError, ValueError):
            errors.append({'file': relative, 'reason': 'invalid_path_or_unreadable'})
    # 哈希不匹配时不继续信任该文件的 JSON 内容，更不会执行其中的 Python。
    if not errors:
        control = manifest['accepted_control']
        plan = json.loads(contained(root, control['plan']).read_text())
        value = dict(plan)
        claimed = value.pop('plan_sha256')
        if claimed != ACCEPTED_PLAN_SHA256 or canonical_hash(value) != claimed:
            errors.append({'reason': 'accepted_plan_identity_or_content_changed'})
        if control['source_code_sha256'] != plan['source_code_sha256']:
            errors.append({'reason': 'manifest_source_map_differs_from_accepted_plan'})
        for name, expected in plan['source_code_sha256'].items():
            key = control['source_directory'] + '/' + name
            if files.get(key) != expected:
                errors.append({'file': key, 'reason': 'plan_source_omitted_or_replaced'})
        for names in COMPONENTS.values():
            for name in names:
                if name not in plan['source_code_sha256']:
                    errors.append({'file': name, 'reason': 'required_component_not_plan_bound'})
        evidence = json.loads(contained(root, manifest['acceptance_evidence']).read_text())
        required = ('passed', 'onsite_accepted', 'return_completed', 'gripper_stowed',
                    'all_eight_disabled')
        if (not all(evidence.get(k) is True for k in required)
                or evidence.get('plan_sha256') != ACCEPTED_PLAN_SHA256
                or evidence.get('checkpoint_actions_qualified') != 3
                or evidence.get('full_autonomous_grasp_qualified') is not False
                or evidence.get('raw_summary_sha256') != files.get(manifest['accepted_summary'])):
            errors.append({'reason': 'accepted_evidence_scope_or_summary_changed'})
        # 必须把证据自身也绑定在文件清单中，不能通过改指针另换一份 JSON。
        for key in (control['plan'], manifest['acceptance_evidence'], manifest['accepted_summary']):
            if key not in files:
                errors.append({'file': key, 'reason': 'unbound_evidence'})
    return dict(passed=not errors, errors=errors, files_checked=len(files),
                accepted_control_source_files=len(manifest['accepted_control']['source_code_sha256']),
                accepted_scope='three_supervised_micro_policy_actions_with_return',
                component_integration_completed=False,
                hardware_control=False, execution_eligible=False, actions_executed=0,
                can_opened=False, current_motor_status_read=False)
