"""Preparation binding checks with synthetic bundle/pose data and no hardware."""
import builtins
import copy
import json
from pathlib import Path
import socket
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from openarm_control.runtime import active_runtime as runtime
from openarm_control.runtime.episode_contract import CONTRACT, bind_episode
from openarm_control.runtime.runtime_scope import canonical
from openarm_control.sensing.observations import sha256


class PreparationTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.path = self.root / 'preparation.json'
        pose = self.root / 'synthetic_pose.json'
        pose.write_text('{}', encoding='utf-8')
        self.base_plan = dict(plan_sha256='synthetic-base', home_raw=[0.] * 8)
        self.preparation = dict(
            manifest='synthetic-manifest', p1_review='synthetic-review',
            action_source=dict(kind='policy'), contract=copy.deepcopy(CONTRACT),
            source_sha256={name: sha256(runtime.PACKAGE_ROOT / name) for name in runtime.PROGRAM_FILES},
            external_source_sha256={}, pose_state=str(pose), pose_sha256=sha256(pose),
            scope={'synthetic': True}, plan=bind_episode(self.base_plan, CONTRACT))
        blocker = patch.object(socket, 'socket', side_effect=AssertionError('No sockets in preparation tests'))
        blocker.start()
        self.addCleanup(blocker.stop)

    def write_preparation(self):
        value = copy.deepcopy(self.preparation)
        value['preparation_sha256'] = canonical(value)
        self.path.write_text(json.dumps(value), encoding='utf-8')
        return value

    def reject_before_dependencies(self, message):
        original_import = builtins.__import__
        def guarded_import(name, *args, **kwargs):
            if name in ('openarm_control.runtime.bundle', 'openarm_control.motion.runtime_model_guard',
                        'openarm_control.hardware.native_can', 'openarm_can', 'mujoco'):
                raise AssertionError('Rejected preparation reached dependency: ' + name)
            return original_import(name, *args, **kwargs)
        output = self.root / 'must-not-be-created'
        with patch('builtins.__import__', side_effect=guarded_import):
            with self.assertRaisesRegex(ValueError, message):
                runtime.run_active_runtime(preparation=self.path, output=output,
                    authorization=self.root / 'must-not-be-read.json')
        self.assertFalse(output.exists())

    def test_missing_legacy_and_current_program_rejected_before_bundle_or_native_load(self):
        for name, root in (('active_policy.py', runtime.PACKAGE_ROOT),
                           ('policy/active_policy.py', self.root / 'removed-package')):
            with self.subTest(name=name), patch.object(runtime, 'PACKAGE_ROOT', root):
                self.assertFalse((root / name).exists())
                self.preparation['source_sha256'] = {name: '0' * 64}
                self.write_preparation()
                self.reject_before_dependencies('Prepared program changed: ' + name)

    def test_changed_program_digest_rejected_before_bundle_or_native_load(self):
        self.preparation['source_sha256']['policy/active_policy.py'] = '0' * 64
        self.write_preparation()
        self.reject_before_dependencies('Prepared program changed: policy/active_policy.py')

    def test_tampered_preparation_identity_rejected_before_dependencies(self):
        value = self.write_preparation()
        value['source_sha256'] = {}
        self.path.write_text(json.dumps(value), encoding='utf-8')
        self.reject_before_dependencies('Preparation identity changed')

    def test_unrelated_program_read_errors_are_not_relabelled(self):
        self.write_preparation()
        for error in (PermissionError('synthetic denied read'), IsADirectoryError('synthetic directory')):
            with self.subTest(error=type(error).__name__), patch.object(runtime, 'sha256', side_effect=error):
                with self.assertRaises(type(error)) as caught:
                    runtime.load_preparation(self.path)
                self.assertIs(caught.exception, error)

    def load_with_synthetic_bundle(self):
        # Hashes, episode binding and loader ordering are real. The model/scope
        # are explicit stand-ins, not robot preparation or authorization evidence.
        scope = SimpleNamespace(bind_plan=Mock(return_value=self.base_plan))
        bundle = dict(modules={'plan': self.base_plan}, g=object(), dynamics=object(),
            previous={'historical_support_residual': {'maximum_abs_torque_residual_nm': [0.] * 8}})
        bundle_module = ModuleType('openarm_control.runtime.bundle')
        bundle_module.load_scoped_bundle = Mock(return_value=bundle)
        guard_module = ModuleType('openarm_control.motion.runtime_model_guard')
        guard_module.RuntimeModelGuard = Mock(return_value=object())
        with patch.dict(sys.modules, {bundle_module.__name__: bundle_module, guard_module.__name__: guard_module}), \
                patch.object(runtime, 'load_runtime_scope', return_value=scope) as load_scope:
            result = runtime.load_preparation(self.path)
        bundle_module.load_scoped_bundle.assert_called_once_with('synthetic-manifest', 'synthetic-review')
        load_scope.assert_called_once_with(self.preparation['scope'], bundle['modules'])
        scope.bind_plan.assert_called_once_with(self.base_plan)
        self.assertIs(result[1]['guard'], guard_module.RuntimeModelGuard.return_value)
        return result

    def test_current_program_bindings_load_unchanged_with_synthetic_bundle(self):
        expected = self.write_preparation()
        loaded, _ = self.load_with_synthetic_bundle()
        self.assertEqual(loaded, expected)
        self.assertEqual(set(loaded['source_sha256']), set(runtime.PROGRAM_FILES))

    def test_rehashed_plan_tampering_still_rejected(self):
        self.preparation['plan']['plan_sha256'] = '0' * 64
        self.write_preparation()
        with self.assertRaisesRegex(ValueError, 'Runtime plan changed'):
            self.load_with_synthetic_bundle()

    def test_external_source_and_pose_digest_checks_still_reject_before_dependencies(self):
        external = self.root / 'synthetic_external.py'
        external.write_text('# synthetic external source', encoding='utf-8')
        for field, value, message in (
                ('external_source_sha256', {str(external): '0' * 64}, 'Prepared external source changed'),
                ('pose_sha256', '0' * 64, 'Pose binding changed')):
            with self.subTest(field=field):
                original = self.preparation[field]
                self.preparation[field] = value
                self.write_preparation()
                self.reject_before_dependencies(message)
                self.preparation[field] = original


if __name__ == '__main__':
    unittest.main()
