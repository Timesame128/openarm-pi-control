"""基线漂移、证据替换和误启动入口的故障测试；无硬件依赖。"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from baseline import COMPONENTS, SCHEMA, canonical_hash, digest, verify_manifest


class BaselineCases(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        names = sorted({name for group in COMPONENTS.values() for name in group})
        hashes = {}
        self.marker = self.root/'would_have_executed'
        for name in names:
            path = self.root/'control'/name
            path.parent.mkdir(exist_ok=True)
            # 若校验器错误地导入历史模块，这段顶层代码会产生可检测的副作用。
            path.write_text(f'from pathlib import Path\nPath({str(self.marker)!r}).touch()\n')
            hashes[name] = digest(path)
        plan = dict(source_code_sha256=hashes)
        self.plan_sha = canonical_hash(plan)
        plan['plan_sha256'] = self.plan_sha
        (self.root/'plan.json').write_text(json.dumps(plan))
        (self.root/'summary.json').write_text(json.dumps(dict(passed=True)))
        evidence = dict(passed=True, onsite_accepted=True, return_completed=True,
                        gripper_stowed=True, all_eight_disabled=True,
                        checkpoint_actions_qualified=3, plan_sha256=self.plan_sha,
                        full_autonomous_grasp_qualified=False,
                        raw_summary_sha256=digest(self.root/'summary.json'))
        (self.root/'evidence.json').write_text(json.dumps(evidence))
        files = {'control/'+n: sha for n, sha in hashes.items()}
        files.update({n:digest(self.root/n) for n in ['plan.json','evidence.json','summary.json']})
        self.data = dict(schema=SCHEMA, robot_root=str(self.root), file_sha256=files,
            accepted_control=dict(source_directory='control', plan='plan.json',
                                  source_code_sha256=hashes),
            acceptance_evidence='evidence.json', accepted_summary='summary.json')
        self.manifest = self.root/'manifest.json'

    def verify(self):
        self.manifest.write_text(json.dumps(self.data))
        with patch('baseline.ACCEPTED_PLAN_SHA256', self.plan_sha):
            return verify_manifest(self.manifest)

    def test_valid_baseline_never_imports_control_modules(self):
        result = self.verify()
        self.assertTrue(result['passed'])
        self.assertFalse(self.marker.exists())
        self.assertFalse(result['execution_eligible'])

    def test_changed_source_is_rejected(self):
        (self.root/'control/execution_core.py').write_text('changed budget = True')
        self.assertFalse(self.verify()['passed'])

    def test_omitting_changed_source_cannot_bypass_plan(self):
        del self.data['file_sha256']['control/execution_core.py']
        self.assertFalse(self.verify()['passed'])

    def test_rehashing_modified_plan_cannot_replace_accepted_identity(self):
        plan=json.loads((self.root/'plan.json').read_text())
        plan['new_budget']=100
        (self.root/'plan.json').write_text(json.dumps(plan))
        self.data['file_sha256']['plan.json']=digest(self.root/'plan.json')
        self.assertFalse(self.verify()['passed'])

    def test_invalid_evidence_is_rejected_even_after_rehash(self):
        evidence=json.loads((self.root/'evidence.json').read_text())
        evidence['passed']=False
        (self.root/'evidence.json').write_text(json.dumps(evidence))
        self.data['file_sha256']['evidence.json']=digest(self.root/'evidence.json')
        self.assertFalse(self.verify()['passed'])

    def test_paths_cannot_escape_robot_root(self):
        self.data['file_sha256']['../unrelated_file']='0'*64
        self.assertFalse(self.verify()['passed'])

    def test_entry_rejects_motor_start_command(self):
        entry=Path(__file__).with_name('main.py')
        run=subprocess.run([sys.executable,str(entry),'hardware'],capture_output=True,text=True)
        self.assertEqual(run.returncode,2)
        self.assertIn('invalid choice',run.stderr)
        self.assertFalse(self.marker.exists())


if __name__=='__main__':unittest.main()
