"""Prevent a missing observer asset from being discovered after motor enable."""
import tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
from live_observation import observation_model_path
from mission_executor import Mission

class ObserverReadyTests(unittest.TestCase):
    def test_reviewed_plan_geometry_does_not_require_legacy_pointer(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);g=root/'plan'/'geometry';g.mkdir(parents=True)
            p=g/'geometry.urdf';p.write_text('<robot name="fixture"/>')
            self.assertEqual(observation_model_path(root/'plan',root/'missing-source'),p)

    def test_missing_reviewed_asset_never_falls_back_to_another_model(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);legacy=root/'legacy';legacy.mkdir();(legacy/'geometry.urdf').write_text('fixture')
            (root/'active_geometry_path.txt').write_text(str(legacy))
            with self.assertRaises(FileNotFoundError):observation_model_path(root/'missing-plan',root)
            self.assertEqual(observation_model_path(None,root),legacy/'geometry.urdf')

    def test_observer_model_failure_happens_before_opening_can_or_enabling(self):
        fake=Mission.__new__(Mission);fake.a=SimpleNamespace(root=Path('/fixture'))
        fake.plan={'source_plan_run':'/fixture/plan'};fake.stats={}
        fake.timing=Mock();fake.open_reader=Mock()
        with patch('live_observation.load_observation_model',side_effect=FileNotFoundError('missing model')):
            with self.assertRaises(FileNotFoundError):fake.start()
        fake.open_reader.assert_not_called();fake.timing.begin_control.assert_not_called()

if __name__=='__main__':unittest.main()
