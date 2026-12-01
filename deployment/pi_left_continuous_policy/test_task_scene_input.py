"""Task-scene data binding and registered robot geometry preservation."""
import copy,json,tempfile,unittest
from pathlib import Path
from task_scene_input import scene_checked,apply_task_scene
from runtime_scope import canonical
from encode_only import forbid_hardware_io


class SceneCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path=Path(__file__).parent/'runs/bottle_scene_input_20261029_v1/scene_context.json'
        cls.scene=json.loads(cls.path.read_text())
    def test_scene_content_identity(self):
        scene_checked(self.scene);v=copy.deepcopy(self.scene);v['support_height_m']=.1
        with self.assertRaises(ValueError):scene_checked(v)
    def test_flat_or_duplicate_target_is_rejected(self):
        v=copy.deepcopy(self.scene);v['objects'].append(v['objects'][1]);v.pop('scene_sha256');v['scene_sha256']=canonical(v)
        with self.assertRaises(ValueError):scene_checked(v)
    def test_robot_geometry_retained_and_original_task_mesh_replaced(self):
        from verify_scoped_runtime import load_scoped_bundle
        with forbid_hardware_io() as attempts:
            root=Path(__file__).parent;b=load_scoped_bundle(root/'baseline_manifest.json',root/'runs/p1_review_20261028_v4')
            names=[n for _,n in b['g'].geoms];old=b['g'].mjcf
            digest=apply_task_scene(b,self.path)
            self.assertEqual([n for _,n in b['g'].geoms],names);self.assertNotEqual(old,b['g'].mjcf)
            self.assertIn('scene_wood_platform',b['g'].mjcf)
            self.assertNotIn('name="task_raised_platform"',b['g'].mjcf)
            self.assertEqual(len(digest),64);self.assertFalse(attempts)


if __name__=='__main__':unittest.main(verbosity=2)
