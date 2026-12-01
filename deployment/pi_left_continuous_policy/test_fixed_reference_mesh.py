import tempfile,unittest
from pathlib import Path
import numpy as np
from fixed_reference_mesh import nested_dae_triangles

GEOMETRY='''<library_geometries><geometry id="g"><mesh><source id="s"><float_array>0 0 0 1 0 0 0 1 0</float_array><technique_common><accessor stride="3"/></technique_common></source><vertices id="v"><input semantic="POSITION" source="#s"/></vertices><triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles></mesh></geometry></library_geometries>'''

class MeshTests(unittest.TestCase):
    def parse(self,nodes):
        xml='<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">'+GEOMETRY+'<library_visual_scenes><visual_scene>'+nodes+'</visual_scene></library_visual_scenes></COLLADA>'
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'mesh.dae';p.write_text(xml);return nested_dae_triangles(p)
    def test_nested_parent_child_noncommuting(self):
        p=self.parse('<node><matrix>0 -1 0 0 1 0 0 0 0 0 1 0 0 0 0 1</matrix><node><matrix>1 0 0 2 0 1 0 0 0 0 1 0 0 0 0 1</matrix><instance_geometry url="#g"/></node></node>')
        tri,T=p[0];posed=tri@T[:3,:3].T+T[:3,3]
        np.testing.assert_allclose(posed[0],[[0,2,0],[0,3,0],[-1,2,0]],atol=1e-12)
    def test_multiple_instances_preserved(self):
        p=self.parse('<node><instance_geometry url="#g"/><node><instance_geometry url="#g"/></node></node>')
        self.assertEqual(len(p),2)
    def test_unsupported_transform_rejected(self):
        with self.assertRaises(ValueError):self.parse('<node><translate>1 0 0</translate><instance_geometry url="#g"/></node>')
    def test_non_affine_matrix_rejected(self):
        with self.assertRaises(ValueError):self.parse('<node><matrix>1 0 0 0 0 1 0 0 0 0 1 0 1 0 0 1</matrix><instance_geometry url="#g"/></node>')

if __name__=='__main__':unittest.main(verbosity=2)
