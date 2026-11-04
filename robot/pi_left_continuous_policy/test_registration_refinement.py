"""Analytic geometry and recovery tests; no recorded hardware or permissions."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from registration_refinement import ClosestSurface,pose_delta,pixel_residual,refine


class RefinementTests(unittest.TestCase):
    def synthetic(self):
        tri=np.array([[[0,0,.6],[.1,0,.6],[0,.1,.6]],[[0,0,.6],[0,.1,.6],[0,0,.7]],[[0,0,.6],[0,0,.7],[.1,0,.6]]])
        rng=np.random.default_rng(10);p=np.vstack([rng.dirichlet([2,2,2],12)@face for face in tri])
        abc=np.array([[0,0,.6],[.1,0,.6],[0,.1,.6]]);initial=np.eye(4);initial[:3,3]=[.002,-.001,.001]
        return dict(housing_camera_m=p,initial_base_from_depth=initial,base_abc_m=abc,camera_abc_m=abc.copy(),
            image_abc_normalized=abc[:,:2]/abc[:,2,None],color_focal_px=np.array([400,400]),color_from_depth=np.eye(4)),tri
    def test_hard_anchors_remain_feasible(self):
        data,tri=self.synthetic();result=refine(data,tri,hard_image_limit_px=.5)
        T=np.array(result['base_from_depth_camera'])
        error=pixel_residual(T,data['base_abc_m'],data['image_abc_normalized'],[400,400],np.eye(4))
        self.assertLessEqual(float(np.linalg.norm(error,axis=1).max()),.500001)
        self.assertGreaterEqual(result['minimum_hard_constraint_margin'],-1e-6)
        np.testing.assert_allclose(T,np.eye(4),atol=2e-4)
    def test_inconsistent_image_anchors_are_rejected(self):
        data,tri=self.synthetic();data.pop('camera_abc_m')
        data['base_abc_m']=np.tile([.05,.05,.65],(3,1))
        data['image_abc_normalized']=np.array([[0,0],[.1,0],[0,.1]])
        with self.assertRaisesRegex(ValueError,'infeasible'):refine(data,tri,hard_image_limit_px=.5)
    def test_heldout_fields_cannot_enter_objective(self):
        data,tri=self.synthetic();data['wrist_validation_points']=np.zeros((2,3))
        with self.assertRaisesRegex(ValueError,'held-out'):refine(data,tri)
    def test_surface_interior_exact_closest_point(self):
        surface=ClosestSurface([[[0,0,0],[1,0,0],[0,1,0]]])
        d,p,n,_=surface.query([[.2,.3,1.]])
        np.testing.assert_allclose(d,[1]);np.testing.assert_allclose(p,[[.2,.3,0]]);np.testing.assert_allclose(n,[[0,0,1]])
    def test_surface_edge_and_vertex(self):
        surface=ClosestSurface([[[0,0,0],[1,0,0],[0,1,0]]])
        d,p,n,_=surface.query([[2,2,0],[2,0,0]])
        np.testing.assert_allclose(d,[np.sqrt(4.5),1]);np.testing.assert_allclose(p,[[.5,.5,0],[1,0,0]])
        np.testing.assert_allclose(np.linalg.norm(n,axis=1),1)
    def test_large_face_and_degenerate_face_are_retained(self):
        s=ClosestSurface([[[0,0,0],[100,0,0],[0,100,0]],[[200,0,0],[200,0,0],[200,0,0]]])
        d,p,_,ids=s.query([[2,2,1],[200,0,1]])
        np.testing.assert_allclose(d,[1,1]);np.testing.assert_allclose(p,[[2,2,0],[200,0,0]]);np.testing.assert_array_equal(ids,[0,1])
    def test_pivot_rotation_preserves_rigidity(self):
        T=np.eye(4);T[:3,3]=[.2,-.4,.7];x=np.r_[.01,-.02,.015,.002,0,-.003]
        out=pose_delta(T,x,np.array([.1,.2,-.4]))
        np.testing.assert_allclose(out[:3,:3].T@out[:3,:3],np.eye(3),atol=1e-14)
        self.assertAlmostEqual(np.linalg.det(out[:3,:3]),1.)
        np.testing.assert_allclose(pose_delta(T,np.zeros(6),[0,0,0]),T)
    def test_pixel_projection_uses_inverse_base_from_depth(self):
        T=np.eye(4);T[:3,:3]=Rotation.from_euler('z',.3).as_matrix();T[:3,3]=[.1,-.2,.05]
        camera=np.array([[-.1,.1,.7],[.2,.1,.8],[.1,-.2,.9]])
        base=camera@T[:3,:3].T+T[:3,3]
        np.testing.assert_allclose(pixel_residual(T,base,camera[:,:2]/camera[:,2,None],[400,400],np.eye(4)),0,atol=1e-12)
    def test_negative_depth_is_rejected(self):
        with self.assertRaisesRegex(ValueError,'behind'):
            pixel_residual(np.eye(4),np.array([[0,0,-1]]),np.zeros((1,2)),[400,400],np.eye(4))
    def test_known_synthetic_pose_is_recovered(self):
        tri=np.array([[[0,0,.6],[.1,0,.6],[0,.1,.6]],
                      [[0,0,.6],[0,.1,.6],[0,0,.7]],
                      [[0,0,.6],[0,0,.7],[.1,0,.6]]])
        rng=np.random.default_rng(6);p=[]
        for face in tri:
            weights=rng.dirichlet([2,2,2],14);p.extend(weights@face)
        p=np.array(p);abc=np.array([[0,0,.6],[.1,0,.6],[0,.1,.6]])
        initial=np.eye(4);initial[:3,:3]=Rotation.from_euler('z',.001).as_matrix();initial[:3,3]=[.003,-.002,.001]
        result=refine(dict(housing_camera_m=p,initial_base_from_depth=initial,base_abc_m=abc,
            image_abc_normalized=abc[:,:2]/abc[:,2,None],color_focal_px=np.array([400,400]),color_from_depth=np.eye(4)),tri)
        recovered=np.array(result['base_from_depth_camera'])
        np.testing.assert_allclose(recovered,np.eye(4),atol=2e-4)
        self.assertFalse(result['heldout_data_used_in_objective']);self.assertFalse(result['parameter_limit_reached'])


if __name__=='__main__':unittest.main()
