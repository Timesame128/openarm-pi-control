"""Geometric ambiguity/release tests, no cameras, CAN or remote connections."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from camera_registration import (apply_transform,rigid_matrix,fit_correspondences,
    plane_seed,surface_observability,evaluate_release,trimmed_icp)


class RegistrationTests(unittest.TestCase):
    def test_exact_triangle_interior(self):
        from audit_visual_surface_difference import exact_surface_distance
        tri=np.array([[[0,0,0],[1,0,0],[0,1,0]]],float)
        np.testing.assert_allclose(exact_surface_distance(np.array([[.2,.2,1.]]),tri),[1.])
    def test_exact_triangle_edge_and_corner(self):
        from audit_visual_surface_difference import exact_surface_distance
        tri=np.array([[[0,0,0],[1,0,0],[0,1,0]]],float)
        np.testing.assert_allclose(exact_surface_distance(np.array([[2.,0,0],[2.,2,0]]),tri),[1.,np.sqrt(4.5)])
    def test_large_triangle_is_not_pruned_by_distant_vertices(self):
        from audit_visual_surface_difference import exact_surface_distance
        tri=np.array([[[0,0,0],[100,0,0],[0,100,0]]],float)
        np.testing.assert_allclose(exact_surface_distance(np.array([[2.,2,1.]]),tri),[1.])
    def test_degenerate_triangle_reduces_to_point(self):
        from audit_visual_surface_difference import exact_surface_distance
        np.testing.assert_allclose(exact_surface_distance(np.array([[1.,0,0]]),np.zeros((1,3,3))),[1.])
    def test_three_identified_points_predict_independent_fourth(self):
        p=np.array([[0,0,0],[.25,0,0],[.25,.19,0],[0,.19,0]])
        T=rigid_matrix(Rotation.from_euler('xyz',[.4,-.1,.9]).as_matrix(),[.3,-.5,.7])
        target=apply_transform(p,T);fit=fit_correspondences(p[:3],target[:3])
        np.testing.assert_allclose(apply_transform(p[3:],fit),target[3:],atol=1e-14)
    def test_known_transform_and_inverse(self):
        p=np.random.default_rng(1).normal(size=(70,3))
        T=rigid_matrix(Rotation.from_euler('xyz',[.4,-.3,1.2]).as_matrix(),[.2,-.7,.5])
        target=apply_transform(p,T);fit=fit_correspondences(p,target)
        np.testing.assert_allclose(fit,T,atol=2e-14)
        np.testing.assert_allclose(apply_transform(target,np.linalg.inv(fit)),p,atol=2e-14)
    def test_collinear_points_rejected(self):
        p=np.c_[np.arange(10),np.zeros((10,2))]
        with self.assertRaisesRegex(ValueError,'Collinear'):fit_correspondences(p,p)
    def test_reflection_is_not_rotation(self):
        with self.assertRaisesRegex(ValueError,'Improper'):rigid_matrix(np.diag([-1,1,1]),[0,0,0])
    def test_planar_known_correspondences_determine_transform(self):
        # A plane of UNPAIRED surfaces is degenerate, while identified corners
        # on a rigid plane can constrain a 6D pose. Do not conflate these cases.
        p=np.array([[0,0,0],[1,0,0],[0,1,0],[1,1,0]])
        T=rigid_matrix(Rotation.from_euler('xyz',[.3,.2,1.]).as_matrix(),[.1,.2,.3])
        np.testing.assert_allclose(fit_correspondences(p,apply_transform(p,T)),T,atol=1e-14)
    def test_unpaired_plane_has_rank_three(self):
        p=np.random.default_rng(3).normal(size=(100,3));p[:,2]=0
        out=surface_observability(p,np.tile([0,0,1.],(100,1)))
        self.assertEqual(out['rank'],3)
    def test_unpaired_sphere_rotations_ambiguous(self):
        p=np.random.default_rng(4).normal(size=(500,3));p/=np.linalg.norm(p,axis=1)[:,None]
        # Center exactly for the observability calculation.
        p=np.r_[p,-p]
        self.assertEqual(surface_observability(p,p)['rank'],3)
    def test_three_orthogonal_surfaces_full_rank(self):
        rng=np.random.default_rng(5);points=[];normals=[]
        for axis in range(3):
            p=rng.random((100,3));p[:,axis]=0;n=np.zeros_like(p);n[:,axis]=1
            points.append(p);normals.append(n)
        self.assertEqual(surface_observability(np.vstack(points),np.vstack(normals))['rank'],6)
    def test_plane_seed_still_allows_yaw(self):
        n=np.array([0,-.6,-.8]);a=plane_seed(n,0,.62);b=plane_seed(n,1,.62)
        np.testing.assert_allclose(a[2],b[2]);self.assertGreater(np.linalg.norm(a[:2]-b[:2]),.5)
    def test_good_icp_does_not_prove_independent_accuracy(self):
        r=evaluate_release(observability_rank=6,independent_validation=False,synchronized_pose=True,
            alternative_ambiguous=False,heldout_p95_m=.001,uncertainty_bound_m=.002)
        self.assertFalse(r['validated']);self.assertIn('independently anchored',r['reasons'][0])
    def test_ambiguity_cannot_be_accepted(self):
        r=evaluate_release(observability_rank=6,independent_validation=True,synchronized_pose=True,
            alternative_ambiguous=True,heldout_p95_m=.001,uncertainty_bound_m=.002)
        self.assertFalse(r['validated'])
    def test_stale_pose_or_unknown_uncertainty_rejected(self):
        r=evaluate_release(observability_rank=6,independent_validation=True,synchronized_pose=False,
            alternative_ambiguous=False,heldout_p95_m=.001,uncertainty_bound_m=None)
        self.assertEqual(len(r['reasons']),2)
    def test_even_release_is_not_motion_authorization(self):
        r=evaluate_release(observability_rank=6,independent_validation=True,synchronized_pose=True,
            alternative_ambiguous=False,heldout_p95_m=.001,uncertainty_bound_m=.002)
        self.assertTrue(r['validated']);self.assertFalse(r['motion_authorized'])


if __name__=='__main__':unittest.main()
