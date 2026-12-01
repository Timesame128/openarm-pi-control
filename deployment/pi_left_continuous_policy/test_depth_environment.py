"""Meaningful geometry/frame/freshness tests; no devices or model inference."""
import copy
import unittest
import numpy as np
from depth_environment import observed_scene,fit_planes,digest,register_observations,reject_observed_collision


class DepthEnvironmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        xy=np.random.default_rng(7).uniform(-.3,.3,(1800,2))
        cls.p=np.c_[xy,np.ones(1800)]
        cls.scene=observed_scene(cls.p,receipt_ns=1_000_000_000,camera_sha256='a'*64,
            frame_sha256='b'*64,frame_id='depth',view_epoch='current_view',valid_fraction=.8)
    def reg(self):
        return dict(source_frame='depth',target_frame='openarm_left_base_link',camera_serial_sha256='a'*64,
            view_epoch='current_view',validated=True,observability_rank=6,independent_validation=True,
            evidence_sha256='c'*64,validated_frame_sha256='b'*64,
            base_from_depth_camera=np.eye(4).tolist(),position_uncertainty_bound_m=.005)
    def test_plane_recovery(self):
        planes,_=fit_planes(self.p,maximum_planes=1)
        self.assertGreater(planes[0]['observed_inliers'],1700)
        self.assertAlmostEqual(abs(planes[0]['normal_camera'][2]),1.)
        self.assertAlmostEqual(planes[0]['offset_m'],1.)
    def test_missing_registration_rejected(self):
        with self.assertRaisesRegex(ValueError,'unavailable'):register_observations(self.scene,None,now_ns=1_000_000_001)
    def test_partial_plane_registration_rejected(self):
        r=self.reg();r['observability_rank']=3
        with self.assertRaisesRegex(ValueError,'independent'):register_observations(self.scene,r,now_ns=1_000_000_001)
    def test_camera_move_invalidates_transform(self):
        r=self.reg();r['view_epoch']='old_view'
        with self.assertRaisesRegex(ValueError,'view changed'):register_observations(self.scene,r,now_ns=1_000_000_001)
    def test_pose_not_validated_on_current_frame(self):
        r=self.reg();r['validated_frame_sha256']='d'*64
        with self.assertRaisesRegex(ValueError,'pose'):register_observations(self.scene,r,now_ns=1_000_000_001)
    def test_stale_and_future_rejected(self):
        for now in (999_999_999,1_500_000_001):
            with self.assertRaisesRegex(ValueError,'stale or future'):register_observations(self.scene,self.reg(),now_ns=now)
    def test_improper_transform_rejected(self):
        r=self.reg();r['base_from_depth_camera'][0][0]=-1
        with self.assertRaisesRegex(ValueError,'rigid'):register_observations(self.scene,r,now_ns=1_000_000_001)
    def test_tampered_cloud_rejected(self):
        s=copy.deepcopy(self.scene);s['occupied_centers_camera_m'][0][0]+=1
        with self.assertRaisesRegex(ValueError,'changed'):register_observations(s,self.reg(),now_ns=1_000_000_001)
    def test_unknown_depth_never_becomes_free(self):
        s=copy.deepcopy(self.scene);s['free_space_certified']=True;s.pop('scene_sha256');s['scene_sha256']=digest(s)
        with self.assertRaisesRegex(ValueError,'free space'):register_observations(s,self.reg(),now_ns=1_000_000_001)
    def test_observed_overlap_rejects_motion(self):
        result=reject_observed_collision(self.scene,self.reg(),[[[-.4,-.4,.95],[.4,.4,1.05]]],now_ns=1_000_000_001)
        self.assertTrue(result['collision_rejected']);self.assertFalse(result['motion_clearance_qualified'])
    def test_empty_observed_path_is_not_permission(self):
        result=reject_observed_collision(self.scene,self.reg(),[[[2,2,2],[3,3,3]]],now_ns=1_000_000_001)
        self.assertTrue(result['observation_check_completed']);self.assertFalse(result['passed'])
        self.assertFalse(result['execution_eligible']);self.assertFalse(result['motion_clearance_qualified'])
    def test_registration_uncertainty_inflates_voxels(self):
        r=self.reg();r['position_uncertainty_bound_m']=.2
        result=reject_observed_collision(self.scene,r,[[[-.1,-.1,1.15],[.1,.1,1.2]]],now_ns=1_000_000_001)
        self.assertTrue(result['collision_rejected'])


if __name__=='__main__':unittest.main()
