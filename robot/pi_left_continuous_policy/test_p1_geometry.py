"""CPU-only independent perturbation checks for P1 geometry and dynamics bounds."""
from pathlib import Path
import json
import unittest

import mujoco
import numpy as np

from encode_only import forbid_hardware_io,frozen_components
from p1_review import geometry_bundle,geom_radii,tube_clearance,load_at


class GeometryCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__()
        cls.modules=frozen_components(Path(__file__).with_name('baseline_manifest.json'))
        root=cls.modules['root']
        scene=root/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene'
        cls.g,cls.dynamics,_,_=geometry_bundle(cls.modules,scene)
        source=root/'pi_left_continuous_policy/runs/p0_4c_live_20261028_v3/owner/feedback_latest.json'
        cls.raw=np.asarray(json.loads(source.read_text())['qpos_rad'])
        cls.radii=geom_radii(cls.g)
    @classmethod
    def tearDownClass(cls):
        cls.barrier.__exit__(None,None,None)
        if cls.attempts:raise AssertionError(cls.attempts)
    def test_joint_box_distance_lower_bounds_cover_independent_perturbations(self):
        # Actual MuJoCo distances at perturbed poses are independent of the
        # analytic radius calculation. Deterministic sampling probes all axes.
        rng=np.random.default_rng(230)
        for size in (.002,.01,.035):
            delta=np.r_[np.repeat(size,7),.02]
            self.g.set_q(self.raw[:7],self.raw[7])
            bound=tube_clearance(self.g,self.radii,delta)
            for _ in range(16):
                q=self.raw+rng.uniform(-1.,1.,8)*delta
                q[7]=np.clip(q[7],self.g.gripper.closed,self.g.gripper.open)
                self.g.set_q(q[:7],q[7]);exact=tube_clearance(self.g,self.radii,np.zeros(8))
                for metric in bound:self.assertGreaterEqual(exact[metric]+1e-9,bound[metric],metric)
    def test_per_mesh_vertex_motion_is_bounded_by_ancestor_levers(self):
        rng=np.random.default_rng(813)
        self.g.set_q(self.raw[:7],self.raw[7])
        before=[self.g._vertices(geom).copy() for geom,_ in self.g.geoms]
        for _ in range(12):
            change=rng.uniform(-.08,.08,8);q=self.raw+change
            q[7]=np.clip(q[7],self.g.gripper.closed,self.g.gripper.open);change=q-self.raw
            self.g.set_q(q[:7],q[7])
            for i,(geom,_) in enumerate(self.g.geoms):
                actual=np.linalg.norm(self.g._vertices(geom)-before[i],axis=1).max()
                self.assertLessEqual(actual,float(self.radii[i]@np.abs(change))+1e-9)
    def test_static_inverse_dynamics_matches_gravity(self):
        g,torque=load_at(self.dynamics,dict(q=self.raw,v=np.zeros(8),a=np.zeros(8)))
        np.testing.assert_allclose(torque,g,atol=1e-12,rtol=1e-12)
    def test_compiled_inertia_is_symmetric_positive_definite(self):
        self.dynamics.gravity(self.raw);m=self.dynamics.m;d=self.dynamics.d
        full=np.zeros((m.nv,m.nv));mujoco.mj_fullM(m,d,full)
        np.testing.assert_allclose(full,full.T,atol=1e-12)
        self.assertGreater(float(np.linalg.eigvalsh(full).min()),0.)


if __name__=='__main__':unittest.main()
