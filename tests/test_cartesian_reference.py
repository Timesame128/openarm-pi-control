"""坐标、原生尺度、连续性及约束冲突测试；线性模型只作数学测试。"""
from dataclasses import replace
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from openarm_control.motion.cartesian_reference import (ContinuousReference, Registration, ReferenceConfig,
                                 native_targets, continuous_range, DEG,following_velocity_bounds)


class LinearOracle:
    """非实物：位置/小角度坐标的线性 oracle；真实 URDF 另作数值差分回放。"""
    lower=np.repeat(-2.,7);upper=np.repeat(2.,7)
    def check_q(self,q):
        q=np.asarray(q)
        if np.any(q<self.lower) or np.any(q>self.upper):raise ValueError('out of range')
        return q
    def fk(self,q):
        self.check_q(q);t=np.eye(4);t[:3,3]=q[:3]
        t[:3,:3]=Rotation.from_rotvec(q[3:6]).as_matrix();return t
    def fk_jacobian(self,q):return self.fk(q),np.eye(6,7)


def registration(sign=None):
    return Registration(np.eye(4),np.eye(4),np.ones(7) if sign is None else sign,np.zeros(7))


class ReferenceCases(unittest.TestCase):
    def test_following_pause_brakes_outward_velocity_and_resumes_with_hysteresis(self):
        q=np.repeat(.13*DEG,7);v=np.repeat(.25*DEG,7);actual=np.zeros(7);acc=np.repeat(DEG,7)
        axes=(True,False,True,True,True,True,True);pause=np.repeat(.1*DEG,7);resume=np.repeat(.05*DEG,7)
        active,low,high=following_velocity_bounds(q,v,actual,acc,.1,np.zeros(7,bool),pause,resume,axes)
        self.assertFalse(active[1]);self.assertTrue(active[0]);self.assertAlmostEqual(high[0],.15*DEG);self.assertTrue(np.isinf(high[1]))
        active,_,_=following_velocity_bounds(q,v,q-.08*DEG,acc,.1,active,pause,resume,axes);self.assertTrue(active[0])
        active,low,high=following_velocity_bounds(q,v,q-.04*DEG,acc,.1,active,pause,resume,axes);self.assertFalse(active.any());self.assertTrue(np.isinf(high).all())
        active,low,high=following_velocity_bounds(-q,-v,actual,acc,.1,np.zeros(7,bool),pause,resume,axes)
        self.assertAlmostEqual(low[0],-.15*DEG);self.assertTrue(np.isinf(low[1]))

    def test_following_pause_keeps_original_native_target_and_continuous_brake(self):
        cfg=replace(ReferenceConfig(),speed_rad_s=(.25*DEG,)*7,acceleration_rad_s2=(DEG,)*7,
            following_pause_rad=(.1*DEG,)*7,following_resume_rad=(.05*DEG,)*7,following_axes=(True,False,True,True,True,True,True))
        engine=ContinuousReference(self.model,self.reg,np.zeros(8),session='test',config=cfg)
        engine.reference[0]=.13*DEG;engine.velocity[0]=.25*DEG;previous=None
        for i in range(10):
            now=self.now+i*100_000_000;event=self.event(now,[1,0,0,0,0,0,-1])
            r=engine.step(event,self.feedback(now),now,forward_horizon_s=.1,require_braking_viability=True)
            # A constant-acceleration interval stops a small residual velocity
            # at the interval end. Its excess over an instantaneous switch
            # to zero acceleration is bounded by a*h^2/8 (here0.00125deg).
            bound=(.13+.25**2/2+1.*.1**2/8)*DEG
            self.assertLessEqual(r['continuous_max_raw'][0],bound+1e-12)
            if previous is not None:np.testing.assert_allclose(r['reference_start_raw'],previous['reference_raw'])
            self.assertEqual(r['original_action'],event['original_action']);self.assertAlmostEqual(r['native_delta'][0],.05)
            self.assertTrue(r['following_paused_axes'][0]);previous=r
        # Inward motion is allowed. Numerical least-squares roundoff may
        # produce a tiny inward value; outward velocity must be stopped.
        self.assertLessEqual(engine.velocity[0],1e-12)

    def test_invalid_following_profile_is_rejected(self):
        with self.assertRaises(ValueError):replace(ReferenceConfig(),following_axes=(True,)*7).validate()
        with self.assertRaises(ValueError):replace(ReferenceConfig(),following_pause_rad=(.1*DEG,)*7,following_resume_rad=(.1*DEG,)*7).validate()
    def setUp(self):
        self.model=LinearOracle();self.reg=registration();self.now=1_000_000_000
        self.engine=ContinuousReference(self.model,self.reg,np.zeros(8),session='test')

    def feedback(self,now,raw=None):
        return dict(session='test',owner='openarm_left_runtime',interface='can1',generation=3,
                    timestamp_ns=now-10_000_000,qpos_rad=[0.]*8 if raw is None else list(raw))

    def event(self,now,action=None):
        e=dict(kind='hold',tick_ns=now,session='test',hardware_control=False,
               execution_eligible=False,actions_executed=0,native_action_scale=1.)
        if action is not None:e.update(kind='action_shadow',sequence=1,row=0,generation=1,
            observation_ns=now-200_000_000,received_ns=now-10_000_000,original_action=list(action))
        return e

    def test_native_metres_radians_and_gripper_dimension(self):
        x=native_targets(np.eye(4),[2,-2,.2,2,0,0,-4],self.reg)
        np.testing.assert_allclose(x['native_delta'],[.05,-.05,.01,.5,0,0])
        self.assertEqual(x['gripper_intent'],'open');self.assertEqual(x['gripper_value'],-4)

    def test_rotation_is_left_multiplied_not_euler_added(self):
        pose=np.eye(4);pose[:3,:3]=Rotation.from_euler('zy',[.7,.4]).as_matrix()
        x=native_targets(pose,[0,0,0,1,0,0,0],self.reg)
        expected=Rotation.from_rotvec([.5,0,0]).as_matrix()@pose[:3,:3]
        np.testing.assert_allclose(x['world_eef_target'][:3,:3],expected,atol=1e-12)
        self.assertGreater(np.max(np.abs(expected-pose[:3,:3]@Rotation.from_rotvec([.5,0,0]).as_matrix())),.1)

    def test_world_rotation_and_nonzero_tool_offset_roundtrip(self):
        world=np.eye(4);world[:3,:3]=Rotation.from_euler('z',np.pi/2).as_matrix();world[:3,3]=[.1,.2,.3]
        tool=np.eye(4);tool[:3,3]=[.02,.03,.04]
        tool[:3,:3]=Rotation.from_euler('x',.3).as_matrix()
        r=Registration(world,tool,np.ones(7),np.zeros(7))
        x=native_targets(np.eye(4),[1,0,0,0,0,1,0],r)
        np.testing.assert_allclose(world@x['base_tcp_target']@tool,x['world_eef_target'],atol=1e-12)
        current=world@tool
        np.testing.assert_allclose(x['world_eef_target'][:3,3]-current[:3,3],[.05,0,0],atol=1e-12)
        self.assertGreater(np.linalg.norm(x['base_tcp_target'][:3,3]),.01)

    def test_gripper_alone_never_sets_seventh_arm_joint(self):
        r=self.engine.step(self.event(self.now,[0,0,0,0,0,0,1]),self.feedback(self.now),self.now)
        np.testing.assert_allclose(r['reference_raw'],np.zeros(7),atol=1e-14)
        self.assertEqual(r['gripper_intent'],'close');self.assertFalse(r['motor8_reference_generated'])

    def test_speed_acceleration_and_reference_continuity(self):
        previous=None
        for i in range(40):
            now=self.now+i*50_000_000
            r=self.engine.step(self.event(now,[1,0,0,0,0,0,0]),self.feedback(now),now)
            if previous is not None:np.testing.assert_allclose(r['reference_start_raw'],previous['reference_raw'])
            self.assertLessEqual(max(abs(x) for x in r['reference_velocity_raw']),.25*DEG+1e-10)
            self.assertLessEqual(max(abs(x) for x in r['reference_acceleration_raw']),.25*DEG+1e-10)
            self.assertFalse(r['execution_eligible']);previous=r
        self.assertGreater(r['reference_raw'][0],0)
        self.assertTrue(r['reference_limited'])

    def test_hold_brakes_without_reference_jump(self):
        for i in range(5):
            now=self.now+i*50_000_000
            last=self.engine.step(self.event(now,[1,0,0,0,0,0,0]),self.feedback(now),now)
        now+=50_000_000
        r=self.engine.step(self.event(now),self.feedback(now),now)
        np.testing.assert_allclose(r['reference_start_raw'],last['reference_raw'])
        self.assertGreater(r['reference_raw'][0],last['reference_raw'][0])
        self.assertLess(r['reference_velocity_raw'][0],last['reference_velocity_raw'][0])

    def test_motor_sign_maps_jacobian_and_reference(self):
        sign=np.ones(7);sign[0]=-1
        engine=ContinuousReference(self.model,registration(sign),np.zeros(8),session='test')
        r=engine.step(self.event(self.now,[1,0,0,0,0,0,0]),self.feedback(self.now),self.now)
        self.assertLess(r['reference_raw'][0],0)
        self.assertGreater(sign[0]*r['reference_raw'][0],0)

    def test_expired_future_feedback_and_wrong_session_rejected(self):
        for key,value in [('timestamp_ns',self.now-101_000_000),('timestamp_ns',self.now+1),('session','other')]:
            f=self.feedback(self.now);f[key]=value
            with self.assertRaises(ValueError):self.engine.step(self.event(self.now),f,self.now)

    def test_nonfinite_actions_and_scaled_prefix_rejected(self):
        for action,scale in [([float('nan')]*7,1.),([1,0,0,0,0,0,0],.02)]:
            e=self.event(self.now,action);e['native_action_scale']=scale
            with self.assertRaises(ValueError):self.engine.step(e,self.feedback(self.now),self.now)

    def test_gap_discontinuity_does_not_silently_reset_reference(self):
        self.engine.step(self.event(self.now),self.feedback(self.now),self.now)
        saved=self.engine.reference.copy()
        later=self.now+200_000_000
        with self.assertRaises(ValueError):self.engine.step(self.event(later),self.feedback(later),later)
        np.testing.assert_array_equal(self.engine.reference,saved)

    def test_feedback_jump_cannot_bypass_acceleration_or_position_limits(self):
        raw=np.zeros(8);raw[0]=.1
        saved=self.engine.reference.copy()
        with self.assertRaises(ValueError):self.engine.step(self.event(self.now),self.feedback(self.now,raw),self.now)
        np.testing.assert_array_equal(self.engine.reference,saved)

    def test_interior_reversal_extremum_is_checked(self):
        q0=np.zeros(7);v0=np.zeros(7);v1=np.zeros(7);v0[0]=1;v1[0]=-1
        q1,low,high,accel=continuous_range(q0,v0,v1,.05)
        self.assertAlmostEqual(q1[0],0)
        self.assertAlmostEqual(high[0],.0125)


if __name__=='__main__':unittest.main()
