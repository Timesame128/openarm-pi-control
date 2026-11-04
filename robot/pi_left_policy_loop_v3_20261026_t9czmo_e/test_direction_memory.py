"""Direction-specific learned support and independent obstruction fixtures."""
import unittest
import numpy as np
from deployment_bridge import DeploymentBridge,progress_axes,reference_motion_axes
from execution_core import VectorGuard,KP,KD,DEG,J4_35_PROFILE

Q=25/65535

class DirectionMemoryTests(unittest.TestCase):
    def test_cache_requires_two_counts_of_real_progress_and_no_limiter(self):
        zero=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
        for displacement,limited,expected in ((0.,False,False),(Q,False,False),(2*Q,True,False),(2*Q,False,True)):
            b=DeploymentBridge(zero,zero,zero,zero,8.,trim_axes=axes);b.trim[3]=.4*DEG
            b.update(zero,zero,8.05,zero,np.zeros(8,bool),np.repeat(limited,8))
            actual=zero.copy();actual[3]=displacement
            b.last_age=8.8;b.stable_since[:]=8.8
            b.update(actual,zero,8.85,actual,np.zeros(8,bool),np.repeat(limited,8))
            self.assertEqual(b.directional_trim[1,3]>0,expected)

    def test_small_policy_moves_and_unlearned_directions_do_not_restore_bias(self):
        q=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
        b=DeploymentBridge(q,q,q,q,8.,trim_axes=axes);b.directional_trim[1,3]=.5*DEG
        delta=q.copy();delta[3]=.5*DEG;b.begin_motion(delta)
        self.assertEqual(b.travel_direction[3],0.)
        delta[3]=3*DEG;b.begin_motion(delta);self.assertEqual(b.travel_direction[3],1.)
        b.end_motion();self.assertFalse(np.any(b.travel_direction))

    def simulate(self,cache,breakaway):
        initial=np.zeros(8);initial[3]=29.32108*DEG;actual=initial.copy();goal=initial.copy();goal[3]+=2.84*DEG
        gravity=np.zeros(8);gravity[3]=1.6;ff=np.zeros(8);ff[3]=.9279
        wire=initial.copy();wire[3]+=(1.15-ff[3])/KP[3]
        axes=np.zeros(8,bool);axes[3]=True
        b=DeploymentBridge(initial,wire,gravity,ff,8.,trim_axes=axes)
        b.trim[3]=-.18*DEG;b.directional_trim[1,3]=cache*DEG;b.begin_motion(goal-initial)
        b.stable_since[:]=6.;b.quiet_since[:]=6.;b.quiet_anchor[:]=initial
        guard=VectorGuard(initial,np.repeat(-2.,8),np.repeat(2.,8),profile=J4_35_PROFILE)
        limited=np.zeros(8,bool);error=None;max_slew=0.;previous=b.trim[3]
        for elapsed in np.arange(.05,12.05,.05):
            age=8.+float(elapsed);u=min(1.,elapsed/22.);blend=10*u**3-15*u**4+6*u**5
            desired=initial+blend*(goal-initial)
            moving=reference_motion_axes(goal,desired,initial)
            target,applied=b.update(desired,gravity,age,actual,moving,limited)
            max_slew=max(max_slew,abs(b.trim[3]-previous));previous=b.trim[3]
            commands=guard.encode_vector(target,actual,np.zeros(8),KP,KD,applied,age)
            limited=np.array([c['limited'] for c in commands])
            try:guard.check_progress(commands,actual,desired,age,progress_axes(axes,moving,desired,actual),np.where(moving,np.sign(goal-initial),0.))
            except ValueError as exc:error=str(exc);break
            # Independent assumed friction threshold; not hardware identification.
            if commands[3]['nominal']>breakaway and actual[3]<desired[3]:actual[3]+=Q
            if actual[3]-initial[3]>=2*Q-1e-12:break
        return actual[3]-initial[3],error,guard.peak_nominal[3],max_slew

    def test_recorded_wrong_bias_can_restore_previously_measured_support_within_same_budget(self):
        motion,error,_,_=self.simulate(0.,3.05)
        self.assertEqual(motion,0.);self.assertIn('High effort',error)
        motion,error,peak,slew=self.simulate(.50057,3.05)
        self.assertGreaterEqual(motion,2*Q-1e-12);self.assertIsNone(error)
        self.assertLessEqual(peak,3.5);self.assertLessEqual(slew,.5*DEG*.05+1e-10)

    def test_same_original_stop_still_rejects_obstruction_above_budget(self):
        motion,error,peak,_=self.simulate(.50057,4.)
        self.assertEqual(motion,0.);self.assertIn('High effort',error);self.assertLessEqual(peak,3.5)

if __name__=='__main__':unittest.main()
