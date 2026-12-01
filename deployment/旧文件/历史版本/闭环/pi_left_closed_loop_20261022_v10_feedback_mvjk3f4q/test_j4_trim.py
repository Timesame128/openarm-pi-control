"""Recorded saturation budget and a separate assumed breakaway fixture."""
import unittest
import numpy as np
from deployment_bridge import DeploymentBridge,progress_axes
from execution_core import VectorGuard,KP,KD,DEG,J4_35_PROFILE

class J4TrimTests(unittest.TestCase):
    def simulate(self,cap,breakaway):
        actual=np.zeros(8);actual[3]=29.1243710235685*DEG;goal=actual.copy();goal[3]=29.27721311143099*DEG
        axes=np.zeros(8,bool);axes[3]=True;gravity=np.zeros(8);gravity[3]=1.6
        ff=np.zeros(8);ff[3]=.91869
        wire=actual.copy();wire[3]+=(2.866245506483203-ff[3])/KP[3]-(goal[3]-actual[3])-.4*DEG
        bridge=DeploymentBridge(actual,wire,gravity,ff,8.,trim_axes=axes);bridge.trim_cap[3]=cap*DEG;bridge.trim[3]=.4*DEG
        bridge.stable_since[3]=6.;bridge.quiet_since[3]=6.;bridge.quiet_anchor[3]=actual[3];bridge.last_trim_update[3]=7.7
        guard=VectorGuard(actual,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_35_PROFILE)
        initial=actual.copy();limited=np.zeros(8,bool);error=None
        for age in np.arange(8.05,13.05,.05):
            target,applied=bridge.update(goal,gravity,float(age),actual,np.zeros(8,bool),limited)
            commands=guard.encode_vector(target,actual,np.zeros(8),KP,KD,applied,float(age))
            limited=np.array([c['limited'] for c in commands])
            try:guard.check_progress(commands,actual,goal,float(age),progress_axes(axes,False,goal,actual))
            except ValueError as exc:error=str(exc);break
            if commands[3]['nominal']>breakaway and actual[3]<goal[3]:actual[3]+=min(.01*DEG,goal[3]-actual[3])
        return actual[3]-initial[3],error,guard.peak_nominal[3]
    def test_recorded_cap_has_no_room_but_new_cap_can_use_previously_approved_budget(self):
        old_motion,old_error,old_peak=self.simulate(.4,3.05)
        motion,error,peak=self.simulate(.6,3.05)
        self.assertEqual(old_motion,0.);self.assertIn('High effort',old_error)
        self.assertGreaterEqual(motion,2*25/65535);self.assertIsNone(error)
        self.assertLessEqual(peak,3.5);self.assertLess(old_peak,3.05)
    def test_obstruction_above_same_budget_still_triggers_original_stop(self):
        motion,error,peak=self.simulate(.6,4.)
        self.assertEqual(motion,0.);self.assertIn('High effort',error);self.assertLessEqual(peak,3.5)

if __name__=='__main__':unittest.main()
