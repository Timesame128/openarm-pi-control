import unittest
import numpy as np
from deployment_bridge import DeploymentBridge
from execution_core import DEG,KP,KD,VectorGuard,J4_35_PROFILE

class HoldReleaseTests(unittest.TestCase):
    def test_recorded_opposite_hold_error_releases_bias_before_original_stall_deadline(self):
        q=np.zeros(8);goal=q.copy();goal[3]=-.186*DEG
        axes=np.zeros(8,bool);axes[3]=True
        b=DeploymentBridge(q,q,q,q,8.,trim_axes=axes);b.trim[3]=.49091350088778424*DEG
        b.last_desired=goal.copy();b.stable_since[3]=6.;b.quiet_since[3]=6.;b.quiet_anchor[3]=0.
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_35_PROFILE)
        previous=b.trim[3]
        for age in np.arange(8.05,9.051,.05):
            wire,ff=b.update(goal,q,float(age),q,np.zeros(8,bool))
            self.assertLessEqual(abs(b.trim[3]-previous),.5*DEG*.05+1e-12)
            self.assertLessEqual(b.trim[3],previous+1e-12)
            guard.encode_vector(wire,q,q,KP,KD,ff,float(age));previous=b.trim[3]
        self.assertAlmostEqual(b.trim[3],0.);self.assertLessEqual(guard.peak_nominal[3],3.5)
    def test_accepted_hold_preserves_existing_support_bias(self):
        q=np.zeros(8);goal=q.copy();goal[3]=-.05*DEG;axes=np.zeros(8,bool);axes[3]=True
        b=DeploymentBridge(q,q,q,q,8.,trim_axes=axes);b.trim[3]=.49*DEG;b.last_desired=goal.copy()
        for age in np.arange(8.05,10.05,.05):b.update(goal,q,float(age),q,np.zeros(8,bool))
        self.assertAlmostEqual(b.trim[3],.49*DEG)

if __name__=='__main__':unittest.main()
