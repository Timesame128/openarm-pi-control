import unittest
import numpy as np
from deployment_bridge import DeploymentBridge
from execution_core import VectorGuard,KP,KD,DEG,J4_35_PROFILE

class J6TrimTests(unittest.TestCase):
    def simulate(self,cap):
        actual=np.zeros(8);actual[5]=-23.966133453915774*DEG
        goal=actual.copy();goal[5]=-24.0896418275776*DEG
        axes=np.zeros(8,bool);axes[5]=True;zero=np.zeros(8)
        wire=actual.copy();wire[5]+=(-.36273117115414993/KP[5])-(goal[5]-actual[5])+.6*DEG
        b=DeploymentBridge(actual,wire,zero,zero,8.,trim_axes=axes);b.trim_cap[5]=cap*DEG;b.trim[5]=-.6*DEG
        b.last_desired=goal.copy();b.stable_since[5]=6.;b.quiet_since[5]=6.;b.quiet_anchor[5]=actual[5]
        guard=VectorGuard(actual,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_35_PROFILE)
        limited=np.zeros(8,bool)
        for age in np.arange(8.05,18.05,.05):
            desired,ff=b.update(goal,zero,float(age),actual,np.zeros(8,bool),limited)
            encoded=guard.encode_vector(desired,actual,zero,KP,KD,ff,float(age));limited=np.array([e['limited'] for e in encoded])
            # Independent assumed 0.38 Nm breakaway, not identified hardware.
            if encoded[5]['nominal']<-.38 and actual[5]>goal[5]:actual[5]-=25/65535
        return abs(actual[5]-goal[5]),guard.peak_nominal[5]
    def test_recorded_one_count_residual_can_move_with_same_point_six_nm_cap(self):
        old,_=self.simulate(.6);new,peak=self.simulate(.7)
        self.assertGreater(old,.002);self.assertLessEqual(new,.002);self.assertLessEqual(peak,.6)

if __name__=='__main__':unittest.main()
