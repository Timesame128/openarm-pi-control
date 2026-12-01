import unittest
import numpy as np
from j2_bridge import J2Bridge
from j2_contract import PARAMETERS as P,Q


class StaticBiasTests(unittest.TestCase):
    def test_one_count_boundary_jitter_does_not_erase_required_load_bias(self):
        goal=np.zeros(8);goal[1]=P['delta_rad'];q=goal.copy();q[1]+=1.562*Q
        axes=np.zeros(8,bool);axes[1]=True;b=J2Bridge(q,q,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        b.last_desired=goal.copy();b.stable_since[1]=-2.;b.trim_deadband_rad[1]=P['trim_deadband_rad']
        b.trim_cap[1]=P['trim_cap_rad'];b.trim_step_rad[1]=P['trim_step_rad'];b.trim[1]=-.0007
        for i in range(1,121):
            q[1]=goal[1]+(1.562+(i%2))*Q;before=b.trim[1]
            b.update(goal,np.zeros(8),i*.05,q,np.zeros(8,bool),np.zeros(8,bool))
            self.assertLessEqual(b.trim[1],before+1e-12)
            self.assertLessEqual(abs(b.trim[1]),P['trim_cap_rad'])

    def test_new_route_still_releases_old_compensation_at_original_bound(self):
        q=np.zeros(8);axes=np.zeros(8,bool);axes[1]=True
        b=J2Bridge(q,q,np.zeros(8),np.zeros(8),0.,trim_axes=axes);b.trim[1]=.001
        goal=q.copy();goal[1]=.001
        b.update(goal,np.zeros(8),.05,q,axes,np.zeros(8,bool))
        self.assertAlmostEqual(b.trim[1],.001-P['capture_unwind_rad_s']*.05)
