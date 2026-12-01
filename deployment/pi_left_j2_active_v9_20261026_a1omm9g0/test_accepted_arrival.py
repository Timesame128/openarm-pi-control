"""Regression for the measured 1.56-count plateau that v7 kept correcting."""
import unittest
import numpy as np
from j2_bridge import J2Bridge
from j2_contract import PARAMETERS as P,Q,motion_result
from j2_progress import J2Progress


class AcceptedArrivalTests(unittest.TestCase):
    def test_originally_qualified_plateau_does_not_keep_accumulating_trim(self):
        for sign in (1,-1):
            actual=np.zeros(8);goal=actual.copy();goal[1]=P['delta_rad'];actual[1]=goal[1]+sign*1.562*Q
            axes=np.zeros(8,bool);axes[1]=True
            bridge=J2Bridge(actual,actual,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
            bridge.trim_deadband_rad[1]=P['trim_deadband_rad'];bridge.last_desired=goal.copy();bridge.stable_since[1]=-2.
            for i in range(1,121):
                bridge.update(goal,np.zeros(8),i*.05,actual,np.zeros(8,bool),np.zeros(8,bool))
                self.assertTrue(motion_result(0.,goal[1],actual[1],[actual[1]]*20,0.)['passed'])
                self.assertEqual(bridge.trim[1],0.)
        self.assertLess(P['trim_deadband_rad'],P['endpoint_tolerance_rad'])
        self.assertEqual(P['endpoint_tolerance_rad'],2*Q);self.assertEqual(P['minimum_hold_s'],5.)

    def test_high_effort_exact_original_boundary_does_not_get_hold_exception(self):
        p=J2Progress(0.);item=dict(effort_limited=False,nominal=.8)
        p.check(item,0.,2*Q,.05,1.)
        with self.assertRaisesRegex(ValueError,'motor 2'):p.check(item,0.,2*Q,2.1,1.)
