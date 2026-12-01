"""Offline capture regressions; the toy plants are not physical identification."""
import math,unittest
import numpy as np
from j2_bridge import J2Bridge
from j2_contract import PARAMETERS as P,Q,motion_result
from j2_progress import J2Progress
from execution_core import VectorGuard
from deployment_geometry import reviewed_path
from gripper_execution import reference_at


class CaptureTests(unittest.TestCase):
    def bridge(self,initial=None):
        q=np.zeros(8) if initial is None else initial.copy();axes=np.zeros(8,bool);axes[1]=True
        b=J2Bridge(q,q,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        b.trim_cap[1]=P['trim_cap_rad'];b.trim_step_rad[1]=P['trim_step_rad'];b.trim_deadband_rad[1]=P['trim_deadband_rad']
        return b

    def test_capture_band_is_inside_unchanged_acceptance_and_freezes_integrator(self):
        self.assertLess(P['trim_deadband_rad'],P['endpoint_tolerance_rad'])
        q=np.zeros(8);goal=q.copy();goal[1]=Q;b=self.bridge();b.trim[1]=3*Q
        b.last_desired=goal.copy();b.stable_since[1]=-2.
        for i in range(1,121):b.update(goal,np.zeros(8),i*.05,q,np.zeros(8,bool),np.zeros(8,bool))
        self.assertAlmostEqual(b.trim[1],3*Q)
        self.assertEqual(P['minimum_hold_s'],5.);self.assertEqual(P['endpoint_tolerance_rad'],2*Q)

    def test_opposing_bias_releases_immediately_at_bounded_rate(self):
        q=np.zeros(8);goal=q.copy();goal[1]=-4*Q;b=self.bridge();b.trim[1]=3*Q
        b.last_desired=goal.copy();b.stable_since[1]=-2.
        before=b.trim[1];b.update(goal,np.zeros(8),.05,q,np.zeros(8,bool),np.zeros(8,bool))
        self.assertLess(b.trim[1],before)
        self.assertAlmostEqual(before-b.trim[1],P['capture_unwind_rad_s']*.05)

    def test_pd_error_changes_with_position_without_erasing_static_compensation(self):
        q=np.zeros(8);goal=q.copy();goal[1]=Q;b=self.bridge();b.trim[1]=3*Q
        b.last_desired=goal.copy();b.stable_since[1]=-2.
        first,_=b.update(goal,np.zeros(8),.05,q,np.zeros(8,bool),np.zeros(8,bool))
        q[1]=Q;second,_=b.update(goal,np.zeros(8),.1,q,np.zeros(8,bool),np.zeros(8,bool))
        for i in range(3,20):b.update(goal,np.zeros(8),i*.05,q,np.zeros(8,bool),np.zeros(8,bool))
        self.assertAlmostEqual(b.trim[1],3*Q)
        self.assertAlmostEqual(first[1],second[1])
        self.assertAlmostEqual((first[1]-0.)-(second[1]-Q),Q)
        self.assertGreaterEqual(b.trim[1],0.)

    def test_blocked_joint_still_trips_original_fixed_progress_guard(self):
        p=J2Progress(0.);item=dict(effort_limited=False,nominal=.8)
        p.check(item,0.,4*Q,.05,1.)
        with self.assertRaisesRegex(ValueError,'motor 2'):p.check(item,0.,4*Q,2.1,1.)

    def test_quantized_stick_slip_capture_with_real_packet_limiter(self):
        # Deliberately coarse 2/3-count motion bursts challenge conditional
        # integration. This synthetic check cannot predict real J2 mechanics.
        for jump in (2,3):
            for sign in (1,-1):
                with self.subTest(jump=jump,sign=sign):self.simulate(sign,jump)

    def simulate(self,sign,jump):
        initial=np.zeros(8);initial[7]=.028;goal=initial.copy();goal[1]=sign*P['delta_rad']
        path,_=reviewed_path([initial,goal],90.);b=self.bridge(initial);q=initial.copy()
        lo=initial-.003;hi=initial+.003;lo[1]=-P['actual_envelope_rad'];hi[1]=P['actual_envelope_rad']
        guard=VectorGuard(initial,lo,hi);guard.budget[1]=P['command_budget_nm']
        progress=J2Progress(0.);limited=np.zeros(8,bool);last=initial.copy();recent=[];held=None
        for i in range(1,501):
            age=i*.05;ref=reference_at(initial,goal,age,path['duration_s']);moving=np.abs(ref-last)>1e-10
            wire,ff=b.update(ref,np.zeros(8),age,q,moving,limited)
            encoded=guard.encode_vector(wire,q,np.zeros(8),np.r_[0.,P['kp'],np.zeros(6)],np.r_[0.,P['kd'],np.zeros(6)],ff,age)
            item=encoded[1];self.assertLessEqual(abs(item['nominal']),P['command_budget_nm']+1e-10)
            progress.check(item,float(q[1]),float(ref[1]),age,float(np.sign(ref[1]-last[1])))
            # A static plant until effort exceeds its illustrative threshold.
            if abs(item['nominal'])>.85:q[1]+=math.copysign(jump*Q,item['nominal'])
            self.assertLessEqual(abs(q[1]),P['actual_envelope_rad'])
            recent.append((age,float(q[1])));recent=[r for r in recent if r[0]>=age-1.]
            result=motion_result(0.,float(goal[1]),float(q[1]),[r[1] for r in recent],0.)
            if age>=path['duration_s'] and result['passed']:
                if held is None:held=age
                if age-held>=5.:return
            else:held=None
            limited=np.asarray([e['limited'] for e in encoded]);last=ref
        self.fail('Synthetic stick-slip fixture did not complete original five-second holding')
