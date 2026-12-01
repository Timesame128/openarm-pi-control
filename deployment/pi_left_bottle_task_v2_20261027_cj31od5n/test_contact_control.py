import math
import unittest

import numpy as np

from registered_calibration import RegisteredCalibration
from contact_control import (BottleContact, ContactStop, Profile, UnloadProfile,
                             apply_motor8_only, verify_alignment)


NOW = 1_000_000_000


def evidence(**changes):
    value = dict(target_id='red_capped_empty_bottle', session='offline_fixture',
                 generation=1, arms_held=True, target_between_fingers_verified=True,
                 local_scene_clear_verified=True, diameter_m=.065,
                 source='operator_confirmed', observed_at_ns=NOW)
    value.update(changes)
    return value


class ContactTests(unittest.TestCase):
    def setUp(self):
        self.mapping = RegisteredCalibration().mapping
        self.start = self.mapping.motor_for_aperture(.090)

    def make(self, **gate_changes):
        return BottleContact(self.mapping, self.start, evidence(**gate_changes),
                             NOW, 'offline_fixture', 1)

    def sample(self, driver, age=.05, q=None, velocity=0., torque=0., nominal=0., **changes):
        args = dict(feedback_age_s=.02, motor_enabled=True, arms_held=True)
        args.update(changes)
        return driver.step(age, self.start if q is None else q,
                           velocity, torque, nominal, **args)

    def test_cloud_close_is_not_grasp_alignment(self):
        for change in ({'target_between_fingers_verified':False},
                       {'source':'cloud_close_sign'}, {'session':'another_session'},
                       {'generation':0}, {'diameter_m':.20},
                       {'local_scene_clear_verified':False}):
            with self.subTest(change=change), self.assertRaises(ContactStop):
                self.make(**change)

    def test_expired_or_future_alignment_cannot_start(self):
        for stamp in (NOW-600_000_001, NOW+1):
            with self.subTest(stamp=stamp), self.assertRaises(ContactStop):
                self.make(observed_at_ns=stamp)

    def test_numeric_placeholders_cannot_authorize_alignment(self):
        for change in ({'target_between_fingers_verified':1},{'arms_held':1},
                       {'generation':True}):
            with self.subTest(change=change),self.assertRaises(ContactStop):
                self.make(**change)

    def test_full_open_and_closed_need_reviewed_preshape(self):
        for q in (self.mapping.open, self.mapping.closed):
            with self.assertRaises(ContactStop):
                BottleContact(self.mapping,q,evidence(),NOW,'offline_fixture',1)

    def test_stale_feedback_stops_and_fault_latches(self):
        driver=self.make()
        with self.assertRaises(ContactStop):
            self.sample(driver,feedback_age_s=.100001)
        with self.assertRaises(ContactStop):
            self.sample(driver,age=.1)

    def test_cycle_gap_and_nonfinite_stop(self):
        for age,q in ((.100001,self.start),(.05,float('nan'))):
            with self.assertRaises(ContactStop):
                self.sample(self.make(),age=age,q=q)

    def test_arm_motion_disabled_motor_and_overload_stop(self):
        for change in ({'arms_held':False},{'motor_enabled':False},
                       {'torque':.351},{'nominal':.2001},{'velocity':.51}):
            with self.subTest(change=change), self.assertRaises(ContactStop):
                self.sample(self.make(),**change)

    def test_stall_without_load_is_not_contact(self):
        driver=self.make()
        # A stuck encoder near65mm has no closing current; never qualify it.
        q=self.mapping.motor_for_aperture(.065)
        for i in range(1,401):
            age=i*.05
            try:out=self.sample(driver,age=age,q=q)
            except ContactStop:break
            self.assertFalse(out['contact_candidate'])
        self.assertIsNone(driver.anchor)

    def test_unloading_preserves_reference_speed_and_acceleration(self):
        p=Profile()
        trajectory=UnloadProfile(.36,-.009,.370,p)
        t=np.arange(0,trajectory.duration+.002,.001)
        q=np.array([trajectory.at(x) for x in t])
        velocity=np.diff(q)/.001
        acceleration=np.diff(velocity)/.001
        self.assertAlmostEqual(trajectory.at(0),.36)
        self.assertAlmostEqual(trajectory.at(trajectory.duration+.1),.370)
        self.assertLess(velocity[0],-.0089)
        self.assertLessEqual(np.max(np.abs(velocity)),p.closing_speed_rad_s+1e-8)
        self.assertLessEqual(np.max(np.abs(acceleration)),p.acceleration_rad_s2+1e-7)

    def test_motor8_adapter_cannot_change_arm_vectors(self):
        original=[list(range(8)),[20.]*8,[.1]*8,[0.]*8]
        decision=self.sample(self.make())
        output=apply_motor8_only(*original,decision)
        for before,after in zip(original,output):
            self.assertEqual(before[:7],after[:7])
        self.assertEqual(original[0],list(range(8)))
        self.assertFalse(decision['qualified_endpoint_hold'])
        self.assertFalse(decision['reset_progress_history'])
        self.assertFalse(decision['lift_authorized'])


def encoded_contact_fixture(*,obstacle=True,after_hold=None):
    """Ideal hard contact fixture, real SDK encoding; no OpenArm/socket creation.

    This verifies packet budgets and the existing progress guard. It is not a
    validated bottle force/compliance model or physical grasp qualification.
    """
    from execution_core import VectorGuard, KP, KD
    from gripper_execution import endpoint_profile
    mapping=RegisteredCalibration().mapping
    start=mapping.motor_for_aperture(.090)
    driver=BottleContact(mapping,start,evidence(),NOW,'offline_fixture',1)
    home=np.array([-.0143,.00019074,.00439,.06428,.0124,-.00324,.21572,start])
    lower=home-.002;upper=home+.002
    lower[7]=mapping.closed;upper[7]=mapping.open
    guard=VectorGuard(home,lower,upper,profile='supervised_j4_3p5nm_j2_1p5nm_v1',
                      gripper_execution=endpoint_profile(mapping))
    actual=home.copy();previous_q=start;previous=None;previous_ref=None
    contact=mapping.motor_for_aperture(.065)
    rows=[];stop=None
    for index in range(1,1801):
        age=index*.05
        if previous is not None:
            proposed=previous['q']+previous['ff']/max(previous['kp'],1.)
            actual[7]=max(contact,proposed) if obstacle else proposed
        v=np.zeros(8);v[7]=(actual[7]-previous_q)/.05
        previous_q=actual[7]
        measured=(0. if previous is None else previous['kp']*(previous['q']-actual[7])+
                  previous['kd']*(previous['v']-v[7])+previous['ff'])
        nominal=0. if previous is None else previous['nominal']
        if after_hold == 'loss' and driver.hold_qualified:
            actual[7]=mapping.motor_for_aperture(.050)
        try:
            decision=driver.step(age,actual[7],v[7],measured,nominal,
                                 feedback_age_s=.02,motor_enabled=True,arms_held=True)
            refs,kps,kds,ffs=apply_motor8_only(home,KP,KD,np.zeros(8),decision)
            guard.feedback_ok(dict(qpos_rad=actual,qvel_rad_s=v,
                                   qtorque_nm=np.r_[np.zeros(7),measured],
                                   motor_status_codes=[1]*8),refs)
            packet=guard.encode_vector(refs,actual,v,kps,kds,ffs,age)
            direction=np.zeros(8)
            if previous_ref is not None:direction[7]=np.sign(refs[7]-previous_ref)
            # No endpoint exception and no reset, including contact transfer.
            guard.check_progress(packet,actual,refs,age,np.zeros(8,bool),direction,
                                 qualified_gripper_hold=False)
            previous=packet[7];previous_ref=refs[7]
            rows.append(dict(age_s=age,phase=decision['phase'],q=actual[7],
                             reference=refs[7],encoded_q=packet[7]['q'],
                             nominal_nm=packet[7]['nominal'],torque_nm=measured,
                             hold_qualified=decision['low_output_hold_qualified']))
            if driver.hold_qualified and after_hold is None:break
        except (ContactStop,ValueError) as exc:
            stop=str(exc);break
    return dict(rows=rows,stop=stop,peak_nominal_nm=float(guard.peak_nominal[7]),
                hold_qualified=driver.hold_qualified,driver=driver)


class EncodingTests(unittest.TestCase):
    def test_hard_contact_qualifies_with_unmodified_guard(self):
        result=encoded_contact_fixture()
        self.assertIsNone(result['stop'])
        self.assertTrue(result['hold_qualified'])
        self.assertLessEqual(result['peak_nominal_nm'],.2+1e-9)
        self.assertIn('unloading',{x['phase'] for x in result['rows']})

    def test_no_object_never_qualifies(self):
        result=encoded_contact_fixture(obstacle=False)
        self.assertFalse(result['hold_qualified'])
        self.assertIsNotNone(result['stop'])

    def test_contact_loss_stops(self):
        result=encoded_contact_fixture(after_hold='loss')
        self.assertFalse(result['hold_qualified'])
        self.assertIsNotNone(result['stop'])

    def test_qualified_hold_deadline_cannot_renew(self):
        result=encoded_contact_fixture(after_hold='deadline')
        self.assertIn('not renewable',result['stop'])
        self.assertFalse(result['hold_qualified'])

    def test_entire_contact_transition_keeps_speed_and_acceleration(self):
        result=encoded_contact_fixture()
        q=np.array([x['reference'] for x in result['rows']])
        self.assertLessEqual(float(np.max(np.abs(np.diff(q)/.05))),.01+1e-8)
        self.assertLessEqual(float(np.max(np.abs(np.diff(q,2)/.05**2))),.05+1e-7)

    def test_static_high_effort_still_trips_original_guard(self):
        from execution_core import VectorGuard
        from gripper_execution import endpoint_profile
        mapping=RegisteredCalibration().mapping
        q=np.zeros(8);q[7]=mapping.motor_for_aperture(.065)
        guard=VectorGuard(q,q-.05,q+.05,gripper_execution=endpoint_profile(mapping))
        packets=[dict(nominal=0.,effort_limited=False) for _ in range(8)]
        packets[7]=dict(nominal=-.16,effort_limited=False)
        goal=q.copy();goal[7]-=.01
        with self.assertRaisesRegex(ValueError,'motor 8'):
            for i in range(1,46):
                guard.check_progress(packets,q,goal,i*.05,np.zeros(8,bool),
                                     qualified_gripper_hold=False)
