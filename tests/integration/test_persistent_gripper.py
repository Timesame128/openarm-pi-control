"""P0.5 软件状态/SDK集成回归。理想反馈是故障注入夹具，绝非真机证据。"""
import copy
import unittest

import numpy as np

import test_controller as legacy
from openarm_control.servo.encode_only import EncodeOnlyOwner
from openarm_control.servo.persistent_gripper import PersistentGripper

NS=1_000_000_000


class PersistentCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        legacy.EncodingCases.setUpClass()
        cls.modules=legacy.EncodingCases.modules;cls.seed=legacy.EncodingCases.seed
        cls.model=legacy.EncodingCases.model

    @classmethod
    def tearDownClass(cls):legacy.EncodingCases.tearDownClass()

    def driver(self,start=.4):return PersistentGripper(self.modules,start,NS,'fixture')

    def sample(self,g,step,value=None,seq=None):
        now=g.start_ns+step*50_000_000
        return dict(source_kind='hold' if value is None else 'action_shadow',session=g.session,
            sequence=step if seq is None else seq,row=0,observation_generation=1,
            observation_ns=now-10_000_000,sampled_ns=now,published_ns=now,
            gripper_value=value,q=np.array(self.seed['desired'][:7]),velocity=np.zeros(7))

    def tick(self,g,step,value=None,actual=None,velocity=None):
        return g.step(self.sample(g,step,value),g.reference if actual is None else actual,
                      g.velocity if velocity is None else velocity)

    def test_sign_zero_is_not_motor7(self):
        for value,intent in [(1.,'close'),(-1.,'open'),(0.,'hold'),(1e-7,'hold')]:
            g=self.driver();r=self.tick(g,0,value)
            self.assertEqual(r['intent'],intent)
            self.assertEqual(r['path_starts'],int(intent!='hold'))

    def test_700ms_intent_is_admitted_with_original_timestamp(self):
        g=self.driver();sample=self.sample(g,0,1.);sample['observation_ns']=NS-700_000_000
        result=g.step(sample,.4,0.)
        self.assertEqual(result['intent'],'close');self.assertEqual(sample['observation_ns'],NS-700_000_000)

    def test_identical_fresh_rows_do_not_restart_or_renew(self):
        g=self.driver();first=self.tick(g,0,1.);clock=g.control.clock
        for step in range(1,101):r=self.tick(g,step,1.)
        self.assertEqual(r['path_starts'],1);self.assertIs(g.control.clock,clock)
        self.assertEqual(r['transaction_origin'],first['transaction_origin'])
        self.assertEqual(r['transaction_deadline_ns'],first['transaction_deadline_ns'])
        self.assertEqual(r['repeated_intents'],100)
        self.assertLess(g.reference,.4)

    def test_missing_rows_continue_accepted_bounded_transaction(self):
        g=self.driver();self.tick(g,0,-1.)
        for step in range(1,31):self.tick(g,step)
        self.assertGreater(g.reference,.4);self.assertEqual(g.path_starts,1)

    def test_same_row_dedup_and_payload_mutation_rejected(self):
        g=self.driver();s=self.sample(g,0,-1.);g.step(s,.4,0.)
        s['sampled_ns']+=50_000_000;g.step(s,.4,0.)
        self.assertEqual(g.fresh_rows,1)
        s['sampled_ns']+=50_000_000;s['gripper_value']=1.
        with self.assertRaisesRegex(ValueError,'changed'):g.step(s,.4,0.)
        with self.assertRaises(RuntimeError):self.tick(g,3,-1.)

    def test_stale_foreign_and_reordered_intents_rejected(self):
        for field,value in [('observation_ns',NS-901_000_000),('session','foreign'),
                            ('observation_generation',None),('gripper_value',float('nan'))]:
            g=self.driver();s=self.sample(g,0,1.);s[field]=value
            with self.assertRaises(ValueError):g.step(s,.4,0.)
        g=self.driver();self.tick(g,0,1.)
        s=self.sample(g,1,-1.);s['observation_generation']=0
        with self.assertRaises(ValueError):g.step(s,.4,0.)
        g=self.driver();s=self.sample(g,0,1.,seq=20);g.step(s,.4,0.)
        s=self.sample(g,1,-1.,seq=19);s['observation_generation']=2
        with self.assertRaisesRegex(ValueError,'out-of-order'):g.step(s,.4,0.)

    def test_suppressed_local_hold_is_not_explicit_zero(self):
        g=self.driver();self.tick(g,0,-1.)
        s=self.sample(g,1);s['gripper_value']=0.;s['source_suppression_reason']='late'
        r=g.step(s,.4,0.)
        self.assertEqual(r['intent'],'open');self.assertEqual(r['path_starts'],1)

    def test_zero_brakes_to_commanded_reference_not_measured_q(self):
        g=self.driver();self.tick(g,0,-1.)
        for step in range(1,41):self.tick(g,step)
        before=g.reference
        r=self.tick(g,41,0.,actual=before-.005)
        self.assertEqual(r['phase'],'braking')
        for step in range(42,65):r=self.tick(g,step)
        stopped=g.reference
        self.assertEqual(r['phase'],'interior_hold');self.assertEqual(g.velocity,0.)
        self.assertGreater(stopped,before)
        for step in range(65,75):self.tick(g,step,0.)
        self.assertEqual(g.reference,stopped);self.assertFalse(g.last['qualified_endpoint_hold'])

    def test_reverse_is_continuous_and_preserves_original_deadline(self):
        g=self.driver();self.tick(g,0,-1.);deadline=g.deadline_ns
        previous=g.reference;old_v=0.;changes=0
        for step in range(1,160):
            r=self.tick(g,step,1. if step>=40 else -1.)
            self.assertLessEqual(abs(g.reference-previous),.025*.05+1e-10)
            self.assertLessEqual(abs(g.velocity-old_v),.05*.05+1e-9)
            if r['path_starts']==2:changes+=1
            previous=g.reference;old_v=g.velocity
        self.assertGreater(changes,0);self.assertLess(g.velocity,0.)
        self.assertEqual(g.deadline_ns,deadline);self.assertEqual(g.path_starts,2)

    def test_already_at_endpoint_repeats_cannot_renew_eight_seconds(self):
        g=self.driver(self.modules['plan']['gripper_execution']['open_rad'])
        self.tick(g,0,-1.)
        with self.assertRaisesRegex(ValueError,'8s'):
            for step in range(1,190):self.tick(g,step,-1.)
        self.assertEqual(g.path_starts,1)

    def test_no_motion_deadline_renewal_by_repeats(self):
        g=self.driver();self.tick(g,0,1.);g.deadline_ns=g.start_ns+100_000_000
        self.tick(g,1,1.);self.tick(g,2,1.)
        with self.assertRaisesRegex(ValueError,'90second'):self.tick(g,3,1.)

    def test_completed_task_move_retires_deadline_before_long_positioning_hold(self):
        g=self.driver();g.begin_local_move(.45,NS,.4,'task_preshape_fixture')
        for step in range(1,1800):
            result=self.tick(g,step)
            if result['local_move_complete']:break
        self.assertTrue(result['local_move_complete']);self.assertIsNotNone(g.deadline_ns)
        g.request_local_hold('positioning_after_completed_preshape')
        self.assertIsNone(g.deadline_ns)
        for i in range(step+1,step+2001):result=self.tick(g,i)
        self.assertEqual(result['phase'],'interior_hold');self.assertIsNone(result['transaction_deadline_ns'])
        self.assertFalse(result['qualified_endpoint_hold'])

    def test_hold_does_not_retire_unfinished_local_or_policy_motion_deadline(self):
        for local in (True,False):
            g=self.driver()
            if local:g.begin_local_move(.6,NS,.4,'unfinished_task_preshape')
            else:self.tick(g,0,-1.)
            g.deadline_ns=NS+100_000_000
            g.request_local_hold('stop_unfinished_motion')
            self.assertEqual(g.deadline_ns,NS+100_000_000)
            self.tick(g,1);self.tick(g,2)
            with self.assertRaisesRegex(ValueError,'90second'):self.tick(g,3)

    def test_clock_gap_and_duplicate_tick_fault_latched(self):
        for step in (0,3):
            g=self.driver();self.tick(g,0)
            with self.assertRaisesRegex(ValueError,'100ms'):self.tick(g,step)
            with self.assertRaises(RuntimeError):self.tick(g,4)

    def test_contact_mode_is_not_empty_endpoint_arrival(self):
        with self.assertRaisesRegex(ValueError,'contact supervisor'):
            PersistentGripper(self.modules,.4,NS,'fixture',mode='bottle_contact')
        g=self.driver();r=self.tick(g,0,1.,actual=.39)
        self.assertFalse(r['qualified_endpoint_hold']);self.assertFalse(r['contact_qualified'])

    def owner(self):
        row=copy.deepcopy(self.seed)
        # 人工理想反馈仅给离线夹具用，不能写回原始实测日志。
        row['feedback']['qpos_rad']=list(row['desired'])
        row['feedback']['qvel_rad_s']=[0.]*8;row['feedback']['qtorque_nm']=[0.]*8
        o=EncodeOnlyOwner(self.modules,self.model,row,row['desired'][:7],legacy.ZeroGravity(),
                          persistent_gripper=True)
        return o,row

    def owner_tick(self,o,row,step,value=None,track=True):
        now=o.start_ns+step*50_000_000;r=copy.deepcopy(row)
        r['timestamp_ns']=now;r['feedback']['timestamp_ns']=now-10_000_000
        r['feedback']['axis_timestamp_ns']=[now-10_000_000]*8
        if track:r['feedback']['qpos_rad'][7]=o.gripper.reference;r['feedback']['qvel_rad_s'][7]=o.gripper.velocity
        s=self.sample(o.gripper,step,value);s['q']=np.array(row['desired'][:7])
        return o.encode(s,r)

    def test_same_encoding_chain_gripper_selected_and_arm_bytes_unchanged(self):
        a,row=self.owner();b=EncodeOnlyOwner(self.modules,self.model,row,row['desired'][:7],legacy.ZeroGravity())
        for step in range(20):
            sa=self.sample(a.gripper,step,-1.);rr=copy.deepcopy(row)
            rr['timestamp_ns']=a.start_ns+step*50_000_000
            rr['feedback']['timestamp_ns']=rr['timestamp_ns']-10_000_000
            ar=a.encode(sa,rr);br=b.encode(sa,rr)
            self.assertEqual([p['payload_hex'] for p in ar['packets'][:7]],
                             [p['payload_hex'] for p in br['packets'][:7]])
            self.assertTrue(ar['motor8_control_integrated'])
            self.assertTrue(ar['packets'][7]['selected_for_gripper_audit'])
            self.assertEqual(ar['frames_transmitted'],0)

    def test_full_close_open_close_ideal_fixture_sdk_limits(self):
        o,row=self.owner();action=1.;completed=[];old_ref=o.gripper.reference;old_v=0.
        peak_nm=peak_v=peak_a=peak_kp=0.;endpoints=[]
        for step in range(4000):
            r=self.owner_tick(o,row,step,action);g=r['persistent_gripper'];p=r['packets'][7]
            self.assertLessEqual(abs(p['nominal_nm']),.2+1e-9)
            self.assertLessEqual(p['decoded_kp'],30.+1e-9)
            self.assertLessEqual(abs(g['reference_velocity_rad_s']),.025+1e-10)
            self.assertLessEqual(abs(g['reference_velocity_rad_s']-old_v),.05*.05+1e-9)
            self.assertLessEqual(abs(g['reference_rad']-old_ref),.025*.05+1e-9)
            peak_nm=max(peak_nm,abs(p['nominal_nm']));peak_v=max(peak_v,abs(g['reference_velocity_rad_s']))
            peak_a=max(peak_a,abs(g['reference_velocity_rad_s']-old_v)/.05)
            peak_kp=max(peak_kp,p['decoded_kp'])
            old_ref=g['reference_rad'];old_v=g['reference_velocity_rad_s']
            if g['endpoint_complete']:
                completed.append(g['intent'])
                endpoints.append(dict(intent=g['intent'],reference_rad=g['reference_rad'],fixture_time_s=step*.05))
                if len(completed)==3:break
                action=-action
        self.assertEqual(completed,['close','open','close'])
        self.assertEqual(o.gripper.path_starts,3)
        type(self).full_stroke_fixture_metrics=dict(feedback_kind='synthetic_ideal_one_tick_lag_not_physical',
            encoded_vectors=step+1,peak_motor8_nominal_nm=peak_nm,peak_velocity_rad_s=peak_v,
            peak_velocity_difference_over_dt_rad_s2=peak_a,peak_decoded_kp=peak_kp,
            endpoints=endpoints,path_starts=o.gripper.path_starts,
            hardware_io_attempts=list(legacy.EncodingCases.attempts))

    def test_gripper_arrival_exception_cannot_skip_arm_progress(self):
        o,row=self.owner();q=np.array(row['feedback']['qpos_rad']);desired=q.copy();desired[3]+=.001
        items=[dict(nominal=0.,effort_limited=False) for _ in range(8)];items[3]['nominal']=2.
        axes=np.zeros(8,bool);axes[3]=True;direction=np.zeros(8);direction[3]=1.
        o.guard.check_progress(items,q,desired,0.,axes,direction,qualified_gripper_hold=True)
        with self.assertRaisesRegex(ValueError,'motor 4'):
            o.guard.check_progress(items,q,desired,2.1,axes,direction,qualified_gripper_hold=True)

    def test_effort_slowdown_retains_acceleration_limit(self):
        g=self.driver();self.tick(g,0,-1.);old_v=0.;slowed=False
        for step in range(1,200):
            r=g.step(self.sample(g,step),g.reference,g.velocity,previous_limited=True)
            self.assertLessEqual(abs(g.velocity-old_v)/.05,.05+1e-9)
            old_v=g.velocity;slowed|=r['clock']['rate']<1.
        self.assertTrue(slowed);self.assertEqual(g.path_starts,1)

    def test_stall_stops_instead_of_contact_success(self):
        o,row=self.owner()
        with self.assertRaisesRegex(ValueError,'progress|tracking'):
            for step in range(600):self.owner_tick(o,row,step,1.,track=False)
        self.assertFalse(o.gripper.last['contact_qualified'])
        with self.assertRaises(RuntimeError):self.owner_tick(o,row,601,1.)

    def test_feedback_torque_and_j2_stop_apply_with_gripper(self):
        for joint,torque in [(7,.351),(1,1.701)]:
            o,row=self.owner();row['feedback']['qtorque_nm'][joint]=torque
            with self.assertRaises(ValueError):self.owner_tick(o,row,0,-1.)


if __name__=='__main__':unittest.main()
