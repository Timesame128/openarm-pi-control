from openarm_control.paths import CONFIG_ROOT
"""Targeted regressions: real frozen bridge, stale tails and observed drift."""
from collections import Counter
import copy,json,unittest
from pathlib import Path
import numpy as np
from openarm_control.policy.buffer_binding import load_buffer
from openarm_control.policy.fresh_buffer import FreshRollingShadow
from openarm_control.servo.continuous_support import ContinuousSupport
from openarm_control.recording.motion_evidence import directed_motion
from openarm_control.servo.encode_only import forbid_hardware_io,frozen_components

MS=1_000_000


class FreshCases(unittest.TestCase):
    def chunk(self,seq,obs,receipt):
        return load_buffer().Chunk.from_response('s',dict(sequence=seq,observation_ns=obs*MS,received_ns=receipt*MS),[[seq]*7 for _ in range(10)])
    def test_new_ready_chunk_replaces_old_tail_before_five_rows(self):
        b=FreshRollingShadow('s');b.offer(self.chunk(1,0,300),300*MS)
        self.assertEqual((b.tick(300*MS)['sequence'],b.row),(1,1))
        b.offer(self.chunk(2,200,450),450*MS);e=b.tick(450*MS)
        self.assertEqual((e['sequence'],e['row'],e['observation_ns']),(2,0,200*MS))
        self.assertEqual(b.superseded,[(1,list(range(1,10)))])
    def test_last_row_reserves_entire_original_forward_window(self):
        b=FreshRollingShadow('s');b.offer(self.chunk(1,0,800),800*MS)
        self.assertEqual(b.tick(800*MS)['kind'],'action_shadow')
        e=b.tick(850*MS);self.assertEqual(e['kind'],'hold')
        self.assertEqual(b.superseded,[(1,list(range(1,10)))])
    def test_expired_new_chunk_never_enters_control(self):
        b=FreshRollingShadow('s');b.offer(self.chunk(1,0,810),810*MS)
        self.assertEqual(b.tick(810*MS)['kind'],'hold');self.assertEqual(b.superseded,[(1,list(range(10)))])
    def test_duplicate_foreign_and_future_receipt_still_rejected(self):
        b=FreshRollingShadow('s');c=self.chunk(1,0,300)
        with self.assertRaises(ValueError):b.offer(c,299*MS)
        b.offer(c,300*MS)
        with self.assertRaises(ValueError):b.offer(c,300*MS)
        with self.assertRaises(ValueError):b.offer(type(c)('foreign',2,10,20,c.actions),30)
    def test_burst_does_not_mutate_tail_state(self):
        b=FreshRollingShadow('s');b.offer(self.chunk(1,0,300),300*MS);b.tick(300*MS)
        b.offer(self.chunk(2,200,320),320*MS);before=(b.active,b.pending,b.row,list(b.superseded))
        with self.assertRaises(ValueError):b.tick(320*MS)
        self.assertEqual((b.active,b.pending,b.row,b.superseded),before)
    def test_every_row_accounted_once_after_replacements_and_expiry(self):
        b=FreshRollingShadow('s');consumed=[]
        for seq,now in ((1,300),(2,450),(3,650)):
            b.offer(self.chunk(seq,now-300,now),now*MS)
            for t in range(now,now+100,50):
                e=b.tick(t*MS)
                if e['kind']=='action_shadow':consumed.append((e['sequence'],e['row']))
        b.tick(1300*MS)
        counts=Counter(consumed)
        for seq,rows in b.superseded:counts.update((seq,i) for i in rows)
        self.assertEqual(counts,Counter((seq,i) for seq in (1,2,3) for i in range(10)))
    def test_age_threshold_cannot_be_raised(self):
        with self.assertRaises(ValueError):FreshRollingShadow('s',diagnostic_max_age_ns=901*MS)


class SupportCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guard=forbid_hardware_io();cls.attempts=cls.guard.__enter__()
        cls.modules=frozen_components(CONFIG_ROOT/'baseline_manifest.json')
    @classmethod
    def tearDownClass(cls):
        cls.guard.__exit__(None,None,None)
    def bridge(self):
        return self.modules['deployment_bridge'].DeploymentBridge(np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),0.,trim_axes=np.array([True,False,True,True,True,True,True,False]))
    def loop(self,b,*,fresh=True,limited=False,steps=100):
        helper=ContinuousSupport(b);history=[]
        for k in range(1,steps+1):
            desired=np.zeros(8);desired[[0,2,3,4,5,6]]=np.deg2rad(.09+.002*np.sin(k/5))
            moving=np.ones(8,bool);moving[[1,7]]=False
            wire,ff=helper.update(desired,np.zeros(8),k*.05,np.zeros(8),moving,np.full(8,limited,bool),fresh_policy=fresh)
            history.append((wire.copy(),b.trim.copy()))
        return helper,history
    def test_real_frozen_bridge_stalls_but_bootstrap_can_learn(self):
        old=self.bridge()
        for k in range(1,101):
            q=np.zeros(8);q[2]=np.deg2rad(.09+.002*np.sin(k/5))
            old.update(q,np.zeros(8),k*.05,np.zeros(8),np.ones(8,bool),np.zeros(8,bool))
        self.assertEqual(old.trim[2],0.)
        b=self.bridge();_,history=self.loop(b)
        self.assertGreater(b.trim[2],0.);self.assertEqual(history[10][1][2],0.)
        self.assertLessEqual(abs(b.trim[2]),b.trim_cap[2]);self.assertEqual(b.trim[1],0.);self.assertEqual(b.trim[7],0.)
    def test_stale_hold_cannot_bootstrap_new_bias(self):
        b=self.bridge();self.loop(b,fresh=False);np.testing.assert_array_equal(b.trim,np.zeros(8))
    def test_reviewed_native_curve_can_learn_without_claiming_policy_provenance(self):
        b=self.bridge();b.trim[3]=np.deg2rad(.6);b.trim_cap[3]=np.deg2rad(1.)
        h=ContinuousSupport(b)
        for k in range(1,40):
            desired=np.zeros(8);desired[3]=np.deg2rad(.28+.001*k)
            h.update(desired,np.zeros(8),k*.05,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),
                fresh_policy=False,reviewed_native_reference=True)
        self.assertGreater(b.trim[3],np.deg2rad(.6));self.assertLessEqual(b.trim[3],np.deg2rad(1.))
        self.assertFalse(h.accepted_reference);self.assertFalse(h.last_report['fresh_policy'])
        self.assertTrue(h.last_report['reviewed_native_reference']);self.assertFalse(h.last_report['qualified_local_hold'])
        self.assertEqual(b.trim[1],0.);self.assertEqual(b.trim[7],0.)
    def test_reviewed_native_learning_still_respects_saturation_and_context(self):
        from openarm_control.servo.continuous_support import LEGACY_PROFILE
        b=self.bridge();h=ContinuousSupport(b)
        for k in range(1,50):
            desired=np.zeros(8);desired[3]=np.deg2rad(.28+.001*k)
            h.update(desired,np.zeros(8),k*.05,np.zeros(8),np.ones(8,bool),np.ones(8,bool),
                fresh_policy=False,reviewed_native_reference=True)
        np.testing.assert_array_equal(b.trim,np.zeros(8))
        with self.assertRaisesRegex(ValueError,'Conflicting reviewed native'):
            h.update(np.zeros(8),np.zeros(8),2.5,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),fresh_policy=True,reviewed_native_reference=True)
        old=ContinuousSupport(self.bridge(),profile=LEGACY_PROFILE)
        with self.assertRaisesRegex(ValueError,'requires active v2'):
            old.update(np.zeros(8),np.zeros(8),.05,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),fresh_policy=False,reviewed_native_reference=True)
    def test_previous_saturation_blocks_windup(self):
        b=self.bridge();self.loop(b,limited=True);np.testing.assert_array_equal(b.trim,np.zeros(8))
    def test_combined_cap_step_and_cadence_unchanged(self):
        b=self.bridge();caps=b.trim_cap.copy();steps=b.trim_step_rad.copy();_,hist=self.loop(b,steps=300)
        t=np.array([x[1] for x in hist]);self.assertTrue(np.all(abs(t)<=caps+1e-14))
        changes=np.flatnonzero(np.diff(t[:,2])>1e-14)
        self.assertTrue(np.all(np.diff(changes)>=4));self.assertTrue(np.all(np.diff(t[:,2])<=steps[2]+1e-14))
        np.testing.assert_array_equal(b.trim_cap,caps);np.testing.assert_array_equal(b.trim_step_rad,steps)
    def test_actual_motion_resets_quiet_interval(self):
        b=self.bridge();h=ContinuousSupport(b)
        for k in range(1,41):
            actual=np.zeros(8);actual[2]=np.deg2rad(k*.04)
            desired=actual.copy();desired[2]+=np.deg2rad(.09)
            h.update(desired,np.zeros(8),k*.05,actual,np.ones(8,bool),np.zeros(8,bool),fresh_policy=True)
            self.assertFalse(h.last_report['learned_axes'][2])
    def test_reversal_does_not_instantly_learn_opposite_bias(self):
        b=self.bridge();h,_=self.loop(b);before=b.trim.copy()
        q=np.zeros(8);q[2]=-np.deg2rad(.09)
        h.update(q,np.zeros(8),5.05,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),fresh_policy=True)
        self.assertFalse(h.last_report['learned_axes'][2]);self.assertLessEqual(abs(b.trim[2]-before[2]),np.deg2rad(.5)*.05+1e-12)
    def test_reference_ripple_does_not_erase_still_needed_bias(self):
        b=self.bridge();h,_=self.loop(b);old=b.trim[2]
        q=np.zeros(8);q[2]=np.deg2rad(.075)
        h.update(q,np.zeros(8),5.05,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),fresh_policy=False)
        self.assertEqual(b.trim[2],old);self.assertTrue(h.last_report['preserved_axes'][2])
    def test_measured_overshoot_releases_opposing_bias_at_existing_rate(self):
        b=self.bridge();h,_=self.loop(b);old=b.trim[2]
        q=np.zeros(8);q[2]=np.deg2rad(.09);actual=np.zeros(8);actual[2]=np.deg2rad(.18)
        h.update(q,np.zeros(8),5.05,actual,np.ones(8,bool),np.zeros(8,bool),fresh_policy=True)
        self.assertLess(b.trim[2],old);self.assertGreaterEqual(b.trim[2],old-np.deg2rad(.5)*.05-1e-12)


class MotionCases(unittest.TestCase):
    def test_encoder_drift_without_changed_reference_is_not_success(self):
        q=np.zeros((3,8));q[:,4]=np.arange(3)*25/65535
        self.assertFalse(directed_motion(q,np.zeros_like(q),['action_shadow']*3)['passed'])
    def test_opposite_direction_and_hold_motion_are_not_success(self):
        q=np.zeros((3,8));q[:,2]=np.arange(3)*25/65535
        self.assertFalse(directed_motion(q,-q,['action_shadow']*3)['passed'])
        self.assertFalse(directed_motion(q,q,['hold']*3)['passed'])
    def test_two_encoder_steps_in_changed_policy_direction_pass(self):
        q=np.zeros((3,8));q[:,2]=np.arange(3)*25/65535
        self.assertEqual(directed_motion(q,q,['action_shadow']*3)['same_direction_axes'],[3])
    def test_current_recording_fails_and_old_qualified_recording_passes(self):
        root=Path(__file__).resolve().parent
        for path,expected in [('runs/p2b_direct_policy_hardware_20261029_v1',False),('runs/p1c_hardware_20261028_v9',True)]:
            ev=[json.loads(s)['data'] for s in (root/path/'runtime_events.jsonl').read_text().splitlines() if json.loads(s)['kind']=='dispatch_prepared']
            rows=[r for r in ev if r['phase']=='RUNNING'];q=[r['feedback']['qpos_rad'] for r in rows]
            ref=[r['encoded']['sampled_reference_raw'] for r in rows];k=[r['encoded']['reference_source_kind'] for r in rows]
            self.assertEqual(directed_motion(q,ref,k)['passed'],expected)


class BoundaryCases(unittest.TestCase):
    def test_following_pause_allows_only_required_safety_reversal(self):
        from openarm_control.motion.cartesian_reference import braking_velocity_bounds,continuous_range,intersect_following_bounds
        # A continuous 100ms segment must reverse before reaching this bound;
        # the quality pause formerly forbade that positive endpoint velocity.
        for direction in (-1,1):
            a=np.repeat(np.deg2rad(1.),7);v=np.repeat(direction*.0004,7)
            q=np.repeat(.02-7e-6 if direction>0 else 7e-6,7)
            low,high=braking_velocity_bounds(q,v,a,.1,np.zeros(7),np.repeat(.02,7))
            low=np.maximum(low,v-a*.1);high=np.minimum(high,v+a*.1)
            fl=np.repeat(0. if direction>0 else -np.inf,7)
            fh=np.repeat(np.inf if direction>0 else 0.,7)
            lo,hi,override=intersect_following_bounds(low,high,fl,fh)
            self.assertTrue(override.all());self.assertTrue(np.all(lo<=hi))
            np.testing.assert_allclose(lo,hi)
            _,ql,qh,acc=continuous_range(q,v,lo,.1)
            self.assertTrue(np.all(ql>=-1e-10));self.assertTrue(np.all(qh<=.02+1e-10))
            self.assertTrue(np.all(abs(acc)<=a+1e-10))
    def test_normal_governor_unchanged_and_hard_infeasibility_still_stops(self):
        from openarm_control.motion.cartesian_reference import intersect_following_bounds
        lo,hi,override=intersect_following_bounds(np.repeat(-1.,7),np.ones(7),np.repeat(-np.inf,7),np.zeros(7))
        np.testing.assert_array_equal(lo,np.repeat(-1.,7));np.testing.assert_array_equal(hi,np.zeros(7));self.assertFalse(override.any())
        with self.assertRaises(ValueError):intersect_following_bounds(np.ones(7),np.zeros(7),np.repeat(-np.inf,7),np.repeat(np.inf,7))


class ScopeBindingCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.guard=forbid_hardware_io();cls.attempts=cls.guard.__enter__()
        cls.modules=frozen_components(CONFIG_ROOT/'baseline_manifest.json')
    @classmethod
    def tearDownClass(cls):cls.guard.__exit__(None,None,None)
    def test_support_profile_cannot_be_tampered_even_with_new_hash(self):
        from openarm_control.runtime.runtime_scope import proposed_scope,RuntimeScope,canonical
        p=self.modules['plan'];q=p['home_raw']
        old=proposed_scope(self.modules,q,seed_sha256='a'*64,scene_sha256='b'*64)
        new=proposed_scope(self.modules,q,seed_sha256='a'*64,scene_sha256='b'*64,continuous_support=True)
        RuntimeScope(old,self.modules);RuntimeScope(new,self.modules)
        self.assertNotEqual(new['scope_sha256'],old['scope_sha256'])
        for key in ('command_budget_nm','feedback_stop_nm','wire_speed_rad_s','reference_envelope_rad'):
            self.assertEqual(old[key],new[key])
        new['continuous_support']['update_period_s']=.1;new.pop('scope_sha256');new['scope_sha256']=canonical(new)
        with self.assertRaises(ValueError):RuntimeScope(new,self.modules)


if __name__=='__main__':unittest.main(verbosity=2)
