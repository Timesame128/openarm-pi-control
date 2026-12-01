import copy,json,math,tempfile,unittest
from pathlib import Path
from unittest.mock import Mock,patch
import numpy as np
from j2_contract import SCOPE,PARAMETERS as P,Q,motion_result,validate_plan,validate_authorization
from j2_common import classify,validate_state,INACTIVE
from execution_core import VectorGuard,PhysicalBridge
from deployment_geometry import reviewed_path,trajectory_record
from deployment_contract import canonical_hash
from run_j2 import Probe,motor2
from j2_progress import J2Progress
from j2_bridge import J2Bridge


class J2Tests(unittest.TestCase):
    def state(self):return dict(qpos_rad=[0.]*7+[.028],qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[0,1,0,0,0,0,0,0])
    def guard(self,q):
        low=q-.003;high=q+.003;low[1]=q[1]-P['actual_envelope_rad'];high[1]=q[1]+P['actual_envelope_rad']
        g=VectorGuard(q,low,high);g.budget[1]=P['command_budget_nm'];g.feedback_stop[1]=P['feedback_stop_nm'];return g
    def fixture(self):
        initial=np.zeros(8);initial[7]=.028;start=initial.copy();phases=[]
        for name in ('j2_recover_origin','j2_outward','j2_return'):
            goal=initial.copy()
            if name=='j2_outward':goal[1]+=P['delta_rad']
            phases.append(dict(name=name,start_raw=start.tolist(),goal_raw=goal.tolist(),trajectory=trajectory_record(reviewed_path([start,goal],90.)[0]),
                qualification=dict(passed=True,validation={'passed':True},continuous={'passed':True},dynamics={'passed':True})));start=goal
        plan=dict(scope=SCOPE,parameters=copy.deepcopy(P),initial_raw=initial.tolist(),origin_raw=initial.tolist(),motor_ids_enabled=[2],gripper_enabled=False,right_arm_read=False,right_arm_commanded=False,phases=phases,safety_sweep={'passed':True})
        self.sign(plan);return plan
    def sign(self,p):p.pop('plan_sha256',None);p['plan_sha256']=canonical_hash(p)
    def test_only_motor2_commands_and_read_queries_allowed(self):
        self.assertEqual(classify(2,bytes([0]*8)),'j2_mit')
        self.assertEqual(classify(2,bytes([255]*7+[0xfc])),'j2_enable')
        for ident,data in [(8,bytes(8)),(1,bytes([255]*7+[0xfc])),(2,bytes([255]*7+[0xfe])),(0x7ff,bytes([2,0,0x55,10,1,0,0,0]))]:
            with self.assertRaises(ValueError):classify(ident,data)
    def test_any_other_axis_enabled_or_faulted_is_refused(self):
        s=self.state();anchor=np.asarray(s['qpos_rad']);validate_state(s,anchor,True)
        for index in INACTIVE:
            value=copy.deepcopy(s);value['motor_status_codes'][index]=1
            with self.assertRaises(ValueError):validate_state(value,anchor,True)
        s['motor_status_codes'][1]=2
        with self.assertRaises(ValueError):validate_state(s,anchor,True)
    def test_inactive_drift_and_active_envelope_torque_speed_are_hard_stops(self):
        anchor=np.asarray(self.state()['qpos_rad'])
        for field,index,value in [('qpos_rad',7,.03101),('qpos_rad',1,P['actual_envelope_rad']+.00001),('qvel_rad_s',1,.151),('qtorque_nm',1,P['feedback_stop_nm']+.001)]:
            s=self.state();s[field][index]=value
            with self.assertRaises(ValueError):validate_state(s,anchor,True)
    def test_both_directions_require_measured_amplitude_and_stable_holding(self):
        for before,goal in [(0.,P['delta_rad']),(P['delta_rad'],0.)]:
            self.assertTrue(motion_result(before,goal,goal,[goal]*20,0.)['passed'])
            self.assertFalse(motion_result(before,goal,before,[before]*20,0.)['passed'])
            actual=before-np.sign(goal-before)*Q
            self.assertFalse(motion_result(before,goal,actual,[actual]*20,0.)['passed'])
    def test_stability_velocity_and_actual_error_cannot_be_replaced_by_small_goal(self):
        goal=P['delta_rad']
        self.assertFalse(motion_result(0.,goal,goal,[goal,goal+2*Q]*10,0.)['passed'])
        self.assertFalse(motion_result(0.,goal,goal,[goal]*20,.051)['passed'])
        self.assertFalse(motion_result(0.,goal,goal-3*Q,[goal-3*Q]*20,0.)['passed'])
    def test_bounded_trim_only_affects_j2_and_releases_on_return(self):
        anchor=np.zeros(8);goal=anchor.copy();goal[1]=P['delta_rad'];axes=np.zeros(8,bool);axes[1]=True
        b=J2Bridge(anchor,anchor,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        b.trim_cap[1]=P['trim_cap_rad'];b.trim_step_rad[1]=P['trim_step_rad'];b.trim_deadband_rad[1]=P['trim_deadband_rad']
        for i in range(1,201):b.update(goal,np.zeros(8),i*.05,anchor,np.zeros(8,bool),np.zeros(8,bool))
        self.assertGreater(b.trim[1],0.);self.assertLessEqual(b.trim[1],P['trim_cap_rad']);np.testing.assert_array_equal(b.trim[INACTIVE],0.)
        for i in range(201,221):b.update(anchor,np.zeros(8),i*.05,anchor,np.zeros(8,bool),np.zeros(8,bool))
        self.assertAlmostEqual(b.trim[1],0.)
    def test_actual_sdk_encoding_respects_reviewed_budget(self):
        for sign in (1,-1):
            for velocity in (-.02,0.,.02):
                q=np.zeros(8);target=q.copy();target[1]=sign*P['delta_rad'];v=np.zeros(8);v[1]=velocity;g=self.guard(q)
                out=g.encode_vector(target,q,v,np.r_[0.,230.,np.zeros(6)],np.r_[0.,2.7,np.zeros(6)],np.zeros(8),.05)
                self.assertLessEqual(abs(out[1]['nominal']),P['command_budget_nm']+1e-10)
    def test_blocked_j2_still_stops_in_two_seconds_without_gripper_exception(self):
        q=np.zeros(8);target=q.copy();target[1]=P['delta_rad'];g=self.guard(q);progress=J2Progress(0.);stopped=False
        for i in range(1,80):
            age=i*.05;encoded=g.encode_vector(target,q,np.zeros(8),np.r_[0.,230.,np.zeros(6)],np.r_[0.,2.7,np.zeros(6)],np.zeros(8),age)
            try:progress.check(encoded[1],float(q[1]),float(target[1]),age,1.)
            except ValueError as e:self.assertIn('motor 2',str(e));stopped=True;break
        self.assertTrue(stopped);self.assertLess(age,2.2)
    def test_contract_rejects_other_reference_extra_phase_and_changed_bounds(self):
        validate_plan(self.fixture())
        for kind in ('axis','phase','budget'):
            p=self.fixture()
            if kind=='axis':p['phases'][0]['goal_raw'][7]+=.001
            elif kind=='phase':p['phases'].append(copy.deepcopy(p['phases'][0]))
            else:p['parameters']['command_budget_nm']=2.
            self.sign(p)
            with self.assertRaises(ValueError):validate_plan(p)
    def test_old_or_missing_authority_does_not_enable_j2(self):
        p=self.fixture()
        with self.assertRaises(ValueError):validate_authorization(p,{},100.)
        a=dict(scope=SCOPE,plan_sha256=p['plan_sha256'],hardware_execution_authorized=True,operator_present_and_clear=True,expires_at_unix=180.)
        validate_authorization(p,a,100.);a['scope']='motor8'
        with self.assertRaises(ValueError):validate_authorization(p,a,100.)
    def test_factory_registers_only_motor2_without_mode_write(self):
        arm=Mock();arm.get_arm().get_motors.return_value=[Mock()]
        with patch('run_j2.oa.OpenArm',return_value=arm):motor2()
        self.assertEqual(arm.init_arm_motors.call_args.args[1:],([2],[18],[]));arm.enable_all.assert_not_called()
    def test_disable_verification_happens_after_watchdog_without_hiding_fault(self):
        probe=Probe.__new__(Probe);probe.enabled=True;probe.tx=Mock();probe.reader=(Mock(),Mock());probe.pipe=123;probe.watch=Mock();probe.writer=None;probe.audit=Mock();probe.audit.counts={};probe.audit.unexpected=[];probe.feedback=None
        probe.plan={'initial_raw':[0.]*8,'origin_raw':[0.]*8};probe.out=Path('/fixture');probe.stats={'error':'original_fault'};calls=[]
        def snapshot(*args):
            calls.append('read');return dict(motor_status_codes=[0,1,0,0,0,0,0,0] if len(calls)==1 else [0]*8,qpos_rad=[0.]*8)
        probe.watch.wait.side_effect=lambda **kw:calls.append('watchdog_done')
        with patch('run_j2.read_snapshot',side_effect=snapshot),patch('run_j2.time.sleep'),patch('run_j2.os.close'),patch('run_j2.os.write') as write,patch('run_j2.bus_status',return_value={'healthy':True}),patch('run_j2.atomic'):
            probe.close()
        self.assertEqual(calls,['read','watchdog_done','read','read','read']);write.assert_not_called();self.assertTrue(probe.stats['all_eight_disabled']);self.assertFalse(probe.stats['passed'])
        self.assertEqual(probe.audit.drain.call_count,5)
    def test_lower_stall_threshold_does_not_scale_with_larger_budget(self):
        p=J2Progress(0.);item=dict(nominal=.8,effort_limited=False)
        p.check(item,0.,P['delta_rad'],.05,1.)
        with self.assertRaisesRegex(ValueError,'motor 2'):p.check(item,0.,P['delta_rad'],2.1,1.)
    def test_progress_rule_matches_original_one_nm_threshold_for_recorded_patterns(self):
        q=np.zeros(8);target=q.copy();target[1]=P['delta_rad'];guard=self.guard(q);guard.budget[1]=1.;single=J2Progress(0.)
        for i in range(1,60):
            age=i*.05;q[1]=int(i/10)*Q
            item=dict(nominal=.8 if i>10 else .4,effort_limited=False);encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[1]=item
            errors=[]
            for call in (lambda:guard.check_progress(encoded,q,target,age,np.r_[False,True,np.zeros(6,bool)],np.r_[0.,1.,np.zeros(6)]),lambda:single.check(item,float(q[1]),float(target[1]),age,1.)):
                try:call();errors.append(False)
                except ValueError:errors.append(True)
            self.assertEqual(errors[0],errors[1])
            self.assertAlmostEqual(guard.progress_age[1],single.age)
    def test_100ms_trim_opportunities_do_not_double_step_or_change_cap(self):
        anchor=np.zeros(8);goal=anchor.copy();goal[1]=P['delta_rad'];axes=np.zeros(8,bool);axes[1]=True
        b=J2Bridge(anchor,anchor,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        b.trim_cap[1]=P['trim_cap_rad'];b.trim_step_rad[1]=P['trim_step_rad'];b.trim_deadband_rad[1]=P['trim_deadband_rad']
        previous=0.;update_times=[]
        for i in range(1,70):
            age=i*.05;b.update(goal,np.zeros(8),age,anchor,np.zeros(8,bool),np.zeros(8,bool))
            if b.trim[1]!=previous:
                self.assertLessEqual(abs(b.trim[1]-previous),P['trim_step_rad']+1e-12);update_times.append(age)
            self.assertLessEqual(abs(b.trim[1]),P['trim_cap_rad']+1e-12);previous=b.trim[1]
        self.assertGreaterEqual(len(update_times),20)
        self.assertTrue(all(b-a>=.1-1e-9 for a,b in zip(update_times,update_times[1:])))
