"""Task/commissioning separation on the same registered robot components."""
import copy
import unittest
import numpy as np

from task_configuration import validate_task,task_episode,proposed_task_scope,load_runtime_scope
from runtime_scope import canonical,DEG
from episode_contract import CONTRACT,bind_episode,check_episode_reference
from runtime_core import RuntimeActuationCore
import test_scoped_runtime as legacy


class TaskCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):legacy.ScopedCases.setUpClass.__func__(cls)
    @classmethod
    def tearDownClass(cls):legacy.ScopedCases.tearDownClass.__func__(cls)
    def task(self,**kw):
        return dict(schema='pi05_task_configuration_v1',name='fixture',prompt='Approach the labelled bottle.',
            maximum_policy_s=9.,maximum_requests=64,maximum_total_s=60.,gripper_mode='hold_current',finish_behavior='return_to_start',**kw)
    def value(self):
        old=self.scope.value
        return proposed_task_scope(self.modules,self.bundle['g'].model,self.bundle['registration'],self.scope.start,
            seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'])
    def test_longer_than_commissioning_window_uses_same_contract_binding(self):
        t=self.task();c=task_episode(t,self.modules['plan']['gripper_execution'])
        self.assertEqual(c['maximum_policy_s'],9.)
        self.assertEqual(CONTRACT['maximum_policy_s'],6.)
        s=load_runtime_scope(self.value(),self.modules)
        self.assertIn('episode_contract',bind_episode(s.bind_plan(self.modules['plan']),c))
    def test_task_cannot_redefine_robot_output_or_speed(self):
        for key in ('torque_budget','speed','reference_envelope_rad'):
            t=self.task();t[key]=123
            with self.assertRaises(ValueError):validate_task(t)
    def test_robot_range_is_registered_model_not_half_degree_box(self):
        s=load_runtime_scope(self.value(),self.modules)
        self.assertTrue(np.all((s.upper-s.lower)[[0,2,3,4,5,6]]>DEG))
        np.testing.assert_array_equal(s.wire_speed,self.scope.wire_speed)
        self.assertEqual(s.value['command_budget_nm'],self.scope.value['command_budget_nm'])
    def test_j2_reuses_component_range_and_origin(self):
        s=load_runtime_scope(self.value(),self.modules);p=self.modules['plan']
        r=p['joint2_control']['policy_cumulative_reference_rad'];anchor=p['joint2_reference_anchor_raw']
        self.assertAlmostEqual(s.lower[1],anchor-r);self.assertAlmostEqual(s.upper[1],anchor+r)
    def test_scope_tampering_or_old_authority_cannot_change_operating_profile(self):
        v=self.value();v['wire_speed_rad_s'][0]*=2;v.pop('scope_sha256');v['scope_sha256']=canonical(v)
        with self.assertRaises(ValueError):load_runtime_scope(v,self.modules)
        s=load_runtime_scope(self.value(),self.modules)
        with self.assertRaises(PermissionError):s.require_native_binding({'runtime_scope_sha256':self.scope.sha256},s.value['scene_sha256'])
    def test_prompt_is_task_data_not_robot_scope(self):
        t=self.task();s=self.value();t['prompt']='Move to the other object.'
        validate_task(t);self.assertEqual(s,self.value())
    def test_duration_reserves_existing_return(self):
        for key,val in [('maximum_policy_s',float('nan')),('maximum_total_s',15.),('maximum_total_s',601.)]:
            t=self.task();t[key]=val
            with self.assertRaises(ValueError):validate_task(t)
    def test_fixed_jaw_uses_existing_driver_and_ignores_close_intent(self):
        s=load_runtime_scope(self.value(),self.modules);t=1_800_000_000_000_000_000
        state=legacy.ScopedCases.state(self,False);state['qpos_rad']=s.start.tolist()
        c=task_episode(self.task(),self.modules['plan']['gripper_execution'])
        core=RuntimeActuationCore(self.modules,self.bundle['g'].model,dict(timestamp_ns=t,feedback=state),
            self.bundle['dynamics'],runtime_scope=s,model_guard=object(),episode_contract=c)
        sample=dict(source_kind='action_shadow',session='scoped_test',sequence=1,row=0,
            observation_generation=1,observation_ns=t,sampled_ns=t+50_000_000,published_ns=t+50_000_000,
            gripper_value=1.,q=s.start[:7],velocity=np.zeros(7))
        grip=core.gripper.step(sample,float(s.start[7]),0.)
        self.assertEqual(grip['intent'],'hold');self.assertEqual(grip['reference_rad'],s.start[7])
        check_episode_reference(c,s.start,s.start)
    def test_packet_gap_uses_previous_send_not_previous_cycle_start(self):
        from runtime_owner import RuntimeOwner
        from runtime_services import FakeClock
        from types import SimpleNamespace
        owner=object.__new__(RuntimeOwner);owner.clock=FakeClock();owner.clock.advance(110_000_000)
        owner.watchdog=SimpleNamespace(health=lambda:None);owner._records_healthy=lambda:None
        owner.clock_origin=None;owner.last_tick=0;owner.last_control_dispatch_started_ns=20_000_000
        state={'timestamp_ns':owner.clock.wall_ns()}
        owner._gate(state,50_000_000)  # cycle60ms, actual packet gap90ms
        owner.clock.advance(11_000_000);state['timestamp_ns']=owner.clock.wall_ns()
        with self.assertRaisesRegex(ValueError,'Actual packet interval'):
            owner._gate(state,50_000_000)  # cycle71ms, actual packet gap101ms
    def test_runtime_restores_gc_after_error(self):
        import gc
        from runtime_services import runtime_memory_phase
        enabled=gc.isenabled()
        @runtime_memory_phase
        def exercise():
            self.assertFalse(gc.isenabled());raise ValueError('fixture')
        with self.assertRaises(ValueError):exercise()
        self.assertEqual(gc.isenabled(),enabled)


if __name__=='__main__':unittest.main(verbosity=2)
