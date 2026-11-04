"""CPU/SDK-memory regression; tests never create a CAN socket."""
import math
import unittest
import tempfile
from pathlib import Path

import numpy as np
import openarm_can as oa

from execution_core import BUDGET,DEG,KP,KD,PhysicalBridge,VectorGuard,decode,evaluate_roundtrip,state_query_packets


class GuardTests(unittest.TestCase):
    def test_shared_frame_identity_and_exact_pixels_preserve_original_timestamp(self):
        from shared_frame import SharedFrame
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'frame';producer=SharedFrame(path,create=True);consumer=SharedFrame(path)
            rgb=np.arange(224*224*3,dtype=np.uint8).reshape(224,224,3)
            producer.write(7,1_000_000_000,rgb,rgb[::-1].copy(),np.arange(8),np.arange(8))
            payload=consumer.payload(7,1_000_000_000,'task')
            np.testing.assert_array_equal(payload['observation/image'],rgb)
            np.testing.assert_array_equal(payload['observation/state'],np.arange(8))
            del payload
            with self.assertRaises(ValueError):consumer.payload(8,1_000_000_000,'task')
            consumer.close();producer.close()

    def test_trim_updates_do_not_reset_the_actual_motion_quiet_timer(self):
        actual=np.zeros(8);desired=actual.copy();desired[3]=.3*DEG
        axes=np.zeros(8,bool);axes[3]=True
        b=PhysicalBridge(actual,actual,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        for age in np.arange(8.05,11,.05):b.update(desired,np.zeros(8),float(age),actual,np.zeros(8,bool))
        self.assertGreater(b.trim[3],.07*DEG)
        self.assertLessEqual(b.trim[3],.15*DEG)

    def test_encoder_limiting_prevents_trim_windup(self):
        actual=np.zeros(8);desired=actual.copy();desired[5]=-.4*DEG
        axes=np.zeros(8,bool);axes[5]=True
        b=PhysicalBridge(actual,actual,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        for age in np.arange(8.05,15,.05):b.update(desired,np.zeros(8),float(age),actual,np.zeros(8,bool),np.ones(8,bool))
        np.testing.assert_array_equal(b.trim,0)

    def test_high_effort_stall_stops_before_another_vector_is_sent(self):
        g=self.guard();q=g.anchor.copy();desired=q.copy();desired[3]+=.3*DEG
        encoded=[dict(nominal=0.,effort_limited=False,limited=False) for _ in range(8)];encoded[3]['nominal']=1.4
        axes=np.zeros(8,bool);axes[3]=True
        g.check_progress(encoded,q,desired,8.,axes)
        with self.assertRaises(ValueError):g.check_progress(encoded,q,desired,10.01,axes)

    def test_speed_limiting_alone_is_not_classified_as_high_effort(self):
        g=self.guard();q=g.anchor.copy();desired=q.copy();desired[3]+=.3*DEG
        encoded=[dict(nominal=0.,effort_limited=False,limited=True) for _ in range(8)]
        axes=np.zeros(8,bool);axes[3]=True
        g.check_progress(encoded,q,desired,8.,axes);g.check_progress(encoded,q,desired,11.,axes)
    def test_full_gravity_must_fit_budget_even_when_feedforward_fits(self):
        from load_limits import static_load_report,ARM_BUDGET_NM
        np.testing.assert_array_equal(ARM_BUDGET_NM,BUDGET[:7])
        gravity=np.zeros(7);gravity[3]=2.50
        self.assertLess(.65*gravity[3],BUDGET[3])
        self.assertFalse(static_load_report(gravity)['passed'])
        gravity[3]=1.69;self.assertTrue(static_load_report(gravity)['passed'])

    def test_planning_elapsed_time_cannot_refresh_an_expired_observation(self):
        from proposal_gate import decision_barriers
        receipt=dict(observation_ns=1_000_000_000,received_ns=1_100_000_000)
        entry=decision_barriers(receipt,1_150_000_000,True)
        self.assertTrue(entry['freshness']['passed']);self.assertFalse(entry['execution_eligible'])
        done=decision_barriers(receipt,1_210_000_000,True)
        self.assertFalse(done['freshness']['passed']);self.assertIn('observation_expired',done['barriers'])

    def test_geometric_sweep_bound_rejects_a_gap_that_samples_alone_accept(self):
        from offline_adapter import Limits
        from scene import continuous_margin_certificate
        q=np.zeros((2,8));q[1,3]=.01
        minimum=dict(self_distance_m=.012,pedestal_distance_m=.05,table_height_m=.1,right_reserved_distance_m=.1)
        result=continuous_margin_certificate(q,minimum,Limits(),1.)
        self.assertFalse(result['passed']);self.assertFalse(result['checks']['self_margin'])
        q[1,3]=.0001
        self.assertTrue(continuous_margin_certificate(q,minimum,Limits(),1.)['passed'])

    def test_trim_is_bounded_and_only_requested_axes_change(self):
        actual=np.zeros(8);desired=np.zeros(8);desired[3]=.25*DEG;desired[5]=-.4*DEG
        axes=np.zeros(8,bool);axes[[3,5]]=True
        b=PhysicalBridge(actual,actual,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        for age in np.arange(8.05,18,.05):b.update(desired,np.zeros(8),float(age),actual,np.zeros(8,bool))
        self.assertGreater(b.trim[3],0);self.assertLess(b.trim[5],0)
        self.assertLessEqual(abs(b.trim[3]),.4*DEG+1e-12);self.assertLessEqual(abs(b.trim[5]),.4*DEG+1e-12)
        self.assertTrue(np.all(b.trim[[0,1,2,4,6,7]]==0))

    def test_trim_decays_during_declared_motion(self):
        axes=np.zeros(8,bool);axes[3]=True
        b=PhysicalBridge(np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        b.trim[3]=.15*DEG
        b.update(np.zeros(8),np.zeros(8),8.05,np.zeros(8),axes)
        self.assertLess(b.trim[3],.15*DEG)
    def test_sdk_refresh_commands_are_queries_and_enable_is_not_allowed(self):
        queries=state_query_packets();self.assertEqual(len(queries),8)
        for i in range(8):self.assertIn((0x7ff,bytes([i+1,0,0xcc,0,0,0,0,0])),queries)
        g=self.guard();p=oa.CanPacketEncoder.create_enable_command(g.motors[0])
        self.assertNotIn((int(p.send_can_id),bytes(p.data)),queries)

    def test_no_motion_cannot_pass_outward_qualification(self):
        start=np.zeros(8);goal=start.copy();goal[3]=.5*DEG;goal[5]=-.44*DEG
        out=evaluate_roundtrip(start,goal,np.zeros((20,8)),start)
        self.assertFalse(out['passed']);self.assertFalse(out['outward_amplitude_verified'])

    def test_actual_outward_and_return_are_both_required(self):
        start=np.zeros(8);goal=start.copy();goal[3]=.5*DEG;goal[5]=-.44*DEG
        self.assertTrue(evaluate_roundtrip(start,goal,np.tile(goal,(20,1)),start)['passed'])
        self.assertFalse(evaluate_roundtrip(start,goal,np.tile(goal,(20,1)),goal)['passed'])
    def guard(self):
        anchor=np.zeros(8);anchor[7]=.4
        return VectorGuard(anchor,np.r_[np.repeat(-.1,7),.02],np.r_[np.repeat(.1,7),.78])

    def test_real_sdk_encoder_decoded_request_respects_each_motor_budget(self):
        g=self.guard();q=g.anchor.copy()
        for i in range(100):
            target=q+np.sin(i/20)*.01
            target[7]=.4
            items=g.encode_vector(target,q,np.zeros(8),KP,KD,np.zeros(8),i*.05)
            self.assertTrue(all(abs(x['nominal'])<=cap+1e-9 for x,cap in zip(items,BUDGET)))

    def test_different_motor_velocity_and_torque_ranges_are_used(self):
        g=self.guard();out=[]
        for i in (0,3,5):
            m=g.motors[i];e=decode(m,oa.MITParam(0,0,0,0,0),0,0);out.append(e['v'])
        self.assertNotEqual(out[0],out[1]);self.assertNotEqual(out[1],out[2])

    def test_invalid_last_axis_does_not_commit_any_vector(self):
        g=self.guard();q=g.anchor.copy();q[7]=float('nan')
        with self.assertRaises(ValueError):g.encode_vector(q,g.anchor,np.zeros(8),KP,KD,np.zeros(8),0)
        self.assertEqual(g.history,[])

    def test_excess_feedforward_stops_before_vector_commit(self):
        g=self.guard();ff=np.zeros(8);ff[7]=.3
        with self.assertRaises(ValueError):g.encode_vector(g.anchor,g.anchor,np.zeros(8),KP,KD,ff,0)
        self.assertEqual(g.history,[])

    def test_all_history_speed_intersection_matches_brute_force(self):
        g=self.guard();q=g.anchor.copy()
        for i in range(100):
            items=g.encode_vector(q,q,np.zeros(8),KP,KD,np.zeros(8),i*.05)
            for j,item in enumerate(items):
                quantum=25/65535
                for age,old in g.history[:-1]:
                    self.assertLessEqual(abs(item['q']-old[j]),g.speed[j]*(i*.05-age)+2*quantum+1e-9)

    def test_control_loop_timeout_and_backwards_time_rejected(self):
        for next_age in (.2,0.,-.1):
            g=self.guard();g.encode_vector(g.anchor,g.anchor,np.zeros(8),KP,KD,np.zeros(8),0)
            with self.assertRaises(ValueError):g.encode_vector(g.anchor,g.anchor,np.zeros(8),KP,KD,np.zeros(8),next_age)

    def test_enable_state_and_feedback_torque_are_checked(self):
        g=self.guard();state=dict(qpos_rad=g.anchor.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1]*8)
        self.assertTrue(g.feedback_ok(state,g.anchor))
        state['motor_status_codes']=[0]*8
        with self.assertRaises(ValueError):g.feedback_ok(state,g.anchor)
        state['motor_status_codes']=[1]*8;state['qtorque_nm'][5]=.71
        with self.assertRaises(ValueError):g.feedback_ok(state,g.anchor)

    def test_physical_reference_preserves_encoded_command_bias(self):
        actual=np.zeros(8);wire=np.repeat(.003,8);wire[7]=.4;actual[7]=.4
        bridge=PhysicalBridge(actual,wire,np.zeros(8),np.zeros(8),8.)
        q,ff=bridge.update(actual,np.zeros(8),8.05)
        np.testing.assert_allclose(q,wire);np.testing.assert_allclose(ff,0)

    def test_dynamic_gravity_feedforward_slew_is_bounded(self):
        bridge=PhysicalBridge(np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),8.)
        q,ff=bridge.update(np.zeros(8),np.repeat(.3,8),8.05)
        self.assertLessEqual(np.max(abs(ff)),.025+1e-12)
        self.assertEqual(ff[7],0)
        self.assertLessEqual(np.max(abs(q)),.2*DEG*.05+1e-12)

    def test_unreviewed_gains_and_position_envelope_are_rejected(self):
        g=self.guard();bad=KP.copy();bad[0]+=1
        with self.assertRaises(ValueError):g.encode_vector(g.anchor,g.anchor,np.zeros(8),bad,KD,np.zeros(8),0)
        badq=g.anchor.copy();badq[0]=.101
        with self.assertRaises(ValueError):g.encode_vector(badq,g.anchor,np.zeros(8),KP,KD,np.zeros(8),0)


if __name__=='__main__':unittest.main(verbosity=2)
