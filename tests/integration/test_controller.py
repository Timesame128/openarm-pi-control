"""P0.4 时钟/真实SDK/保护集成测试；在禁止硬件I/O的进程内执行。"""
import copy
import json
from pathlib import Path
import socket
import unittest

import numpy as np

from openarm_control.motion.control_clock import reserve_policy_headroom,schedule_reference,sample_reference,warm_reference_seed
from openarm_control.servo.encode_only import forbid_hardware_io,frozen_components,EncodeOnlyOwner

MS=1_000_000


class ClockCases(unittest.TestCase):
    def segment(self,start=1000*MS,q0=None,v0=None,accel=None):
        r=dict(tick_ns=start,dt_s=.05,reference_start_raw=np.zeros(7).tolist() if q0 is None else list(q0),
            reference_velocity_start_raw=np.zeros(7).tolist() if v0 is None else list(v0),
            reference_acceleration_raw=np.zeros(7).tolist() if accel is None else list(accel),
            source_kind='hold',sequence=None,row=None,observation_ns=None)
        return schedule_reference(r,start)

    def test_future_and_exhausted_segments_are_not_sampled(self):
        s=self.segment()
        for t in (999*MS,1050*MS+1):
            with self.assertRaises(ValueError):sample_reference(s,t)

    def test_forward_polynomial_is_causal_and_continuous(self):
        q0=np.zeros(7);v0=np.repeat(.01,7);acc=np.repeat(.02,7)
        s=self.segment(q0=q0,v0=v0,accel=acc)
        half=sample_reference(s,1025*MS)
        np.testing.assert_allclose(half['q'],q0+v0*.025+.5*acc*.025**2)
        end=sample_reference(s,1050*MS)
        next_segment=self.segment(start=1050*MS,q0=end['q'],v0=end['velocity'],accel=np.zeros(7))
        np.testing.assert_allclose(sample_reference(next_segment,1050*MS)['q'],end['q'])

    def test_late_policy_brakes_without_rewriting_source_time(self):
        event=dict(kind='action_shadow',tick_ns=1000*MS,observation_ns=440*MS)
        effective,reason=reserve_policy_headroom(event,50*MS,600*MS)
        self.assertEqual(effective['kind'],'hold');self.assertTrue(reason)
        self.assertEqual(effective['observation_ns'],event['observation_ns'])
        event['observation_ns']=450*MS
        self.assertEqual(reserve_policy_headroom(event,50*MS,600*MS)[0]['kind'],'action_shadow')

    def test_forward_age_cannot_be_relaxed(self):
        with self.assertRaises(ValueError):reserve_policy_headroom(dict(kind='hold'),50*MS,901*MS)
        with self.assertRaises(ValueError):reserve_policy_headroom(dict(kind='hold'),0,600*MS)

    def test_handoff_uses_held_target_not_measurement(self):
        row=dict(desired=[.1]*8,feedback=dict(qpos_rad=[.2]*8))
        np.testing.assert_array_equal(warm_reference_seed(row),row['desired'])
        self.assertFalse(np.array_equal(warm_reference_seed(row),row['feedback']['qpos_rad']))


class ZeroGravity:
    def gravity(self,raw):return np.zeros(8)


class EncodingCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__()
        try:
            p=Path(__file__).parent
            cls.modules=frozen_components(p/'baseline_manifest.json')
            third=json.loads((p/'evidence/step_03_final.json').read_text())
            replay=json.loads(Path(third['replay_summary']).read_text())
            events=[json.loads(x) for x in Path(replay['ingress_trace']).read_text().splitlines()]
            first=next(e['tick_ns'] for e in events if e['kind'] in ('hold','action_shadow'))
            with Path(replay['feedback_log']).open() as f:
                for line in f:
                    row=json.loads(line)
                    if row['timestamp_ns']>=first:cls.seed=row;break
            from adapter import LeftArmModel
            cls.model=LeftArmModel(Path(replay['geometry']).read_text())
        except Exception:
            cls.barrier.__exit__(*__import__('sys').exc_info());raise

    @classmethod
    def tearDownClass(cls):cls.barrier.__exit__(None,None,None)

    def owner(self):
        return EncodeOnlyOwner(self.modules,self.model,copy.deepcopy(self.seed),
                               self.seed['desired'][:7],ZeroGravity())

    def sample(self,owner,step=0,delta7=0.):
        now=owner.start_ns+step*50*MS
        q=np.array(self.seed['desired'][:7]);q[6]+=delta7
        return dict(q=q,velocity=np.zeros(7),published_ns=now,sampled_ns=now,
                    source_kind='hold',sequence=None,row=None,observation_ns=None)

    def feedback(self,owner,step=0):
        row=copy.deepcopy(self.seed);row['timestamp_ns']=owner.start_ns+step*50*MS
        row['feedback']['timestamp_ns']=row['timestamp_ns']-10*MS
        row['feedback']['axis_timestamp_ns']=[row['timestamp_ns']-10*MS]*8
        return row

    def test_warm_first_seven_commands_match_archived_nominal(self):
        o=self.owner();r=o.encode(self.sample(o),self.feedback(o))
        np.testing.assert_allclose([p['nominal_nm'] for p in r['packets'][:7]],self.seed['nominal_nm'][:7],rtol=0,atol=1e-9)

    def test_real_sdk_bytes_have_no_transmit_path(self):
        o=self.owner();r=o.encode(self.sample(o),self.feedback(o))
        self.assertTrue(all(len(bytes.fromhex(p['payload_hex']))==8 for p in r['packets']))
        self.assertEqual([p['can_id'] for p in r['packets']],list(range(1,9)))
        self.assertEqual(r['frames_transmitted'],0)
        self.assertFalse(r['packets'][7]['selected_for_arm_audit'])
        self.assertFalse(r['motor8_control_integrated'])

    def test_subquantum_steps_accumulate_without_invented_motion(self):
        o=self.owner();quantum=25/65535;codes=[]
        for step in range(12):
            r=o.encode(self.sample(o,step,delta7=step*.1*quantum),self.feedback(o,step))
            codes.append(r['packets'][6]['position_code'])
        self.assertLess(len(set(codes)),len(codes))
        self.assertGreater(len(set(codes)),1)

    def test_feedback_age_and_future_reference_rejected(self):
        o=self.owner();row=self.feedback(o);row['feedback']['timestamp_ns']=row['timestamp_ns']-101*MS
        with self.assertRaises(ValueError):o.encode(self.sample(o),row)
        o=self.owner();sample=self.sample(o);sample['published_ns']+=1
        with self.assertRaises(ValueError):o.encode(sample,self.feedback(o))

    def test_expired_policy_is_not_encoded_as_a_new_command(self):
        o=self.owner();sample=self.sample(o)
        sample.update(source_kind='action_shadow',observation_ns=sample['sampled_ns']-901*MS)
        with self.assertRaises(ValueError):o.encode(sample,self.feedback(o))

    def test_700ms_policy_reaches_sdk_with_fresh_feedback(self):
        o=self.owner();sample=self.sample(o)
        sample.update(source_kind='action_shadow',observation_ns=sample['sampled_ns']-700*MS)
        result=o.encode(sample,self.feedback(o))
        self.assertEqual(len(result['packets']),8);self.assertEqual(result['frames_transmitted'],0)

    def test_control_gap_cannot_be_hidden_by_fresh_feedback(self):
        o=self.owner();o.encode(self.sample(o),self.feedback(o))
        with self.assertRaises(ValueError):o.encode(self.sample(o,3),self.feedback(o,3))

    def test_torque_status_tracking_and_joint2_guards_are_preserved(self):
        for fault in ('torque','status','tracking','j2','owner'):
            with self.subTest(fault=fault):
                o=self.owner();row=self.feedback(o)
                if fault=='torque':row['feedback']['qtorque_nm'][3]=3.7
                if fault=='status':row['feedback']['motor_status_codes'][2]=0
                if fault=='tracking':row['feedback']['qpos_rad'][0]+=.02
                if fault=='j2':row['feedback']['qpos_rad'][1]=self.modules['plan']['joint2_origin_raw']+np.deg2rad(.6)
                if fault=='owner':row['feedback']['session']='other'
                with self.assertRaises(ValueError):o.encode(self.sample(o),row)

    def test_fault_is_latched_no_silent_retry(self):
        o=self.owner();row=self.feedback(o);row['feedback']['motor_status_codes'][0]=0
        with self.assertRaises(ValueError):o.encode(self.sample(o),row)
        with self.assertRaises(RuntimeError):o.encode(self.sample(o),self.feedback(o))

    def test_original_model_load_ceiling_not_raised_to_output_budget(self):
        o=self.owner()
        class ExcessModel:
            def gravity(self,raw):
                x=np.zeros(8);x[3]=2.1;return x
        o.dynamics=ExcessModel()
        with self.assertRaises(ValueError):o.encode(self.sample(o),self.feedback(o))

    def test_original_two_second_progress_stops_remain(self):
        o=self.owner();q=np.array(self.seed['feedback']['qpos_rad']);desired=q.copy();desired[3]+=.001
        items=[dict(nominal=0.,effort_limited=False) for _ in range(8)];items[3]['nominal']=2.
        axes=np.zeros(8,bool);axes[3]=True;direction=np.zeros(8);direction[3]=1.
        o.guard.check_progress(items,q,desired,0.,axes,direction)
        with self.assertRaises(ValueError):o.guard.check_progress(items,q,desired,2.1,axes,direction)
        from j2_progress import J2Progress
        p=J2Progress(q[1]);item=dict(nominal=.8,effort_limited=False)
        p.check(item,q[1],q[1]+.001,0.,1.)
        with self.assertRaises(ValueError):p.check(item,q[1],q[1]+.001,2.1,1.)

    def test_hardware_constructors_and_can_sockets_are_blocked(self):
        import openarm_can as oa
        with self.assertRaises(RuntimeError):oa.OpenArm('can1')
        with self.assertRaises(RuntimeError):oa.CANSocket('can1')
        with self.assertRaises(RuntimeError):socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)


if __name__=='__main__':unittest.main()
