"""Synthetic keyboard events, saved owner snapshots and pure reference math."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from openarm_control.cli import main
from openarm_control.motion.cartesian_reference import ContinuousReference
from openarm_control.recording.demonstrations import replay_frames, validate_episode
from openarm_control.sensing.keyboard_teacher import KeyboardTeacher, preview_reference, replay_keyboard_events
from openarm_control.sensing.observations import publish_snapshot
from test_cartesian_reference import LinearOracle, registration


BASE = 1_800_000_000_000_000_000


def keyboard_fixture(root, count=5):
    profile = dict(schema="keyboard_teacher_profile_v1", session="keyboard-fixture", generation=1,
                   source="synthetic_fixture", action_space="libero_delta_7", frame="policy_world",
                   clock_domain="robot_host_unix_ns", deadman_key="space", input_timeout_ns=75_000_000,
                   bindings={"d":[.2,0,0,0,0,0,0], "a":[-.2,0,0,0,0,0,0],
                             "w":[0,.1,0,0,0,0,0], "r":[0,0,0,0,0,.3,0],
                             "c":[0,0,0,0,0,0,1], "v":[0,0,0,0,0,0,-1]})
    observations, ticks = [], []
    for sequence in range(count):
        now = BASE+sequence*50_000_000
        image = np.full((16,20,3), sequence*20, np.uint8)
        observations.append(publish_snapshot(
            root/"observations", session=profile["session"], sequence=sequence, generation=1,
            prompt="synthetic keyboard fixture", main_frame=(now-14_000_000,image),
            wrist_frame=(now-12_000_000,image+1), state_timestamp_ns=now-11_000_000,
            model_state=np.zeros(8), raw_motor_rad=np.zeros(8), created_ns=now-10_000_000,
            source_mode="synthetic_protocol_fixture"))
        feedback = dict(owner="openarm_left_runtime", interface="can1", session=profile["session"],
                        generation=1, timestamp_ns=now-2_000_000,
                        axis_timestamp_ns=[now-2_000_000]*8, qpos_rad=[0.]*8,
                        qvel_rad_s=[0.]*8, qtorque_nm=[0.]*8, motor_status_codes=[0]*8)
        ticks.append(dict(sequence=sequence, sampled_ns=now, phase="synthetic", feedback=feedback))
    return profile, observations, ticks


def event(identifier, offset, kind="key_down", key="d"):
    return dict(event_id=identifier, received_ns=BASE+offset, clock_domain="robot_host_unix_ns", kind=kind, key=key)


class KeyboardCases(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.profile,self.observations,self.ticks=keyboard_fixture(self.root)
        self.teacher=KeyboardTeacher(self.profile)
        p=patch("socket.socket", side_effect=AssertionError("Keyboard replay must not open devices or network"))
        p.start();self.addCleanup(p.stop)

    def arm(self):
        self.teacher.feed(event("deadman",-8_000_000,key="space"))
        self.teacher.feed(event("right",-7_000_000))

    def sample(self, index=0):
        tick=self.ticks[index]
        return self.teacher.sample(self.observations[index],tick["feedback"],tick["sampled_ns"],phase=tick["phase"])

    def test_explicit_key_map_produces_seven_values_and_preserves_input(self):
        self.arm()
        row=self.sample()
        self.assertEqual(row["teacher_action"]["values"],[.2,0,0,0,0,0,0])
        self.assertEqual(row["teacher_action"]["source"],"synthetic_fixture")
        self.assertEqual(row["teacher_action"]["observation_ns"],BASE-14_000_000)
        self.assertEqual(row["keyboard_input"]["events"][0]["event_id"],"deadman")
        self.assertEqual(row["owner_feedback"],self.ticks[0]["feedback"])
        self.assertFalse(row["hardware_access"])

    def test_no_deadman_means_zero_teacher_command(self):
        self.teacher.feed(event("right",-7_000_000))
        row=self.sample()
        self.assertEqual(row["keyboard_input"]["reason"],"deadman_released")
        self.assertEqual(row["teacher_action"]["values"],[0.]*7)

    def test_os_repeat_does_not_accumulate_delta(self):
        self.arm()
        self.teacher.feed(event("repeat",-6_000_000))
        self.assertEqual(self.sample()["teacher_action"]["values"][0],.2)

    def test_release_clears_motion_keys_and_requires_fresh_press(self):
        self.arm();self.sample()
        self.teacher.feed(event("up",10_000_000,"key_up","space"))
        self.teacher.feed(event("rearm",20_000_000,key="space"))
        self.assertEqual(self.sample(1)["teacher_action"]["values"],[0.]*7)

    def test_key_up_cancels_only_that_motion(self):
        self.arm()
        self.teacher.feed(event("up",-5_000_000,"key_up","d"))
        self.assertEqual(self.sample()["keyboard_input"]["reason"],"neutral")

    def test_focus_loss_clears_all_keys(self):
        self.arm()
        self.teacher.feed(event("focus",-1_000_000,"focus_lost",None))
        self.assertEqual(self.sample()["teacher_action"]["values"],[0.]*7)

    def test_stop_is_latched_and_cannot_be_rearmed_by_key_events(self):
        self.arm()
        self.teacher.feed(event("stop",-1_000_000,"stop",None))
        self.sample()
        self.teacher.feed(event("rearm",10_000_000,key="space"))
        self.teacher.feed(event("again",11_000_000))
        row=self.sample(1)
        self.assertEqual(row["keyboard_input"]["reason"],"stop_latched")
        self.assertEqual(row["teacher_action"]["values"],[0.]*7)

    def test_timeout_clears_pressed_keys_and_heartbeat_does_not_restore_them(self):
        self.arm();self.sample()
        self.assertEqual(self.sample(2)["keyboard_input"]["reason"],"input_timeout")
        self.teacher.feed(event("heartbeat",101_000_000,"heartbeat",None))
        self.assertEqual(self.sample(3)["teacher_action"]["values"],[0.]*7)

    def test_long_input_gap_clears_keys_before_heartbeat_even_without_sampling(self):
        self.arm()
        self.teacher.feed(event("heartbeat",100_000_000,"heartbeat",None))
        self.assertEqual(self.sample(2)["keyboard_input"]["reason"],"deadman_released")

    def test_opposite_keys_cancel_and_other_axes_are_independent(self):
        self.arm()
        self.teacher.feed(event("left",-6_000_000,key="a"))
        self.teacher.feed(event("up",-5_000_000,key="w"))
        self.assertEqual(self.sample()["teacher_action"]["values"],[0,.1,0,0,0,0,0])

    def test_combined_overrange_is_rejected_without_silent_clipping(self):
        p=copy.deepcopy(self.profile);p["bindings"]["d"]=[.8,0,0,0,0,0,0]
        p["bindings"]["b"]=[.8,0,0,0,0,0,0]
        self.teacher=KeyboardTeacher(p);self.arm()
        self.teacher.feed(event("b",-6_000_000,key="b"))
        with self.assertRaisesRegex(ValueError,"no silent clipping"):self.sample()

    def test_missing_physical_semantics_are_not_defaulted(self):
        for key in ("bindings","deadman_key","frame","input_timeout_ns","action_space"):
            p=copy.deepcopy(self.profile);p.pop(key)
            with self.assertRaises(ValueError):KeyboardTeacher(p)

    def test_bad_event_clock_duplicate_id_and_backdating_rejected(self):
        self.arm()
        with self.assertRaisesRegex(ValueError,"repeated"):self.teacher.feed(event("right",-6_000_000))
        wrong=event("wrong",-6_000_000);wrong["clock_domain"]="windows_host_ns"
        with self.assertRaisesRegex(ValueError,"robot host"):self.teacher.feed(wrong)
        self.sample()
        with self.assertRaisesRegex(ValueError,"Backdated"):self.teacher.feed(event("old",-1))

    def test_unknown_key_and_future_input_are_rejected(self):
        with self.assertRaisesRegex(ValueError,"Unmapped"):self.teacher.feed(event("unknown",-5,key="unbound"))
        self.teacher.feed(event("future",1_000_000))
        with self.assertRaisesRegex(ValueError,"future keyboard"):self.sample()

    def test_wrong_owner_interface_session_or_generation_is_rejected(self):
        for key,value in (("owner","other"),("interface","can0"),("session","other"),("generation",2)):
            old=self.ticks[0]["feedback"][key];self.ticks[0]["feedback"][key]=value
            with self.assertRaisesRegex(ValueError,"bound left owner"):self.sample()
            self.ticks[0]["feedback"][key]=old

    def test_axis_feedback_must_be_complete_and_fresh(self):
        self.ticks[0]["feedback"]["axis_timestamp_ns"][3]=BASE-101_000_000
        with self.assertRaisesRegex(ValueError,"stale owner"):self.sample()

    def test_stale_observation_and_reused_sequence_are_rejected(self):
        self.ticks[0]["sampled_ns"]=BASE+151_000_000
        with self.assertRaisesRegex(ValueError,"Observation is stale"):self.sample()
        self.ticks[0]["sampled_ns"]=BASE
        self.sample()
        with self.assertRaises(ValueError):self.sample()

    def test_synthetic_observation_cannot_be_relabelled_human(self):
        p=copy.deepcopy(self.profile);p["source"]="human_teleoperation";self.teacher=KeyboardTeacher(p)
        with self.assertRaisesRegex(ValueError,"provenance"):self.sample()

    def test_preview_reuses_existing_scale_rotation_and_explicit_source(self):
        self.arm();self.teacher.feed(event("rotate",-6_000_000,key="r"))
        row=self.sample()
        planner=ContinuousReference(LinearOracle(),registration(),np.zeros(8),session=self.profile["session"])
        result=preview_reference(planner,row)
        np.testing.assert_allclose(result["native_delta"],[.01,0,0,0,0,.15])
        self.assertEqual(result["source_kind"],"keyboard_teacher")
        self.assertEqual(result["teacher_command_id"],row["teacher_action"]["command_id"])
        self.assertFalse(result["execution_eligible"])
        self.assertNotIn("prediction_timing",result)

    def test_release_uses_continuous_braking_not_pose_reset(self):
        self.arm()
        planner=ContinuousReference(LinearOracle(),registration(),np.zeros(8),session=self.profile["session"])
        first=preview_reference(planner,self.sample())
        self.teacher.feed(event("up",20_000_000,"key_up","d"))
        second=preview_reference(planner,self.sample(1))
        np.testing.assert_allclose(second["reference_start_raw"],first["reference_raw"])
        self.assertEqual(second["source_kind"],"hold")

    def test_gripper_input_is_intent_not_arm_axis_seven_or_motor_command(self):
        self.teacher.feed(event("deadman",-8_000_000,key="space"))
        self.teacher.feed(event("close",-7_000_000,key="c"))
        planner=ContinuousReference(LinearOracle(),registration(),np.zeros(8),session=self.profile["session"])
        result=preview_reference(planner,self.sample())
        np.testing.assert_allclose(result["reference_raw"],np.zeros(7),atol=1e-12)
        self.assertEqual(result["gripper_intent"],"close")
        self.assertFalse(result["motor8_reference_generated"])

    def test_preview_rejects_live_provider_or_duck_typed_sink(self):
        with self.assertRaisesRegex(TypeError,"pure ContinuousReference"):preview_reference(object(),self.sample())

    def write_inputs(self, trailing=False):
        inputs=[event("deadman",-8_000_000,key="space"),event("right",-7_000_000),
                event("release",49_000_000,"key_up","d"),event("stop",99_000_000,"stop",None)]
        if trailing:inputs.append(event("late",200_000_000,"heartbeat",None))
        for name,value in (("events.jsonl",inputs),("samples.jsonl",self.ticks[:3])):
            (self.root/name).write_text("".join(json.dumps(x)+"\n" for x in value),encoding="utf-8")
        (self.root/"profile.json").write_text(json.dumps(self.profile),encoding="utf-8")

    def test_file_replay_preserves_events_feedback_and_packs_verified_episode(self):
        self.write_inputs()
        result=replay_keyboard_events(self.root/"observations",self.root/"events.jsonl",
            self.root/"samples.jsonl",self.root/"profile.json",self.root/"out",
            episode_id="keyboard-test",task="synthetic")
        self.assertEqual(result["steps"],3)
        self.assertFalse(result["live_owner_connected"])
        self.assertFalse(result["training_ready"])
        self.assertTrue(validate_episode(self.root/"out/episode")["passed"])
        rows=list(replay_frames(self.root/"out/episode"))
        self.assertEqual([r[0]["teacher_action"]["values"][0] for r in rows],[.2,0,0])
        self.assertEqual((self.root/"events.jsonl").read_bytes(),(self.root/"out/keyboard_events.jsonl").read_bytes())

    def test_unconsumed_terminal_events_are_not_silently_lost(self):
        self.write_inputs(trailing=True)
        with self.assertRaisesRegex(ValueError,"terminal sample"):
            replay_keyboard_events(self.root/"observations",self.root/"events.jsonl",
                self.root/"samples.jsonl",self.root/"profile.json",self.root/"out",
                episode_id="keyboard-test",task="synthetic")
        self.assertFalse((self.root/"out").exists())

    def test_cli_runs_only_saved_event_path(self):
        self.write_inputs()
        args=["replay-keyboard","--observations",str(self.root/"observations"),
              "--events",str(self.root/"events.jsonl"),"--samples",str(self.root/"samples.jsonl"),
              "--profile",str(self.root/"profile.json"),"--output",str(self.root/"out"),
              "--episode-id","keyboard-cli","--task","synthetic"]
        with patch.object(sys,"argv",["openarm-control"]+args),contextlib.redirect_stdout(io.StringIO()) as output:
            code=main()
        self.assertEqual(code,0,output.getvalue())
        self.assertFalse(json.loads(output.getvalue())["live_owner_connected"])


if __name__=="__main__":
    unittest.main()
