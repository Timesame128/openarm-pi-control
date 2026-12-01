"""Offline upstream reuse/lifecycle tests; no Dora runtime or physical devices."""
import ast
import contextlib
import copy
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import numpy as np
from unittest.mock import patch

from openarm_control.cli import main
from openarm_control.compat import dora_collection as upstream
from openarm_control.sensing.dora_collection import (
    DoraOfflineCollection, dora_keyboard_profile, decode_dora_qpos, replay_dora_collection)
from openarm_control.recording.demonstrations import replay_frames, validate_episode
from test_keyboard_teacher import BASE, event, keyboard_fixture


class ArrowFixture:
    def __init__(self, rows):self.rows=rows
    def to_pylist(self):return copy.deepcopy(self.rows)


class DoraCollectionCases(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup);self.root=Path(temp.name)
        base,self.observations,self.ticks=keyboard_fixture(self.root)
        self.profile=dora_keyboard_profile(base,translation_m=.01,yaw_deg=5.)
        self.session=DoraOfflineCollection(self.profile)
        for tick in self.ticks:
            tick["feedback"].update(phase="READY",motor_status_codes=[1]*8)
        p=patch("socket.socket",side_effect=AssertionError("Offline reuse must not access sockets"))
        p.start();self.addCleanup(p.stop)

    def command(self, value, offset, *, channel="command", identifier=None, metadata=None):
        self.session.command(event_id=identifier or f"{channel}:{value}:{offset}",channel=channel,value=value,
                             received_ns=BASE+offset,metadata=metadata)

    def start(self):
        self.command("start",-30_000_000,metadata={"episode_number":4,"task_index":2})
        self.command("start",-20_000_000,channel="arm_command")
        return self.sample(0)

    def sample(self, index):
        t=self.ticks[index]
        return self.session.sample(self.observations[index],t["feedback"],t["sampled_ns"],phase="synthetic")

    def press(self, offset=1_000_000):
        self.session.key_event(event(f"deadman:{offset}",offset,key="space"))
        self.session.key_event(event(f"move:{offset}",offset+1,key="w"))

    def test_original_key_layout_is_reused_with_explicit_current_units(self):
        self.assertEqual(set(self.profile["bindings"]),set(upstream.CARTESIAN_KEY_MAP))
        np.testing.assert_allclose(self.profile["bindings"]["w"],[.2,0,0,0,0,0,0],atol=1e-15)
        np.testing.assert_allclose(self.profile["bindings"]["a"],[0,.2,0,0,0,0,0],atol=1e-15)
        self.assertAlmostEqual(self.profile["bindings"]["j"][5],5*3.141592653589793/180/.5)
        self.assertEqual(self.profile["bindings"]["g"][-1],1)
        self.assertEqual(self.profile["bindings"]["h"][-1],-1)

    def test_no_old_right_arm_step_or_gripper_limits_are_defaulted(self):
        for distance,angle in ((0,5),(.051,5),(.01,30),(float("nan"),5),(.01,False)):
            with self.assertRaises(ValueError):dora_keyboard_profile(self.profile,translation_m=distance,yaw_deg=angle)

    def test_reused_parser_accepts_struct_flat_and_nested_payloads(self):
        for payload in ([{"qpos":list(range(8))}],list(range(8)),[list(range(8))],
                        [{"new_position":list(range(8))}],[{"position":list(range(8))}],[{"qpos":None,"new_position":list(range(8))}]):
            self.assertEqual(decode_dora_qpos(ArrowFixture(payload)),[float(x) for x in range(8)])

    def test_reused_parser_is_bounded_by_shape_and_finite_validation(self):
        for payload in ([{"qpos":[0]*7}],[{"qpos":[float("nan")]*8}],[{"qpos":[True]*8}],[{"qpos":[True,0,0,0,0,0,0,0]}],[{"qpos":["1"]*8}],[],[{"pose":[0]*8}]):
            with self.assertRaises(ValueError):decode_dora_qpos(ArrowFixture(payload))

    def test_reused_episode_and_ui_state_are_real_independent_instances(self):
        self.start()
        self.assertIsInstance(self.session.episode,upstream.Episode)
        self.assertIsInstance(self.session.state,upstream.State)
        other=upstream.Episode();other.left_observations.append([1.]*8)
        self.assertEqual(len(self.session.episode.left_observations),1)
        self.assertEqual(self.session.episode.left_actions,[])
        self.assertEqual(self.session.episode.right_observations,[])

    def test_recording_start_does_not_start_arm_or_accept_keyboard(self):
        self.command("start",-30_000_000,metadata={"episode_number":0,"task_index":0})
        self.assertTrue(self.session.state.collecting)
        self.assertEqual(self.session.gate,"PAUSED")
        with self.assertRaises(ValueError):self.session.key_event(event("key",-25_000_000,key="w"))
        with self.assertRaises(ValueError):self.sample(0)
        self.assertFalse(self.session.audit[-1]["hardware_command_sent"])

    def test_first_post_start_sample_requires_fresh_data_and_is_neutral(self):
        row=self.start()
        self.assertEqual(row["teacher_action"]["values"],[0.]*7)
        self.assertEqual(self.session.gate,"READY")
        self.assertEqual(self.session.state.arm_status_left,"saved_owner_ready_not_live")

    def test_keys_are_not_queued_before_fresh_owner_binding(self):
        self.command("start",-30_000_000,metadata={"episode_number":0,"task_index":0})
        self.command("start",-20_000_000,channel="arm_command")
        with self.assertRaises(ValueError):self.session.key_event(event("early",-10_000_000,key="w"))
        self.assertEqual(self.sample(0)["teacher_action"]["values"],[0.]*7)

    def test_pause_keeps_recording_state_but_invalidates_keyboard_target(self):
        self.start();self.press();self.sample(1)
        self.command("stop",51_000_000,channel="arm_command")
        self.assertTrue(self.session.state.collecting)
        self.assertIsNone(self.session.teacher)
        with self.assertRaises(ValueError):self.sample(2)

    def test_resume_does_not_replay_old_held_keys_or_targets(self):
        self.start();self.press()
        self.assertAlmostEqual(self.sample(1)["teacher_action"]["values"][0],.2)
        self.command("stop",51_000_000,channel="arm_command")
        self.command("start",60_000_000,channel="arm_command")
        self.assertEqual(self.sample(2)["teacher_action"]["values"],[0.]*7)
        self.press(101_000_000)
        self.assertAlmostEqual(self.sample(3)["teacher_action"]["values"][0],.2)

    def test_old_events_and_duplicate_ids_cannot_cross_resume(self):
        self.start();self.press();self.sample(1)
        self.command("stop",51_000_000,channel="arm_command")
        self.command("start",60_000_000,channel="arm_command");self.sample(2)
        with self.assertRaises(ValueError):self.session.key_event(event("old",2,key="w"))
        with self.assertRaises(ValueError):self.session.key_event(event("move:1000000",101_000_000,key="w"))

    def test_resume_rejects_old_sensor_timestamps_despite_new_feedback(self):
        self.start()
        self.command("stop",1_000_000,channel="arm_command")
        self.command("start",40_000_000,channel="arm_command")
        with self.assertRaisesRegex(ValueError,"new sensor"):self.sample(1)
        self.assertEqual(self.session.gate,"PAUSED")

    def test_resume_rejects_old_axis_feedback(self):
        self.start();self.command("stop",1_000_000,channel="arm_command")
        self.command("start",20_000_000,channel="arm_command")
        self.ticks[1]["feedback"]["axis_timestamp_ns"][2]=BASE
        with self.assertRaisesRegex(ValueError,"new sensor"):self.sample(1)
        self.assertIsNone(self.session.teacher)

    def test_unready_or_disabled_saved_owner_cannot_open_gate(self):
        for field,value in (("phase","RAMPING"),("motor_status_codes",[0]*8)):
            session=DoraOfflineCollection(self.profile)
            session.command(event_id="a",channel="command",value="start",received_ns=BASE-30_000_000,
                            metadata={"episode_number":0,"task_index":0})
            session.command(event_id="b",channel="arm_command",value="start",received_ns=BASE-20_000_000)
            feedback=copy.deepcopy(self.ticks[0]["feedback"]);feedback[field]=value
            with self.assertRaisesRegex(ValueError,"not ready"):session.sample(self.observations[0],feedback,BASE,phase="test")

    def test_owner_generation_change_rejects_instead_of_silent_rebind(self):
        self.start();self.ticks[1]["feedback"]["generation"]=2
        with self.assertRaisesRegex(ValueError,"bound left owner"):self.sample(1)
        self.assertEqual(self.session.gate,"PAUSED")

    def test_feedback_fault_clears_input_and_requires_explicit_resume(self):
        self.start();self.press()
        self.ticks[1]["feedback"]["axis_timestamp_ns"][0]=BASE-200_000_000
        with self.assertRaises(ValueError):self.sample(1)
        self.assertEqual(self.session.gate,"PAUSED")
        self.assertIsNone(self.session.teacher)
        with self.assertRaises(ValueError):self.sample(2)
        self.assertEqual(len(self.session.rows),1)

    def test_duplicate_start_and_idle_finish_do_not_lose_records(self):
        for value in ("success","fail","cancel"):
            with self.assertRaises(ValueError):self.command(value,-40_000_000)
        self.start();saved=copy.deepcopy(self.session.rows)
        with self.assertRaises(ValueError):self.command("start",1_000_000,metadata={"episode_number":9,"task_index":9})
        self.assertEqual(self.session.rows,saved)
        self.assertEqual(self.session.episode.number,4)

    def test_duplicate_arm_start_and_unknown_channels_rejected(self):
        self.start()
        with self.assertRaises(ValueError):self.command("start",1,channel="arm_command")
        with self.assertRaises(ValueError):self.command("pause",1)
        with self.assertRaises(ValueError):self.command("start",1,channel="other")

    def test_empty_success_rejected_but_cancel_preserves_audit_without_fake_frames(self):
        self.command("start",-30_000_000,metadata={"episode_number":0,"task_index":0})
        with self.assertRaisesRegex(ValueError,"Empty"):self.command("success",-20_000_000)
        self.command("cancel",-10_000_000)
        result=self.session.export(self.root/"observations",self.root/"out",episode_id="cancelled",task="synthetic")
        self.assertEqual(result["disposition"],"discarded_preserved_for_audit")
        self.assertIsNone(result["archive"])
        self.assertTrue((self.root/"out/protocol_audit.jsonl").exists())
        self.assertFalse((self.root/"out/episode").exists())

    def test_quit_aborts_recording_without_claiming_hardware_stop(self):
        self.start();self.command("quit",1)
        self.assertEqual(self.session.outcome,"aborted")
        self.assertEqual(self.session.gate,"CLOSED")
        self.assertFalse(self.session.state.running)
        self.assertTrue(all(not r["hardware_command_sent"] for r in self.session.audit))
        with self.assertRaises(ValueError):self.command("start",2)

    def test_finish_requires_new_adapter_and_preserves_old_episode(self):
        self.start();self.command("success",1)
        with self.assertRaises(ValueError):self.command("start",2,metadata={"episode_number":5,"task_index":2})
        self.assertEqual(self.session.episode.number,4)
        self.assertTrue(self.session.episode.success)

    def test_export_keeps_teacher_distinct_from_executed_joint_action(self):
        self.start();self.press();self.sample(1);self.command("success",51_000_000)
        result=self.session.export(self.root/"observations",self.root/"out",episode_id="complete",task="synthetic")
        self.assertTrue(validate_episode(self.root/"out/episode")["passed"])
        original=json.loads((self.root/"out/upstream_episode_container.json").read_text())
        self.assertEqual(original["left_actions"],[])
        self.assertEqual(len(original["left_observations"]),2)
        rows=list(replay_frames(self.root/"out/episode"))
        self.assertEqual(len(rows[1][0]["teacher_action"]["values"]),7)
        self.assertFalse(result["live_owner_connected"])
        self.assertFalse(result["training_ready"])
        for name,digest in result["files_sha256"].items():
            self.assertEqual(hashlib.sha256((self.root/"out"/name).read_bytes()).hexdigest(),digest)
        with self.assertRaises(FileExistsError):
            self.session.export(self.root/"observations",self.root/"out",episode_id="complete",task="synthetic")

    def test_unfinished_episode_has_no_export(self):
        self.start()
        with self.assertRaises(ValueError):self.session.export(self.root/"observations",self.root/"out",episode_id="x",task="synthetic")
        self.assertFalse((self.root/"out").exists())

    def trace(self):
        def command(value, offset, channel="command",metadata=None):
            return dict(type="command",event_id=f"{channel}:{offset}",channel=channel,value=value,
                        received_ns=BASE+offset,metadata=metadata)
        def sample(index):
            t=copy.deepcopy(self.ticks[index])
            t.update(type="sample")
            t["feedback"]["dora_qpos_payload"]=[{"qpos":t["feedback"].pop("qpos_rad")}]
            return t
        return [command("start",-30_000_000,metadata={"episode_number":1,"task_index":0}),
                command("start",-20_000_000,"arm_command"),sample(0),
                dict(type="keyboard",event=event("deadman",1,key="space")),
                dict(type="keyboard",event=event("move",2,key="w")),sample(1),
                command("stop",51_000_000,"arm_command"),command("start",60_000_000,"arm_command"),
                sample(2),command("success",101_000_000)]

    def test_file_and_cli_replay_preserve_pause_resume_and_dora_payload(self):
        (self.root/"profile.json").write_text(json.dumps(self.profile),encoding="utf-8")
        (self.root/"events.jsonl").write_text("".join(json.dumps(r)+"\n" for r in self.trace()),encoding="utf-8")
        args=["replay-dora-collection","--observations",str(self.root/"observations"),
              "--events",str(self.root/"events.jsonl"),"--profile",str(self.root/"profile.json"),
              "--output",str(self.root/"out"),"--episode-id","dora-test","--task","synthetic"]
        with patch.object(sys,"argv",["openarm-control"]+args),contextlib.redirect_stdout(io.StringIO()) as out:
            code=main()
        self.assertEqual(code,0,out.getvalue())
        self.assertEqual(json.loads(out.getvalue())["steps"],3)
        rows=list(replay_frames(self.root/"out/episode"))
        np.testing.assert_allclose([r[0]["teacher_action"]["values"][0] for r in rows],[0,.2,0],atol=1e-15)

    def test_conflicting_canonical_and_dora_feedback_is_not_overwritten(self):
        trace=self.trace()
        trace[2]["feedback"]["qpos_rad"]=[1.]*8
        (self.root/"profile.json").write_text(json.dumps(self.profile),encoding="utf-8")
        (self.root/"events.jsonl").write_text("".join(json.dumps(r)+"\n" for r in trace),encoding="utf-8")
        with self.assertRaisesRegex(ValueError,"Conflicting"):
            replay_dora_collection(self.root/"observations",self.root/"events.jsonl",self.root/"profile.json",
                                   self.root/"out",episode_id="conflict",task="synthetic")
        self.assertFalse((self.root/"out").exists())

    def test_copied_definitions_match_manifest_without_upstream_checkout(self):
        root=Path(__file__).resolve().parents[1]
        manifest=json.loads((root/"vendor/dora_collection/sources.json").read_text())
        path=root/manifest["destination"];raw=path.read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(),manifest["destination_sha256"])
        text=raw.decode("utf-8");lines=text.splitlines();nodes=ast.parse(text).body
        for item in manifest["components"]:
            node=next(n for n in nodes if getattr(n,"name",None)==item["symbol"] or
                      isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id==item["symbol"])
            start=min([node.lineno]+[d.lineno for d in getattr(node,"decorator_list",[])])
            code="\n".join(lines[start-1:node.end_lineno])
            self.assertEqual(hashlib.sha256(code.encode()).hexdigest(),item["extracted_sha256"])
        self.assertTrue((root/"vendor/dora_collection/LICENSE").is_file())

    def test_import_does_not_load_dora_arrow_gui_or_hardware_runtime(self):
        code="import sys; import openarm_control.sensing.dora_collection; assert not any(x in sys.modules for x in ['dora','pyarrow','tkinter','openarm_control.hardware.native_can'])"
        result=subprocess.run([sys.executable,"-B","-c",code],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)


if __name__=="__main__":
    unittest.main()
