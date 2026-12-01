# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Dora node: mink-based differential IK solver for OpenArm.

Accepts end-effector pose targets and solves joint angles via mink's QP-based
differential IK. Both arms share one mink.Configuration and one QP solve per
step.

Pose convention:  float32[8] = [px, py, pz, qw, qx, qy, qz, gripper_angle]
Inputs:
  target_right – [{"pose": float32[8]}]  right EE target pose + gripper angle
  target_left  – [{"pose": float32[8]}]  left  EE target pose + gripper angle
  position     – [{"qpos": float32[16]}] current joint state right[8]+left[8]
                 (optional sync)
  Flat float32 arrays are also accepted for all inputs.

Outputs:
  position_right – [{"qpos": float32[8]}] solved right arm joint angles
  position_left  – [{"qpos": float32[8]}] solved left arm joint angles
  status         – ["ready"] on startup
"""

from __future__ import annotations

import argparse
import time

import dora
import numpy as np
import pyarrow as pa

from openarm_control import (
    Kinematics,
    register_common_args,
    register_ik_args,
    ik_params_from_args,
    setup_from_args,
)


_QPOS_STRUCT_TYPE = pa.struct({"qpos": pa.list_(pa.float32())})


def build_qpos_output(qpos: np.ndarray) -> pa.Array:
    """Wrap joint angles as a length-1 StructArray: [{"qpos": [...]}]."""
    return pa.array([{"qpos": qpos}], type=_QPOS_STRUCT_TYPE)


def extract_values(value: pa.Array, key: str) -> np.ndarray:
    """Read `key` from a length-1 StructArray, or a flat array as-is."""
    if pa.types.is_struct(value.type):
        value = value.field(key)[0].values
    return np.array(value, dtype=np.float32)


def _run(args: argparse.Namespace) -> None:
    kin = Kinematics(setup_from_args(args), ik_params_from_args(args))

    node = dora.Node()
    node.send_output("status", pa.array(["ready"]))

    epoch = None
    terminal = False
    synced = False
    sample_ns = 0
    anchor_pose = None
    held_gripper = None
    last_seq = 0
    for event in node:
        if event["type"] != "INPUT":
            continue

        eid = event["id"]
        metadata = event.get("metadata", {})
        if eid in {"finish_return", "session"}:
            if eid == "session":
                row = event["value"].to_pylist()[0]
                candidate = row.get("start_epoch")
                if row.get("phase") in {"idle", "ready"} and epoch is None:
                    continue
                if row.get("phase") == "active" and candidate and not terminal:
                    if epoch is None:
                        capture = row.get("captured_qpos")
                        capture_ns = row.get("captured_sample_time_ns")
                        if (not isinstance(capture,list) or len(capture)!=8
                            or not all(isinstance(x,(int,float)) and np.isfinite(x) for x in capture)
                            or not isinstance(capture_ns,int) or capture_ns<=0):
                            terminal = True
                            continue
                        epoch = candidate
                        captured_qpos = np.asarray(capture,dtype=np.float64)
                        anchor_pose = kin.fk("left",captured_qpos)
                        held_gripper = float(captured_qpos[7])
                    elif candidate != epoch:
                        terminal = True
                    continue
            terminal = True
            synced = False
            continue
        if terminal or not epoch or metadata.get("start_epoch") != epoch:
            continue
        stamp = metadata.get("sample_time_ns", 0)
        if not 0 <= time.time_ns() - stamp <= 200_000_000:
            continue
        if eid == "target_left":
            seq = metadata.get("command_seq", 0)
            if (not synced or not isinstance(seq,int) or seq <= last_seq or anchor_pose is None
                or not 0 <= time.time_ns()-sample_ns <= 200_000_000):
                continue
            values = extract_values(event["value"], "pose")
            if (values.shape != (8,) or not np.all(np.isfinite(values))
                or np.linalg.norm(values[:3]-anchor_pose[:3]) > .005 + 1e-6
                or not np.allclose(values[3:7],anchor_pose[3:7],atol=1e-6)
                or abs(values[7]-held_gripper) > 1e-6):
                continue
            last_seq = seq
        elif eid not in {"position_left"}:
            continue

        if eid == "position":
            values = extract_values(event["value"], "qpos")
            if values.shape == (16,):
                kin.sync(values)
            continue

        # --------------------------------------------------
        # Single-arm real-qpos synchronization
        #
        # In right-only mode follower-right publishes qpos[8],
        # while Kinematics.sync() normally expects
        # right[8] + left[8] = qpos[16].
        #
        # Update only the requested real arm inside the
        # existing IK configuration and preserve the other
        # arm's current internal configuration.
        # --------------------------------------------------

        if eid == "position_right" and "right" in kin.setup.sides:
            values = extract_values(event["value"], "qpos")

            if values.shape != (8,) or not np.all(np.isfinite(values)):
                print(
                    f"Warning: expected position_right[8], "
                    f"got {values.shape}. Skipping."
                )
                continue

            solver = kin._require_ik()
            qpos = solver._config.data.qpos.copy()

            solver._joint_resolver.set_qpos(
                qpos,
                values,
                "right",
            )

            solver._config.update(q=qpos)
            continue

        if eid == "position_left" and "left" in kin.setup.sides:
            values = extract_values(event["value"], "qpos")

            if values.shape != (8,) or not np.all(np.isfinite(values)):
                print(
                    f"Warning: expected position_left[8], "
                    f"got {values.shape}. Skipping."
                )
                continue

            solver = kin._require_ik()
            qpos = solver._config.data.qpos.copy()

            solver._joint_resolver.set_qpos(
                qpos,
                values,
                "left",
            )

            solver._config.update(q=qpos)
            synced = True
            sample_ns = stamp
            continue

        if eid == "target_right" and "right" in kin.setup.sides:
            values = extract_values(event["value"], "pose")
            if values.shape != (8,) or not np.all(np.isfinite(values)):
                print(
                    f"Warning: expected target_right[8], got {values.shape}. Skipping."
                )
                continue
            pose = values[:7]
            gripper_angle = values[7]
            kin.set_target("right", pose)
            kin.set_gripper("right", gripper_angle)

        elif eid == "target_left" and "left" in kin.setup.sides:
            values = extract_values(event["value"], "pose")
            if values.shape != (8,) or not np.all(np.isfinite(values)):
                print(
                    f"Warning: expected target_left[8], got {values.shape}. Skipping."
                )
                continue
            pose = values[:7]
            gripper_angle = values[7]
            kin.set_target("left", pose)
            kin.set_gripper("left", gripper_angle)

        else:
            continue

        if not kin.ready():
            continue

        result = kin.solve()
        if result is None:
            continue

        if not np.all(np.isfinite(result)) or result.shape != (16,):
            continue
        result[15] = held_gripper
        ts = dict(metadata)
        ts["sample_time_ns"] = min(sample_ns, stamp)
        node.send_output("position_right", build_qpos_output(result[:8]), ts)
        node.send_output("position_left", build_qpos_output(result[8:16]), ts)


def main() -> None:
    """Inverse kinematics for OpenArm."""
    parser = argparse.ArgumentParser(
        description="Mink IK dora node – OpenArm end-effector pose → joint angles"
    )
    register_common_args(parser)
    register_ik_args(parser)
    args = parser.parse_args()
    _run(args)


if __name__ == "__main__":
    main()
