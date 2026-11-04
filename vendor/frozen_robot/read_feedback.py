"""Read native encoder feedback without enabling motors or changing control modes."""
import argparse
import json
import math
import select
import socket
import struct
import time

import openarm_can as oa


def open_reader(interface):
    arm = oa.OpenArm(interface, True)
    types = [oa.MotorType.DM8009, oa.MotorType.DM8009,
             oa.MotorType.DM4340, oa.MotorType.DM4340,
             oa.MotorType.DM4310, oa.MotorType.DM4310,
             oa.MotorType.DM4310, oa.MotorType.DM4310]
    # All eight axes are registered for decoding only. An explicitly empty
    # control_modes vector avoids writing a control-mode register to the gripper.
    arm.init_arm_motors(types, list(range(1, 9)), list(range(0x11, 0x19)), [])
    arm.set_callback_mode_all(oa.CallbackMode.STATE)
    monitor = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    monitor.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    monitor.setsockopt(
        socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
        b"".join(struct.pack("=II", i, 0x7FF) for i in range(0x11, 0x19)),
    )
    monitor.bind((interface,))
    monitor.setblocking(False)
    return arm, monitor


def read_snapshot(reader, interface):
    arm, monitor = reader
    # Require fresh reply packets on every sample, rather than trusting cached
    # SDK positions after a disconnected cable or a missing motor.
    while True:
        try:
            monitor.recv(72)
        except BlockingIOError:
            break
    arm.refresh_all()  # Official 0xCC state request; no enable or motion.
    remaining = set(range(0x11, 0x19))
    observed = []
    deadline = time.monotonic() + 0.25
    while remaining:
        wait = deadline - time.monotonic()
        if wait <= 0 or not select.select([monitor], [], [], wait)[0]:
            raise RuntimeError(f"Missing fresh motor replies: {sorted(remaining)}; observed {observed}")
        frame = monitor.recv(72)
        can_id, length = struct.unpack_from("=IB", frame)
        observed.append((hex(can_id), length, frame[8:8 + length].hex()))
        if length == 8 and len(frame) >= 16:
            remaining.discard(can_id)
    arm.recv_all(5000)
    motors = arm.get_arm().get_motors()
    snapshot = {
        "timestamp_ns": time.time_ns(),
        "interface": interface,
        "joint_order": [f"motor_{i}" for i in range(1, 9)],
        "qpos_rad": [m.get_position() for m in motors],
        "qvel_rad_s": [m.get_velocity() for m in motors],
        "qtorque_nm": [m.get_torque() for m in motors],
        "mos_temperature_c": [m.get_state_tmos() for m in motors],
        "rotor_temperature_c": [m.get_state_trotor() for m in motors],
        "motor_status_codes": [int(m.get_error_code()) for m in motors],
    }
    if len(motors) != 8 or not all(math.isfinite(q) for q in snapshot["qpos_rad"]):
        raise RuntimeError("Not all eight motors returned finite position feedback")
    return snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", choices=["can0", "can1"], default="can1")
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--dora", action="store_true")
    args = parser.parse_args()
    arm = open_reader(args.interface)
    if not args.dora:
        for _ in range(args.count):
            print(json.dumps(read_snapshot(arm, args.interface)), flush=True)
            time.sleep(0.085)
        return

    import dora
    import pyarrow as pa
    node = dora.Node()
    position_type = pa.struct({"qpos": pa.list_(pa.float32())})
    for event in node:
        if event["type"] != "INPUT" or event["id"] != "tick":
            continue
        state = read_snapshot(arm, args.interface)
        node.send_output(
            "position", pa.array([{"qpos": state["qpos_rad"]}], type=position_type),
            {"observation_timestamp": state["timestamp_ns"]},
        )


if __name__ == "__main__":
    main()
