"""Offline J8 packet regressions. The installed SDK test uses only its encoder."""

import importlib
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "collection"))
import gripper_mit as jaw


class Motor:
    def __init__(self, kind="DM4310", motor_id=8):
        self.kind = kind
        self.motor_id = motor_id

    def get_motor_type(self):
        return self.kind

    def get_send_can_id(self):
        return self.motor_id

    @staticmethod
    def get_limit_param(kind):
        return SimpleNamespace(tMax=10.0, vMax={"DM8009": 45., "DM4340": 10., "DM4310": 30.}[kind])


def encode(motor, param):
    kp, kd, _, _, torque = param
    kp_code = int(kp * 4095 / 500)
    kd_code = int(kd * 4095 / 5)
    maximum = Motor.get_limit_param(motor.get_motor_type()).tMax
    torque_code = int((torque + maximum) * 4095 / (2 * maximum))
    data = [0, 0, 0, kp_code >> 8, kp_code & 255, kd_code >> 4,
            ((kd_code & 15) << 4) | (torque_code >> 8), torque_code & 255]
    return SimpleNamespace(send_can_id=motor.get_send_can_id(), data=data)


def protocol_fixture():
    return SimpleNamespace(MotorType=SimpleNamespace(DM4310="DM4310"), Motor=Motor,
                           MITParam=lambda *fields: fields,
                           CanPacketEncoder=SimpleNamespace(create_mit_control_command=encode))


class JawTest(unittest.TestCase):
    def setUp(self):
        self.sdk = protocol_fixture()
        self.motor = Motor()
        self.args = dict(target_raw_rad=.6, measured_raw_rad=.3, velocity_rad_s=0.,
                         measured_torque_nm=.05, feedback_ns=1_000_000_000, kp=10., kd=.2,
                         now_ns=1_010_000_000)

    def command(self, **changes):
        return jaw.gripper_command(self.sdk, self.motor, **(self.args | changes))

    def test_contact_with_persistent_position_error(self):
        for target, direction in [(.78, 1), (.025, -1)]:
            for requested_limit in [.09, .20, 1., 5.]:
                param, wire = self.command(target_raw_rad=target, measured_torque_nm=.34,
                                           torque_limit_nm=requested_limit)
                self.assertEqual(param[:2], (0., 0.))
                limit = min(requested_limit, .20)
                self.assertLessEqual(direction * wire, limit)
                self.assertGreater(direction * wire, limit - 20 / 4095)

    def test_velocity_feedback_opposes_motion_and_zero_uses_nearest_code(self):
        for velocity in [-.2, 0., .2]:
            _, wire = self.command(target_raw_rad=.3, velocity_rad_s=velocity)
            self.assertAlmostEqual(wire, -.2 * velocity, delta=10 / 4095 + 1e-12)

    def test_budget_must_allow_a_wire_code(self):
        for limit in [0., -1., .001, math.nan, math.inf]:
            with self.subTest(limit=limit), self.assertRaises(ValueError):
                self.command(torque_limit_nm=limit)
        _, wire = self.command(torque_limit_nm=.003)
        self.assertLessEqual(abs(wire), .003)

    def test_feedback_threshold_both_directions(self):
        for sign in [-1, 1]:
            self.command(measured_torque_nm=sign * .35)
            with self.assertRaises(ValueError):
                self.command(measured_torque_nm=sign * .350001)
        for value in [math.nan, math.inf]:
            with self.assertRaises(ValueError):
                jaw.check_gripper_feedback(value)

    def test_age_checked_after_encoding_as_well_as_before(self):
        self.command(now_ns=1_100_000_000)
        for now in [999_999_999, 1_100_000_001]:
            with self.assertRaises(ValueError):
                self.command(now_ns=now)
        with patch.object(jaw.time, "time_ns", side_effect=[1_090_000_000, 1_100_000_001]):
            with self.assertRaises(ValueError):
                self.command(now_ns=None)

    def test_invalid_gains_feedback_and_motor_identity(self):
        for fields in [dict(kp=-1.), dict(kd=-.1), dict(kp=math.nan), dict(target_raw_rad=math.inf),
                       dict(measured_raw_rad=math.nan), dict(velocity_rad_s=math.nan)]:
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                self.command(**fields)
        for self.motor in [Motor("DM4340"), Motor(motor_id=7)]:
            with self.assertRaises(ValueError):
                self.command()

    def test_rejects_unexpected_gains_torque_bytes_address_or_length(self):
        for damage in [lambda p: p.data.__setitem__(4, 1), lambda p: p.data.__setitem__(6, 16),
                       lambda p: p.data.__setitem__(7, p.data[7] ^ 1), lambda p: p.data.pop(),
                       lambda p: setattr(p, "send_can_id", 7)]:
            def altered(motor, param):
                packet = encode(motor, param)
                damage(packet)
                return packet

            self.sdk.CanPacketEncoder.create_mit_control_command = altered
            with self.assertRaises(ValueError):
                self.command()

    def test_native_sdk_wire_encoding_if_installed(self):
        try:
            sdk = importlib.import_module("openarm_can")
        except ModuleNotFoundError as exc:
            if exc.name != "openarm_can":
                raise
            self.skipTest("Native openarm_can unavailable on this host")
        if not getattr(sdk, "__file__", None):
            self.skipTest("A sibling test installed its offline SDK fixture")
        self.sdk = sdk
        self.motor = sdk.Motor(sdk.MotorType.DM4310, 8, 24)
        max_torque = sdk.Motor.get_limit_param(sdk.MotorType.DM4310).tMax
        for target in [.025, .299, .3, .303, .78]:
            for limit in [.08, .20, 1.]:
                param, wire = self.command(target_raw_rad=target, torque_limit_nm=limit)
                packet = sdk.CanPacketEncoder.create_mit_control_command(self.motor, param)
                data = bytes(packet.data)
                self.assertEqual(packet.send_can_id, 8)
                self.assertEqual((data[3] & 15, data[4], data[5], data[6] >> 4), (0, 0, 0, 0))
                code = ((data[6] & 15) << 8) | data[7]
                self.assertAlmostEqual(wire, code * (2 * max_torque) / 4095 - max_torque)
                self.assertLessEqual(abs(wire), min(limit, .20))


if __name__ == "__main__":
    unittest.main()
