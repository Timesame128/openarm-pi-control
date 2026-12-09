"""Offline checks for shared workspace imports, CAN discovery and API errors."""
import errno
from importlib import import_module
from pathlib import Path
import socket
import sys

import pytest

TEACHING = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TEACHING / "collection"))
sys.path.append(str(TEACHING.parent / "src"))

from openarm_motor_manager import errors
from openarm_motor_manager.can import CANChannel, CANManager


def test_public_api_and_original_imports_share_implementations():
    import openarm_motor_manager as manager
    from openarm_motor_manager import api, arm, robot
    assert manager.Arm is api.Arm is arm.Arm
    assert manager.MotorStatus is api.MotorStatus is arm.MotorStatus
    assert manager.Robot is api.Robot is robot.Robot
    assert manager.OperationResult is api.OperationResult is robot.OperationResult
    assert manager.CANManager is api.CANManager is CANManager
    assert api.errors is errors and api.OpenArmError is errors.OpenArmError
    for side, cls in (("left", manager.LeftArm), ("right", manager.RightArm)):
        bound, original = cls(), manager.Arm(side)
        assert isinstance(bound, manager.Arm) and bound.session is None
        assert (bound.side, bound.interface, bound.path) == (side, original.interface, original.path)


def test_legacy_imports_resolve_to_workspace_modules():
    for old, package in (
        ("teleop_limits", "openarm_motor_manager.utils"),
        ("joint_reference", "openarm_ros2.openarm"),
        ("gripper_mit", "openarm_ros2.openarm_hardware"),
        ("vr_pose", "openarm_teleop_vr.openarm_teleop_vr"),
        ("pico_udp", "openarm_teleop_vr.openarm_teleop_bridge_vr"),
        ("recorder", "openarm_tools.openarm_teach"),
        ("export_pi05", "openarm_vla.openarm_lerobot"),
    ):
        assert import_module(old) is import_module(f"{package}.{old}")


def test_deployed_assets_are_shared():
    import teleop_limits
    from openarm_description import BIMANUAL_XML

    assert teleop_limits.DEFAULT_CONFIG == TEACHING / "configs/left-safe-native.yaml"
    assert BIMANUAL_XML == TEACHING / "lib/openarm_mujoco/v2/openarm_bimanual.xml"
    assert BIMANUAL_XML.is_file() and teleop_limits.DEFAULT_CONFIG.is_file()


def _interface(root, name, *, flags="0x81", mtu=72, kind=280):
    entry = root / name
    entry.mkdir(parents=True)
    (entry / "type").write_text(f"{kind}\n")
    if kind == 280:
        (entry / "flags").write_text(f"{flags}\n")
        (entry / "mtu").write_text(f"{mtu}\n")
    return entry


def test_can_discovery_reads_only_sysfs_and_pairs_by_number(tmp_path, monkeypatch):
    def no_socket(*args, **kwargs):
        pytest.fail("CAN discovery must not open sockets")

    monkeypatch.setattr(socket, "socket", no_socket)
    manager = CANManager(tmp_path)
    assert manager.discover() == ()
    _interface(tmp_path, "eth0", kind=1)
    _interface(tmp_path, "can11")
    _interface(tmp_path, "can1", flags="0x80")
    _interface(tmp_path, "can0", mtu=16)
    for name in ("can10", "can4", "can3", "arm0", "arm1", "vxcan0", "vcan1"):
        _interface(tmp_path, name)
    channels = manager.discover()
    assert [c.name for c in channels if c.name.startswith("can")] == [
        "can0", "can1", "can3", "can4", "can10", "can11"]
    assert CANChannel("can0", True, False) in channels
    assert CANChannel("can1", False, True) in channels
    assert {c.name for c in channels if c.virtual} == {"vcan1", "vxcan0"}
    assert {c.name for c in channels if not c.name.startswith("can")} == {
        "arm0", "arm1", "vcan1", "vxcan0"}
    assert CANManager.pair_can_channels(reversed(channels)) == (
        {"right_arm": "can0", "left_arm": "can1"},
        {"right_arm": "can10", "left_arm": "can11"},
    )


def test_can_statistics_are_live_read_only_and_report_missing_counters(tmp_path, monkeypatch):
    monkeypatch.setattr(socket, "socket", lambda *a, **kw: pytest.fail("unexpected socket"))
    manager = CANManager(tmp_path)
    entry = _interface(tmp_path, "can1")
    stats = entry / "statistics"
    stats.mkdir()
    channel, = manager.discover()
    for name, count in (("rx_packets", 101), ("tx_packets", 98), ("rx_errors", 0),
                        ("tx_errors", 1), ("rx_dropped", 2)):
        (stats / name).write_text(str(count))
    assert manager.communication_status(channel) == dict(
        rx_packets=101, tx_packets=98, rx_errors=0, tx_errors=1, rx_dropped=2, tx_dropped=None)
    (stats / "rx_packets").write_text("104")
    assert manager.communication_status(channel)["rx_packets"] == 104
    with pytest.raises(errors.InvalidParameterError):
        manager.communication_status(CANChannel("../can1", True, True))
    (entry / "type").write_text("1")
    with pytest.raises(errors.CANInitializationError):
        manager.communication_status(channel)


def test_can_renamed_virtual_interface_is_not_paired(tmp_path, monkeypatch):
    _interface(tmp_path, "can0")
    renamed = _interface(tmp_path, "can1")
    # Simulate the sysfs link target without requiring Windows symlink privileges.
    resolve = Path.resolve

    def resolve_interface(path, *args, **kwargs):
        if path == renamed:
            return tmp_path / "devices/virtual/net/can1"
        return resolve(path, *args, **kwargs)

    monkeypatch.setattr(Path, "resolve", resolve_interface)
    channels = CANManager(tmp_path).discover()
    assert channels == (CANChannel("can0", True, True), CANChannel("can1", True, True, True))
    assert CANManager.pair_can_channels(channels) == ()


def test_can_discovery_reports_invalid_metadata_and_input(tmp_path):
    manager = CANManager(tmp_path / "net")
    with pytest.raises(errors.CANInitializationError) as missing:
        manager.discover()
    assert isinstance(missing.value.__cause__, FileNotFoundError)
    _interface(manager.root, "can0", flags="bad-flags")
    with pytest.raises(errors.CANInitializationError) as malformed:
        manager.discover()
    assert isinstance(malformed.value.__cause__, ValueError)
    with pytest.raises(errors.InvalidParameterError):
        manager.pair_can_channels(["can0", "can1"])


@pytest.mark.parametrize(("code", "kind"), [
    (errno.ENODEV, errors.CANInitializationError),
    (errno.ENOBUFS, errors.CANTransmissionError),
    (errno.ENETDOWN, errors.ConnectionLostError),
    (errno.ETIMEDOUT, errors.CANTimeoutError),
    (errno.EIO, errors.CANError),
])
def test_can_error_classification_preserves_cause(code, kind):
    original = OSError(code, "simulated CAN failure")
    error = errors.classify_error(original, side="left", joint=8)
    assert type(error) is kind
    assert error.__cause__ is original
    assert (error.side, error.joint) == ("left", 8)
    assert (error.original_type, error.original_message) == (type(original).__name__, str(original))


def test_classification_retains_explicit_motor_error_and_joint():
    motor = errors.MotorFaultError("fault", joint=4)
    assert errors.classify_error(motor, side="left", joint=8) is motor
    assert (motor.side, motor.joint) == ("left", 4)
    wrapper = RuntimeError("driver stopped")
    wrapper.__cause__ = motor
    classified = errors.classify_error(wrapper, side="right", joint=1)
    assert isinstance(classified, errors.MotorFaultError)
    assert classified.__cause__ is wrapper
    assert (classified.side, classified.joint) == ("left", 4)
