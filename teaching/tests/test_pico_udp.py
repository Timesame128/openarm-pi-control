"""PICO 6.x UDP packets through the preview and the live input adapter. No CAN."""
import socket
import sys
import time
from unittest.mock import patch

import numpy as np
import pytest

from test_left_collection import Bus, ROOT
from pico_udp import PicoLink
from vr_launch import PreviewArm
from vr_link import Link, make_link
from vr_node import Session
from vr_pose import FRAME_NS

PEER = "127.0.0.1"
T = 9_500_000_000


def packet(tag, t, xyz="0 0 0", grip=0, trigger=0, buttons="0 0 0 0", rate="0.1", q="0 0 0 1"):
    return f"{tag} {xyz} {q} {trigger} {grip} {buttons} {rate} {t}\n".encode()


def send(link, tag, t, **kwargs):
    link.packet(packet(tag, t, **kwargs), PEER, time.monotonic_ns())


def test_apk_relative_pose_and_absolute_jaws_do_not_cross_or_rescale():
    link = PicoLink("both", PEER, preview=True)
    left, right = PreviewArm("left"), PreviewArm("right")
    for i, grip in enumerate([0, 1, 1]):
        send(link, "LEFT", T+i, grip=grip, xyz="0 0 -.02" if i == 2 else "0 0 0",
             trigger=.6 if i == 2 else 0, buttons="0 0 1 0")
        send(link, "RIGHT", T+i, grip=grip, xyz="0 .03 0" if i == 2 else "0 0 0",
             buttons="1 0 1 1" if i == 2 else "0 0 0 0")
        left.update(link.read("left"), time.monotonic_ns())
        right.update(link.read("right"), time.monotonic_ns())
    np.testing.assert_allclose(left.pose[:3], [.02, 0, 0])
    np.testing.assert_allclose(right.pose[:3], [0, 0, .03])
    assert left.opening == pytest.approx(.4) and right.opening == 1
    assert link.read("left").record and not link.read("right").record
    assert not link.read("right").fail and link.speed_percent == 100


@pytest.mark.parametrize("side", ["left", "right"])
def test_apk_absolute_opening_on_first_grip_release_and_regrip(side):
    link = PicoLink("both", PEER, preview=True)
    arm = PreviewArm(side)
    for i, (grip, trigger, expected) in enumerate([
        (0, .9, 1.), (1, .75, .25), (0, 0., .25), (1, .5, .5),
        (1, 1., 0.), (0, 0., 0.), (1, 0., 1.),
    ]):
        send(link, side.upper(), T+i, grip=grip, trigger=trigger)
        arm.update(link.read(side), time.monotonic_ns())
        assert arm.opening == pytest.approx(expected)


def test_right_a_only_in_left_live_and_no_remote_enable(tmp_path):
    link = PicoLink("left", PEER)
    bus = Bus([])
    session = Session(bus, link, tmp_path)
    send(link, "R", T, grip=1, trigger=1, buttons="0 1 1 1")
    session.start()
    assert link.read("left") is link.read("right") is None and not bus.outputs
    send(link, "L", T, buttons="1 0 0 1", rate="")
    left = link.read("left")
    assert left.fail and not left.record and link.speed_percent == 10
    for i, (button, expected) in enumerate([(0,10), (1,100), (1,100), (0,100), (1,10)], 1):
        send(link, "RIGHT", T+i, grip=1, trigger=.9, buttons=f"{button} 1 1 1")
        session.tick()
        assert link.speed_percent == expected and link.read("right") is None
        assert link.read("left") is left and not bus.outputs


def test_timeout_per_hand_duplicate_and_delayed_frames():
    link = PicoLink("both", PEER, preview=True)
    with patch("time.monotonic_ns", return_value=T) as now:
        send(link, "LEFT", T)
        send(link, "RIGHT", T)
        send(link, "RIGHT", T+1, buttons="1 0 0 0")
        assert link.speed_percent == 100
        left = link.read("left")
        now.return_value += 100_000_000
        send(link, "LEFT", T, grip=1)
        send(link, "LEFT", T-1, grip=1)
        assert link.read("left") is left
        send(link, "RIGHT", now.return_value, buttons="1 0 0 0")
        now.return_value += 60_000_000
        send(link, "RIGHT", now.return_value, buttons="1 0 0 0")
        assert link.read("left") is None and link.read("right").grip is False
        send(link, "LEFT", T+1, grip=1)
        assert link.read("left") is None
        send(link, "LEFT", now.return_value, grip=1)
        assert link.read("left").generation != left.generation
        now.return_value += FRAME_NS + 1
        send(link, "LEFT", now.return_value)
        assert link.read("right") is None and link.speed_percent == 10
        send(link, "RIGHT", now.return_value, buttons="1 0 0 0")
        assert link.speed_percent == 10


@pytest.mark.parametrize("invalid", [dict(q="0 0 0 0"), dict(xyz="nan 0 0"), dict(trigger=1.1),
                                     dict(grip=-.2), dict(buttons="1 0 0 2")])
def test_invalid_controller_drops_its_own_anchor(invalid):
    link = PicoLink("both", PEER, preview=True)
    send(link, "LEFT", T)
    send(link, "RIGHT", T)
    send(link, "LEFT", T+1, **invalid)
    assert link.read("left") is None and link.read("right") is not None


def test_source_mode_and_recenter_do_not_jump():
    link = PicoLink("left", PEER)
    link.packet(packet("LEFT", T), "127.0.0.2", time.monotonic_ns())
    link.packet(packet("LEFT", T), PEER, time.monotonic_ns() - FRAME_NS - 1)
    assert link.read("left") is None
    send(link, "LEFT_ABS", T)
    first = link.read("left")
    send(link, "LEFT", T+1, grip=1, xyz="5 5 5")
    link.packet(b"HEAD 0 0 0 0 0 0 1 100", PEER, time.monotonic_ns())
    assert link.read("left") is first
    link.packet(b"CFG POSE_MODE 1 100", PEER, time.monotonic_ns())
    assert link.read("left") is None
    send(link, "LEFT_ABS", T+2, grip=1)
    assert link.read("left").generation != first.generation
    link.packet(b"CALIBRATE_DONE 123", PEER, time.monotonic_ns())
    assert link.read("left") is None


def test_native_default_and_webxr_fallback(monkeypatch):
    import vr_launch
    monkeypatch.setenv("OPENARM_VR_INPUT", "webxr")
    monkeypatch.setenv("OPENARM_PICO_SOURCE", PEER)
    with patch("vr_launch.preview", side_effect=lambda hand: make_link(hand, True)):
        monkeypatch.setattr(sys, "argv", ["vr.sh", "--preview"])
        link = vr_launch.main()
        assert isinstance(link, PicoLink) and link.source == "192.168.142.1"
        monkeypatch.setattr(sys, "argv", ["vr.sh", "--input", "webxr"])
        assert type(vr_launch.main()) is Link


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="Linux kernel arrival timestamp")
def test_udp_listener_and_relay(monkeypatch):
    import pico_udp
    from test_left_collection import module
    relay = module("pico_relay", ROOT / "pico_relay.py")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as incoming, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as outgoing:
        incoming.bind((PEER, 0))
        incoming.settimeout(.2)
        monkeypatch.setattr(pico_udp, "PORT", 0)
        link = PicoLink("both", PEER, preview=True)
        link.start()
        try:
            sender.sendto(packet("LEFT", time.monotonic_ns()), incoming.getsockname())
            relay.forward(incoming, outgoing, PEER, link.endpoint, iter([False, True]).__next__)
            until = time.monotonic() + 1
            while link.read("left") is None and time.monotonic() < until:
                time.sleep(.005)
            assert link.read("left") is not None
            time.sleep(.2)
            assert link.read("left") is None
        finally:
            link.should_exit = True
            link.thread.join(1)
            assert not link.thread.is_alive()
