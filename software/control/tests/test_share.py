"""The live joint angles for another program (dashboard/share.py): a one-way UDP stream that never counts as the page.
On the simulated boards only."""

from __future__ import annotations

import json
import socket
import time
from collections.abc import Callable, Generator, Iterator
from contextlib import contextmanager
from typing import Any

import pytest

from robotic_arm import settings
from robotic_arm.can_interface import CANInterface
from robotic_arm.dashboard import server, share
from robotic_arm.dashboard.rig import Rig
from robotic_arm.dashboard.saved import ArmSettingsFile
from robotic_arm.fake import FakeBoards

ELBOW = 3


def wait_until(pred: Callable[[], object], timeout: float = 3.0) -> None:
    deadline = time.monotonic() + timeout
    while not pred():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        time.sleep(0.01)


@pytest.fixture
def sim(channel: str) -> Iterator[FakeBoards]:
    with server.fake_boards(channel) as boards:
        yield boards


@pytest.fixture
def rig(channel: str, sim: FakeBoards) -> Iterator[Rig]:
    can = CANInterface(channel, "virtual", bitrate=None)
    mapped = settings.defaults().with_joint("elbow_pitch", urdf_offset_deg=89.41, urdf_direction=-1)
    r = Rig(can, joint_speed=60.0, arm_settings=ArmSettingsFile(mapped))
    r.add_motor("elbow_pitch", ELBOW)
    b = r.bench()
    wait_until(lambda: b.readout.counts is not None and not b._zero_pending and not b._zeroing)
    yield r
    r.close()
    can.close()


@pytest.fixture
def listener() -> Iterator[socket.socket]:
    """The other program: a UDP socket on a free port of this computer."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2.0)
    yield sock
    sock.close()


def next_where(sock: socket.socket, pred: Callable[[dict[str, Any]], bool], timeout: float = 3.0) -> dict[str, Any]:
    """The first datagram that `pred` takes."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        data, _ = sock.recvfrom(65536)
        message = json.loads(data)
        if pred(message):
            return message
    raise AssertionError("no such datagram in time")


def test_each_datagram_carries_every_joint_with_its_urdf_angle_and_reading_time(rig, sim, listener):
    b = rig.bench()
    sim.boards[ELBOW].position = 10 * 1024                       # the elbow: 10 deg from the encoder's zero
    wait_until(lambda: b.readout.counts == 10 * 1024)
    deg = b.value_now()
    assert deg is not None
    with share_to(rig, listener):
        message = next_where(listener, lambda m: m["joints"]["elbow_pitch"]["deg"] == pytest.approx(deg))
    assert message["v"] == share.VERSION and message["simulated"] is False
    elbow = message["joints"]["elbow_pitch"]
    assert elbow["urdf_deg"] == pytest.approx(89.41 - deg)        # urdf_offset_deg + urdf_direction x deg
    assert abs(elbow["t_ns"] - time.time_ns()) < 2e9 and elbow["t_ns"] <= message["t_ns"]   # time.time_ns()'s clock
    assert elbow["online"] is True and elbow["homed"] is False and elbow["referenced"] is False


def test_a_homed_joint_is_said_so(rig, listener):
    rig.bench().homed()                                           # the board's own homing succeeded
    with share_to(rig, listener):
        elbow = next_where(listener, lambda m: m["joints"]["elbow_pitch"]["homed"])["joints"]["elbow_pitch"]
    assert elbow["referenced"] is True


def test_bench_mode_sends_no_angle(rig, listener):
    rig.bench().set_mode("bench")                                 # a motor alone, not a joint
    with share_to(rig, listener):
        elbow = next_where(listener, lambda m: True)["joints"]["elbow_pitch"]
    assert elbow["deg"] is None and elbow["urdf_deg"] is None and elbow["t_ns"] is None


def test_the_stream_never_counts_as_the_page(rig, listener):
    b = rig.bench()
    before = b._last_page
    with share_to(rig, listener):
        for _ in range(5):
            next_where(listener, lambda m: True)
    assert b._last_page == before                                 # the page-silence stop still sees silence


def test_nobody_listening_costs_nothing(rig):
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()                                                 # a port nothing listens on
    stream = share.AngleStream(rig, port).start()
    try:
        time.sleep(0.3)
        assert stream._thread.is_alive()                          # it goes on sending, dropping each
    finally:
        stream.close()


@contextmanager
def share_to(rig: Rig, listener: socket.socket) -> Generator[share.AngleStream]:
    """An AngleStream from `rig` to `listener`'s port while the block runs."""
    stream = share.AngleStream(rig, listener.getsockname()[1]).start()
    try:
        yield stream
    finally:
        stream.close()
