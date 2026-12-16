"""The fake CANable: slcan on a pseudo-terminal, robotic_arm's simulated boards behind it. Opened as the plugin opens
the CANable - raw, from this process -, it answers slcan's opening, and a board's encoder read comes back as the homed
pose's reading its own homing record holds. On the default settings, never the arm's saved file."""

from __future__ import annotations

import os
import select
import time
import tty

import pytest

from arm_driver.fake_canable import FakeCanable, homed_counts, slcan_frame, slcan_line
from robotic_arm import config, homing, settings
from robotic_arm.joint import Joint


@pytest.fixture
def fake(tmp_path):
    with FakeCanable(tmp_path / "homing.json", settings.defaults()) as canable:
        fd = os.open(canable.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(fd)
        yield canable, fd, tmp_path / "homing.json"
        os.close(fd)


def answer(fd: int, text: bytes, lines: int = 1, timeout: float = 1.0) -> bytes:
    """Writes `text`, returns what comes back until `lines` line ends (CR or BEL) or `timeout`."""
    os.write(fd, text)
    got, deadline = b"", time.monotonic() + timeout
    while sum(got.count(end) for end in (b"\r", b"\a")) < lines and time.monotonic() < deadline:
        if select.select([fd], [], [], 0.05)[0]:
            got += os.read(fd, 4096)
    return got


def test_slcan_lines_both_ways():
    assert slcan_line(0x7FF, bytes([0xF5, 0x01])) == b"t7FF2F501\r"
    assert slcan_frame(b"t0012313B") == (1, bytes([0x31, 0x3B]))
    assert slcan_frame(b"t00123") is None         # cut short
    assert slcan_frame(b"T123456780") is None     # extended: not the boards'
    assert slcan_frame(b"S6") is None


def test_it_answers_slcans_opening_and_an_error(fake):
    _, fd, _ = fake
    assert answer(fd, b"C\r") == b"\r"
    assert answer(fd, b"S6\r") == b"\r"
    assert answer(fd, b"O\r") == b"\r"
    assert answer(fd, b"Q\r") == b"\a"


def test_a_board_reads_the_homed_pose_its_record_holds(fake):
    canable, fd, record_path = fake
    record = homing.load(record_path)
    for joint in config.JOINTS:
        assert joint.can_id is not None
        check = (joint.can_id + 0x31) & 0xFF
        reply = slcan_frame(answer(fd, f"t{joint.can_id:03X}231{check:02X}\r".encode()).strip(b"\r"))
        assert reply is not None and reply[0] == joint.can_id
        counts = int.from_bytes(reply[1][1:7], "big", signed=True)
        assert counts == record[joint.name].counts == homed_counts(joint, settings.defaults())
        assert record[joint.name].can_id == joint.can_id and record[joint.name].sign == joint.sign
        assert canable.boards.boards[joint.can_id].simulate   # it moves in time


@pytest.mark.parametrize("joint", config.JOINTS, ids=lambda j: j.name)
def test_the_homed_pose_is_every_joints_0(joint):
    """With a home angle saved, the record's switch at the encoder's zero: the reading is the joint's 0."""
    arm = settings.defaults().with_joint(joint.name, home_deg=12.5)
    saved = arm.joint(joint.name)
    reference = Joint(joint, settings=saved)
    entry = homing.Homed(joint.can_id or 0, joint.sign, 0, 0, "test", "now")
    reference.zero_deg = entry.zero_deg(saved.home(), reference.counts_per_deg)
    assert homed_counts(joint, arm) == reference.deg_to_counts(0.0)
