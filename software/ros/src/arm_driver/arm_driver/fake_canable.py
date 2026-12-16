"""A CANable that is not there: a pseudo-terminal speaking slcan, with robotic_arm's simulated boards behind it - the
dashboard's --fake ones, moving in time - so the real arm's plugin and its C++ library run exactly as they will on the
arm, and only the port differs (the user's choice, software/ros/plan.md step 4.5; robot makers test their drivers so:
UR's URSim plays the robot on the network). No hardware: nothing here opens a real port.

    pixi run drive-fake      the fake CANable, then MoveIt on the real arm's plugin behind it (`drive_fake` below)

The fake arm starts homed, at rest in the homed pose (every joint's 0): each board's encoder where the saved settings
put that pose, and a homing record of its own - in a folder of the run's, never this machine's record - saying so. It
answers slcan's opening ("C", "S6", "O") and hands each "t" line to the boards on python-can's virtual bus, their
replies back as "t" lines. Not the firmware (robotic_arm.fake's notes): a move ramps by the manual's rule.
"""

from __future__ import annotations

import contextlib
import datetime
import os
import select
import subprocess
import sys
import tempfile
import threading
import tty
from collections.abc import Sequence
from pathlib import Path
from typing import Self

from arm_driver.real_arm import counts_per_deg
from robotic_arm import config, homing
from robotic_arm.can_interface import CANInterface
from robotic_arm.fake import FakeBoard, FakeBoards
from robotic_arm.settings import ArmSettings, load

HOW = "fake CANable"   # the record's homing text


def homed_counts(joint: config.JointConfig, settings: ArmSettings) -> int:
    """The encoder's reading with the joint at its 0, homed at its switch (switch_counts 0: the home angle at the
    encoder's zero) - Joint.deg_to_counts(0)."""
    return round(-joint.sign * settings.joint(joint.name).home() * counts_per_deg(joint))


def slcan_frame(line: bytes) -> tuple[int, bytes] | None:
    """A "t" line's id and bytes; None for anything else."""
    try:
        if line[:1] != b"t" or len(line) < 5:
            return None
        can_id, size = int(line[1:4], 16), int(line[4:5], 16)
        data = bytes.fromhex(line[5:5 + 2 * size].decode("ascii"))
    except ValueError:
        return None
    return (can_id, data) if len(data) == size <= 8 else None


def slcan_line(can_id: int, data: bytes) -> bytes:
    return f"t{can_id:03X}{len(data)}{data.hex().upper()}\r".encode("ascii")


class FakeCanable:
    """The fake CANable and its boards; `path` is the port to open. Writes the fake arm's homing record to `record`."""

    def __init__(self, record: Path, settings: ArmSettings | None = None):
        settings = load() if settings is None else settings
        self._far, self._near = os.openpty()
        tty.setraw(self._near)   # bytes as they are: the plugin sets its end raw too
        self.path = os.ttyname(self._near)
        channel = f"fake-canable-{os.getpid()}-{id(self)}"
        joints = [j for j in config.JOINTS if j.can_id is not None]
        start = {j.name: homed_counts(j, settings) for j in joints}
        self.boards = FakeBoards(channel, [FakeBoard(j.can_id, simulate=True, position=start[j.name])
                                           for j in joints if j.can_id is not None])
        self._can = CANInterface(channel, "virtual", bitrate=None)
        now = datetime.datetime.now(datetime.UTC).isoformat(timespec="seconds")
        homing.save({j.name: homing.Homed(j.can_id, j.sign, 0, start[j.name], HOW, now)
                     for j in joints if j.can_id is not None}, record)
        self._write_lock = threading.Lock()
        self._stop = threading.Event()
        self._threads = [threading.Thread(target=self._from_host, name="FakeCanable.in", daemon=True),
                         threading.Thread(target=self._to_host, name="FakeCanable.out", daemon=True)]
        for thread in self._threads:
            thread.start()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def close(self) -> None:
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=2.0)
        self._can.close()
        self.boards.close()
        os.close(self._near)
        os.close(self._far)

    def _write(self, data: bytes) -> None:
        with self._write_lock:
            os.write(self._far, data)

    def _from_host(self) -> None:
        pending = b""
        while not self._stop.is_set():
            if not select.select([self._far], [], [], 0.05)[0]:
                continue
            try:
                pending += os.read(self._far, 4096)
            except OSError:
                return
            *lines, pending = pending.split(b"\r")
            for line in lines:
                frame = slcan_frame(line)
                if frame is not None:
                    self._can.send(*frame)
                elif line[:1] in (b"C", b"O", b"S"):
                    self._write(b"\r")   # slcan's acknowledgement
                elif line:
                    self._write(b"\a")   # slcan's error: no "\r" after it

    def _to_host(self) -> None:
        while not self._stop.is_set():
            frame = self._can.receive(timeout=0.05)
            if frame is not None:
                with contextlib.suppress(OSError):
                    self._write(slcan_line(frame.can_id, frame.data))


def drive_fake(argv: Sequence[str] | None = None) -> int:
    """The fake CANable, then `ros2 launch arm_bringup moveit.launch.py hardware:=real` on it, with any launch
    arguments given (rviz:=false ...); the fake goes when the launch has ended (it answers the plugin's last F7s)."""
    args = list(sys.argv[1:] if argv is None else argv)
    with tempfile.TemporaryDirectory(prefix="drive-fake-") as run, FakeCanable(Path(run) / "homing.json") as fake:
        print(f"[drive_fake] a fake CANable on {fake.path}: the arm's six boards simulated, homed, at the homed pose",
              flush=True)
        launch = subprocess.Popen(["ros2", "launch", "arm_bringup", "moveit.launch.py", "hardware:=real",
                                   f"port:={fake.path}", f"homing_record:={Path(run) / 'homing.json'}", *args])
        while True:
            try:
                return launch.wait()
            except KeyboardInterrupt:
                continue   # Ctrl+C reached the launch too: it is stopping, its plugin stopping the boards


def main() -> None:
    sys.exit(drive_fake())
