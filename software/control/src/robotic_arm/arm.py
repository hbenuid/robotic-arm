"""Layer 4: the arm's joints on one bus - send to every board, then collect their replies.

Every multi-board operation sends all its frames first and only then waits, so a board that does not answer delays
no other board's command. Every move is checked against the arm's saved settings (settings.py: arm_settings.json,
loaded by default) and the caller's limits. Waiting for moves, trajectories: the plan in docs/architecture.md.

**Homing is the user's** (the user's choices, 2026-12-06): only the user homes, from the dashboard, and no other
program moves the arm until all six joints were homed there and that homing still holds. So an Arm moves nothing
until `check_homing` passes against the homing record the dashboard writes (homing.py), and it never sends what
homes, zeroes, calibrates or restarts a board (USER_ONLY). `save_homing` (or leaving a `with Arm(...)` block) writes
the encoders' last readings back, so the dashboard started next keeps the homing.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Iterable, Mapping
from dataclasses import replace
from pathlib import Path
from types import TracebackType
from typing import Self

from can import CanError

from robotic_arm import homing
from robotic_arm.can_interface import CANInterface, Frame
from robotic_arm.config import JOINTS, REPLY_TIMEOUT_S, JointConfig
from robotic_arm.joint import Joint, JointLimits, JointSample
from robotic_arm.motor_driver import (
    Checksum,
    Cmd,
    MotorDriver,
    Reply,
    decode_encoder,
    emergency_stop_request,
    move_to_axis_request,
)
from robotic_arm.settings import ArmSettings, load

ESTOP_TIMEOUT_S = 0.25   # how long emergency_stop() waits for the boards' confirmations, after sending every stop

# What only the user sends, from the dashboard: it homes, moves a board's zero, calibrates or restarts it.
USER_ONLY = {Cmd.SET_HOME_PARAMS: "homing setup", Cmd.GO_HOME: "homing", Cmd.SET_ZERO: "Set zero",
             0x9A: "single-turn zero return", Cmd.CALIBRATE: "calibration", Cmd.RESTORE_DEFAULTS: "restoring defaults",
             Cmd.RESTART: "restart"}
# What moves a motor: sent only once check_homing has passed.
MOTION = {Cmd.MOVE_RELATIVE_AXIS, Cmd.MOVE_TO_AXIS, Cmd.SPEED, 0xFD, 0xFE, 0x4A, 0x4B}


class HomingError(RuntimeError):
    """The arm is not homed by the user (or that homing no longer holds), or a program asked for what only the user
    does: home it in the dashboard."""


class Arm:
    """The joints of `joints` (default: config.JOINTS) on `can`; a joint whose can_id is None has no board.

    `settings`: the arm's saved settings each joint checks its moves against - by default the repo's
    arm_settings.json (settings.load(), which raises SettingsError when the file is missing or broken); a test passes
    its own (settings.defaults(), say). A joint they do not name has no position limits.

    `homing_path`: the homing record `check_homing` reads and `save_homing` writes - by default this machine's
    (homing.default_path()); a test passes its own. Nothing moves until check_homing has passed (the module's notes).
    """

    def __init__(self, can: CANInterface, joints: Iterable[JointConfig] = JOINTS, checksum: Checksum = Checksum.SUM8,
                 settings: ArmSettings | None = None, homing_path: Path | None = None):
        self.can = can
        self.settings = load() if settings is None else settings
        self.homing_path = homing.default_path() if homing_path is None else homing_path
        self.homed = False   # check_homing passed: moves may go out
        self._homing: dict[str, homing.Homed] = {}
        self.joints: dict[str, Joint] = {}
        for config in joints:
            motor = None if config.can_id is None else MotorDriver(can, config.can_id, checksum)
            self.joints[config.name] = Joint(config, motor, settings=self.settings.joints.get(config.name))
        ids = [j.config.can_id for j in self.mapped]
        if len(ids) != len(set(ids)):
            raise ValueError(f"two joints share a CAN id: {ids}")

    def __enter__(self) -> Self:
        return self

    def __exit__(self, kind: type[BaseException] | None, error: BaseException | None,
                 trace: TracebackType | None) -> None:
        self.save_homing()

    def check_homing(self, timeout: float = REPLY_TIMEOUT_S) -> None:
        """Let moves go out: every joint of the arm (config.JOINTS, all six - the user's choice) has a board here,
        was homed by the user in the dashboard, and that homing holds (homing.holds: the same board and sign, its
        encoder where the record left it). Each joint's angles then count from its homing (Joint.zero_deg: the home
        angle at the switch's place on the encoder). Raises HomingError naming every joint that fails: the user homes
        the arm in the dashboard."""
        self.homed, self._homing = False, {}
        try:
            record = homing.load(self.homing_path)
        except ValueError as e:
            raise HomingError(f"{e}: home the arm in the dashboard") from e
        replies = self.request_all(bytes([Cmd.READ_ENCODER]), [j.name for j in self.mapped], timeout)
        problems = []
        for config in JOINTS:
            joint = self.joints.get(config.name)
            if joint is None or joint.motor is None:
                problems.append(f"{config.name}: no board for it here")
                continue
            reply = replies.get(config.name)
            counts = None if reply is None else decode_encoder(reply)
            why = homing.holds(record.get(config.name), joint.config.can_id, joint.config.sign, counts)
            if why is not None:
                problems.append(f"{config.name}: {why}")
        if problems:
            raise HomingError("the arm is not homed - home it in the dashboard (" + "; ".join(problems) + ")")
        for config in JOINTS:
            joint, entry = self.joints[config.name], record[config.name]
            home = 0.0 if joint.settings is None else joint.settings.home()
            joint.zero_deg = entry.zero_deg(home, joint.counts_per_deg)
            self._homing[config.name] = entry
        self.homed = True

    def save_homing(self, timeout: float = REPLY_TIMEOUT_S) -> None:
        """Before this program lets go of the bus: the encoders' last readings into the homing record, so the
        dashboard started next (or another program) finds the user's homing still holds. Only once check_homing has
        passed; a board that does not answer keeps its reading before (check_homing then fails if it moved)."""
        if not self.homed:
            return
        samples = self.read_positions(list(self._homing), timeout)
        record = {name: replace(entry, counts=samples[name].counts) if name in samples else entry
                  for name, entry in self._homing.items()}
        homing.save(record, self.homing_path)
        self._homing = record

    def _guard(self, data: bytes) -> None:
        """Refuse what only the user sends, and any motion before check_homing has passed."""
        code = data[0] if data else None
        if code in USER_ONLY:
            raise HomingError(f"{USER_ONLY[code]} (0x{code:02X}) is the user's, from the dashboard: no program sends "
                              "it")
        if code in MOTION and not self.homed:
            raise HomingError("the arm is not homed: home it in the dashboard, then check_homing()")

    @property
    def mapped(self) -> list[Joint]:
        """The joints with a board, in table order."""
        return [j for j in self.joints.values() if j.motor is not None]

    def _targets(self, names: Iterable[str] | None) -> list[Joint]:
        if names is None:
            return self.mapped
        targets = [self.joints[n] for n in names]
        unmapped = [j.name for j in targets if j.motor is None]
        if unmapped:
            raise ValueError(f"no board mapped to {unmapped}")
        return targets

    def send_all(self, data: bytes, names: Iterable[str] | None = None) -> list[str]:
        """Send `data` to each joint's board (default: every mapped one) without waiting; returns their names. What
        only the user sends, and a motion before check_homing has passed, raise HomingError (_guard)."""
        self._guard(data)
        targets = self._targets(names)
        for joint in targets:
            joint.board.send(data)
        return [j.name for j in targets]

    def collect(
        self,
        code: int,
        names: Iterable[str],
        timeout: float = REPLY_TIMEOUT_S,
        accept: Callable[[Reply], bool] | None = None,
    ) -> dict[str, Reply]:
        """Each named joint's first reply with `code` (that `accept` takes), until all came or `timeout` ran out.

        A joint missing from the result did not answer in time. Each Reply carries its receive timestamp.
        """
        pending = {j.config.can_id: j for j in self._targets(names)}
        got: dict[str, Reply] = {}

        def wanted(frame: Frame) -> bool:
            joint = pending.get(frame.can_id)
            if joint is None:
                return False
            reply = joint.board.parse(frame)
            return reply is not None and reply.code == code and (accept is None or accept(reply))

        deadline = time.monotonic() + timeout
        while pending:
            frame = self.can.receive(timeout=max(0.0, deadline - time.monotonic()), match=wanted)
            if frame is None:
                break
            joint = pending.pop(frame.can_id)
            reply = joint.board.parse(frame)
            assert reply is not None   # wanted() took only a frame that parses
            got[joint.name] = reply
        return got

    def request_all(
        self,
        data: bytes,
        names: Iterable[str] | None = None,
        timeout: float = REPLY_TIMEOUT_S,
        accept: Callable[[Reply], bool] | None = None,
    ) -> dict[str, Reply]:
        """Drop kept replies with data[0]'s code, send `data` to every board, collect their replies."""
        targets = self._targets(names)
        ids = {j.config.can_id for j in targets}
        self.can.discard(lambda f: f.can_id in ids and len(f.data) > 1 and f.data[0] == data[0])
        sent = self.send_all(data, [j.name for j in targets])
        return self.collect(data[0], sent, timeout, accept)

    def emergency_stop(self, priority: bool = False, timeout: float = ESTOP_TIMEOUT_S) -> dict[str, bool]:
        """0xF7 to every mapped board, all sent before any reply is awaited; returns which confirmed (status 1).

        `priority`: motor_driver.emergency_stop_request (V1.0.9's immediate form; the plain form is the default
        while two of the arm's boards run older firmware). A send that fails (python-can raising) is reported False and does not
        keep the stop from the boards after it.
        """
        request = emergency_stop_request(priority)
        sent, failed = [], []
        for joint in self.mapped:
            try:
                joint.board.send(request)
                sent.append(joint.name)
            except CanError:
                failed.append(joint.name)
        replies = self.collect(Cmd.EMERGENCY_STOP, sent, timeout)
        result = {n: n in replies and replies[n].status == 1 for n in sent}
        return result | dict.fromkeys(failed, False)

    def read_positions(self, names: Iterable[str] | None = None, timeout: float = REPLY_TIMEOUT_S) -> dict[str, JointSample]:
        """Every board's 0x31 encoder value as a joint angle (Joint.zero_deg), with the reply's timestamp."""
        replies = self.request_all(bytes([Cmd.READ_ENCODER]), names, timeout)
        samples = {}
        for name, reply in replies.items():
            counts = decode_encoder(reply)
            if counts is not None:
                samples[name] = JointSample(self.joints[name].counts_to_deg(counts), counts, reply.timestamp)
        return samples

    def move_joints(
        self,
        targets: Mapping[str, float],
        speed_dps: float | Mapping[str, float] | None = None,
        acc: int | None = None,
        limits: Mapping[str, JointLimits] | None = None,
        timeout: float = REPLY_TIMEOUT_S,
    ) -> dict[str, bool]:
        """Move each named joint to its angle (0xF5), at `speed_dps` (one for all, or per joint) with ramp `acc`;
        a joint given no speed (None, or missing from the mapping) or no acc takes its saved ones (Joint.move_params).

        Every target is checked against the arm's limits - the saved settings - and `limits` (the
        caller's, per joint) before any frame is sent: one bad target raises joint.LimitError and nothing moves.
        Before check_homing has passed it raises HomingError: nothing moves (the module's notes).
        Returns which boards accepted (1 or 2).
        """
        self._guard(bytes([Cmd.MOVE_TO_AXIS]))
        frames = {}
        for name, deg in targets.items():
            joint = self._targets([name])[0]
            speed = speed_dps if speed_dps is None or isinstance(speed_dps, int | float) else speed_dps.get(name)
            caller = None if limits is None else limits.get(name)
            speed, ramp = joint.move_params(speed, acc, caller)
            counts, rpm = joint.check_move(deg, speed, ramp, caller)
            frames[name] = move_to_axis_request(counts, rpm, ramp)
        ids = {self.joints[n].config.can_id for n in frames}
        self.can.discard(lambda f: f.can_id in ids and len(f.data) > 1 and f.data[0] == Cmd.MOVE_TO_AXIS)
        for name, data in frames.items():
            self.joints[name].board.send(data)
        replies = self.collect(Cmd.MOVE_TO_AXIS, frames, timeout)
        return {n: n in replies and replies[n].status in (1, 2) for n in frames}
