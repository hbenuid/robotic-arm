"""Several motors on one CAN bus: the dashboard's Rig.

One BusWorker polls every board, and each motor is a Bench sharing it - its own joint, units, limits, Speed and
smoothing, reference and tests - and the arm's saved settings (saved.ArmSettingsFile), one for every motor. One motor is active: the page's panels drive and graph it, and it is polled fastest (the
others every BACKGROUND_FAST_S). STOP stops them all, ahead of everything queued. A move together checks every motor's
target first - one refused and nothing moves - then sends the F5s back to back, each motor's speed scaled so they all
arrive at the same time, each with its own smoothing; if a board does not take its move, every motor is stopped.

The watch (`watch`, the dashboard starts it unless --no-scan) adds a board that comes on after the start: every
WATCH_S it asks each config.JOINTS id not on the page for 0x40 and adds the joint whose board answers. A motor taken
off the page stays off until it is added again (Add or Find boards).

The homing record (saved.HomingFile, robotic_arm.homing) follows every motor's homing: every HOMING_SYNC_S, and on
close with the encoders' last readings, `sync_homing` puts in it each joint homed by the user and takes out each one
whose homing was lost, so another program (robotic_arm.Arm) and the next dashboard can tell the homing still holds.
A joint not on the page, or whose board has not come on yet, keeps what the record holds.
"""

from __future__ import annotations

import threading
import time
from typing import Any

from robotic_arm import config, homing
from robotic_arm.can_interface import CANInterface
from robotic_arm.dashboard import twin
from robotic_arm.dashboard.bench import (
    REPLY_S,
    Bench,
    Notices,
    Refused,
)
from robotic_arm.dashboard.bus import BusWorker
from robotic_arm.dashboard.saved import ArmSettingsFile, HomingFile, SavedJoints
from robotic_arm.motor_driver import Cmd, move_to_axis_request

WATCH_S = 2.0   # how often the watch asks the joints' ids not on the page whether a board answers
HOMING_SYNC_S = 1.0   # how often the homing record catches up with the motors


class Rig:
    """The motors on the page, listed by CAN id (`ordered`); `active` is the one the panels drive."""

    def __init__(self, can: CANInterface, *, joint_speed: float | None = None,
                 priority_estop: bool = False, label: str = "", saved: SavedJoints | None = None,
                 arm_settings: ArmSettingsFile | None = None, homing_file: HomingFile | None = None):
        self.worker = BusWorker(can)
        self.notices = Notices()
        self.worker.notify = self.notices.add   # the adapter lost and back (bus.py)
        self.joint_speed, self.priority_estop, self.label = joint_speed, priority_estop, label   # each card's start
        self.saved = saved   # bench mode's speed limit and Speed per joint, kept on this machine (Bench)
        self.arm_settings = arm_settings if arm_settings is not None else ArmSettingsFile()   # the arm's (Bench)
        self.homing_file = homing_file if homing_file is not None else HomingFile()   # this run's only, without one
        self.motors: dict[str, Bench] = {}
        self.active: str | None = None
        self._next = 1
        self._lock = threading.RLock()
        self._taken_off: set[int] = set()   # CAN ids of motors taken off the page: the watch leaves them
        self._watch_stop = threading.Event()
        self._watch_thread: threading.Thread | None = None
        self._homing_stop = threading.Event()
        self._homing_thread = threading.Thread(target=self._keep_homing_record, name="dashboard-homing-record",
                                               daemon=True)
        self.worker.start()
        self._homing_thread.start()

    def close(self) -> None:
        self._watch_stop.set()
        self._homing_stop.set()
        if self._watch_thread is not None:
            self._watch_thread.join(timeout=2.0)
        self._homing_thread.join(timeout=2.0)
        self.sync_homing(final=True)   # the encoders' last readings, before the bus goes
        for bench in list(self.motors.values()):
            bench.close()
        self.worker.close()

    # --- the homing record --------------------------------------------------------------------------------------------

    def sync_homing(self, *, final: bool = False) -> None:
        """The homing record catches up with the motors: each joint whose board has come on this run, at what its
        motor says it should hold (Bench.homing_entry: homed by the user, or None); written when that changed, or
        `final` (closing: the last readings). A record that cannot be written is a notice, not an error."""
        with self._lock:
            benches = list(self.motors.values())
        changes: dict[str, homing.Homed | None] = {}
        for bench in benches:
            decided, entry = bench.homing_entry()
            if decided:
                changes[bench.joint_config.name] = entry
        try:
            self.homing_file.update(changes, final=final)
        except OSError as e:
            self.notices.add(f"The homing record could not be written ({e}): another program will find the arm not "
                             "homed", "warn")

    def _keep_homing_record(self) -> None:
        while not self._homing_stop.wait(HOMING_SYNC_S):
            self.sync_homing()

    # --- the motors ---------------------------------------------------------------------------------------------------

    def bench(self, key: str | None = None) -> Bench:
        """The motor `key` (default: the active one)."""
        with self._lock:
            key = key or self.active
            if key not in self.motors:
                raise Refused(f"no motor {key!r} on the page")
            return self.motors[key]

    def ordered(self) -> list[str]:
        """The motors' keys by CAN id: the page's cards and its keys 1-9 go in this order. Sorted on every call, as
        a board's CAN id can change while it is on the page (0x8B)."""
        with self._lock:
            return sorted(self.motors, key=lambda k: self.motors[k].can_id)

    def add_motor(self, joint: str, can_id: int, why: str = "") -> str:
        """Put `joint`'s board at `can_id` on the page; the first one becomes the active one."""
        if not 1 <= can_id <= 0x7FF:
            raise Refused("a CAN id is 1..2047")
        with self._lock:
            if any(b.can_id == can_id for b in self.motors.values()):
                raise Refused(f"a motor at CAN id {can_id} is on the page already")
            key = f"m{self._next}"
            self._next += 1
            bench = Bench(worker=self.worker, notices=self.notices, joint=joint, can_id=can_id,
                          joint_speed=self.joint_speed, priority_estop=self.priority_estop, label=self.label,
                          saved=self.saved, arm_settings=self.arm_settings, homing_file=self.homing_file)
            bench.tagged = True
            self.motors[key] = bench
            self._taken_off.discard(can_id)
            if self.active is None:
                self.active = key
            else:
                bench.set_background(True)
        self.notices.add(f"Added {joint} at CAN id {can_id}{why}")
        return key

    def remove_motor(self, key: str) -> None:
        with self._lock:
            bench = self.bench(key)
            if len(self.motors) == 1:
                raise Refused("the last motor stays on the page")
            bench._require_idle("taking it off the page")
            bench.close()
            del self.motors[key]
            self._taken_off.add(bench.can_id)
            if self.active == key:
                self.active = self.ordered()[0]
                self.motors[self.active].set_background(False)

    def set_active(self, key: str) -> None:
        with self._lock:
            new = self.bench(key)
            if key == self.active:
                return
            if self.active in self.motors:
                self.motors[self.active].set_background(True)
            new.set_background(False)
            self.active = key

    def discover(self, first: int = 1, last: int = 16) -> list[str]:
        """Scan `first`..`last` (0x40) and add every answering board whose CAN id is a joint's in config.JOINTS."""
        found = self.bench().scan(first, last) if self.motors else self._scan_without_motor(first, last)
        added = []
        with self._lock:
            have = {b.can_id for b in self.motors.values()}
        for board in found:
            can_id = board["can_id"]
            if can_id in have:
                continue
            joint = next((j.name for j in config.JOINTS if j.can_id == can_id), None)
            if joint is None:
                self.notices.add(f"A board answers at CAN id {can_id}, which no joint in config.JOINTS has: add it with "
                                 "+ and pick its joint", "warn")
                continue
            added.append(self.add_motor(joint, can_id))
        return added

    def watch(self, period: float = WATCH_S) -> None:
        """Start the watch (the module's notes); once."""
        if self._watch_thread is None:
            self._watch_thread = threading.Thread(target=self._watch, args=(period,), name="dashboard-watch",
                                                  daemon=True)
            self._watch_thread.start()

    def _taken_ids(self) -> set[int]:
        """The ids the watch leaves alone: the page's motors', the ones a 0x8B is moving a board to, those taken off."""
        with self._lock:
            benches = list(self.motors.values())
            return ({b.can_id for b in benches} | {b.new_can_id for b in benches if b.new_can_id is not None}
                    | self._taken_off)

    def _watch(self, period: float) -> None:
        while not self._watch_stop.wait(period):
            for joint in config.JOINTS:
                if joint.can_id is None or joint.can_id in self._taken_ids():
                    continue
                if self.worker.request(joint.can_id, bytes([Cmd.READ_VERSION]), timeout=0.3, quiet=True) is None:
                    continue
                with self._lock:
                    if joint.can_id in self._taken_ids():   # added, or a board moved there, while it was asked
                        continue
                    try:
                        self.add_motor(joint.name, joint.can_id, " - its board came on")
                    except Refused:
                        continue

    def _scan_without_motor(self, first: int, last: int) -> list[dict[str, Any]]:
        futures = {i: self.worker.submit(i, bytes([Cmd.READ_VERSION]), timeout=0.4) for i in range(first, last + 1)}
        return [{"can_id": i} for i, f in futures.items() if f.result(3.0) is not None]

    def touch(self) -> None:
        for bench in list(self.motors.values()):
            bench.touch()

    # --- every motor at once ------------------------------------------------------------------------------------------

    def halt_all(self, reason: str = "STOP pressed") -> dict[str, bool | None]:
        """STOP every motor: all the stops go out first, then the confirmations are collected (key -> F7 confirmed,
        None when the board did not answer)."""
        seq = self.worker.event_seq
        with self._lock:
            motors = dict(self.motors)
        for bench in motors.values():
            with bench._lock:
                bench._halt_frames(reason)
        by_id = {b.can_id: key for key, b in motors.items()}
        got: dict[str, bool] = {}
        deadline = time.monotonic() + 0.5
        while len(got) < len(by_id) and time.monotonic() < deadline:
            reply = self.worker.wait_event(
                seq, lambda r: r.code == Cmd.EMERGENCY_STOP and r.can_id in by_id and by_id[r.can_id] not in got,
                deadline - time.monotonic())
            if reply is None:
                break
            got[by_id[reply.can_id]] = reply.status == 1
        return {key: got.get(key) for key in motors}

    def move_together(self, targets: dict[str, float], speed_pct: float, *, together: bool = True) -> dict[str, Any]:
        """Move each motor `key` to its target (its mode's unit) at `speed_pct` % of its speed cap - scaled down so they
        all arrive together, with `together` - each with its own smoothing (its board ramp or S-curve). Every move is
        checked before any is sent."""
        if not targets:
            raise Refused("no targets")
        if not 0 < speed_pct <= 100:
            raise Refused("speed: 1..100 % of each motor's cap")
        plans = []
        for key, value in targets.items():
            bench = self.bench(key)
            with bench._lock:
                if bench.routine is not None and bench.routine.active:
                    raise Refused(f"{bench.joint_config.name}: a test is running")
                if bench.motion in ("home", "calibrate"):
                    raise Refused(f"{bench.joint_config.name} is {bench.motion}")
                bench._require_zeroed()
                here = bench.value_now()
                if here is None or bench._stale("counts", 0.5):
                    raise Refused(f"{bench.joint_config.name}: no fresh encoder reading")
                plans.append((key, bench, float(value), abs(float(value) - here), bench.speed_cap() * speed_pct / 100))
        moving = [p for p in plans if p[3] > 1e-9]   # (key, bench, target, distance, speed)
        if not moving:
            return {"message": "every motor is at its target already"}
        if together:
            duration = max(dist / speed for _, _, _, dist, speed in moving)
            moving = [(key, bench, value, dist, max(dist / duration, 1e-6)) for key, bench, value, dist, _ in moving]
        checked = []
        for key, bench, value, _, speed in moving:
            try:
                counts, rpm = bench.check(value, speed, bench.profile.acc)
            except Refused as e:
                raise Refused(f"{bench.joint_config.name}: {e} - nothing moved") from e
            checked.append((key, bench, counts, rpm))
        seq = self.worker.event_seq
        frames = []
        for key, bench, counts, rpm in checked:
            with bench._lock:
                bench._stop_shaper()
                shaped = bench.profile.kind == "scurve"
                ramp = bench.profile.follow_acc if shaped else bench.profile.acc
                bench.motion, bench._motion_since, bench._last_acc = "move", time.monotonic(), ramp
                bench._window_stop = False
                start = bench.readout.counts
            frames.append((key, bench, counts, rpm, shaped, start,
                           move_to_axis_request(counts, max(1, round(0.03 * rpm)) if shaped else rpm, ramp)))
        for _, bench, _, _, _, _, data in frames:   # back to back: the worker sends them in one go
            self.worker.send(bench.can_id, data)
        pending = {bench.can_id: key for key, bench, *_ in frames}
        started: dict[str, bool] = {}
        deadline = time.monotonic() + REPLY_S * 2
        while len(started) < len(pending) and time.monotonic() < deadline:
            reply = self.worker.wait_event(
                seq, lambda r: r.code == Cmd.MOVE_TO_AXIS and r.can_id in pending and pending[r.can_id] not in started,
                deadline - time.monotonic())
            if reply is None:
                break
            started[pending[reply.can_id]] = reply.status in (1, 2)
        failed = [self.motors[k].joint_config.name for k in pending.values() if not started.get(k)]
        if failed:
            for _, bench, *_ in frames:
                bench.stop()
            raise Refused(f"{', '.join(failed)} did not take the move (enabled? work mode SR_vFOC?): every motor stopped")
        for _, bench, counts, rpm, shaped, start, _ in frames:
            if shaped and start is not None:
                bench._start_shaper(start, rpm, target=counts)
        return {"message": f"{len(frames)} motors moving together"}

    # --- the page's view ------------------------------------------------------------------------------------------------

    def state(self, samples_after: int = 0, log_after: int = 0, notices_after: int = 0,
              active: str | None = None) -> dict[str, Any]:
        """The active motor's full state, plus a card for every motor and the Twin's tip (twin.tip). A page that
        still shows another motor (`active` differs) gets the active one's samples from the start."""
        with self._lock:
            key = self.active
            if key is None:
                raise Refused("no motor on the page")
            if active != key:
                samples_after = 0
            motors = [{"key": k, "active": k == key, **self.motors[k].card()} for k in self.ordered()]
            bench = self.motors[key]
        arm = {c.name: self.arm_settings.joint(c.name) for c in config.JOINTS}
        return {**bench.state(samples_after, log_after, notices_after), "active": key, "motors": motors,
                "twin": twin.tip(motors, arm)}
