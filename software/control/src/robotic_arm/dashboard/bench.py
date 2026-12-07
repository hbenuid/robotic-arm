"""The dashboard's model of the board under test: its joint, the units of each mode, the limits, the safety rules.

Two modes. **Joint mode**: joint degrees through the joint's gear ratio and sign (config.JOINTS), at no more than the
page's speed limit - it starts at `start_joint_speed` deg/s when that is given (--max-joint-speed), else at the
joint's saved one (the arm's settings, saved.ArmSettingsFile), and the page sets it, up to BENCH_RPM_CEILING of the
motor through the joint's gearing (joint_speed_ceiling). With a reference (the joint angle at the encoder's zero:
homing, or the user saying where the joint is) the angles are the joint's; without one they count from the encoder's
zero. **Bench mode**: degrees and RPM of the motor's own shaft, at no more than the page's RPM limit (up to
BENCH_RPM_CEILING).

**The arm's saved settings** (robotic_arm.settings, the repo's arm_settings.json: what every program that drives the
arm uses) are where each joint starts: its Speed limit, Speed, board ramp and S-curve. On the page those are trial
values - the user's choice: tried freely inside the hard limits and the motor's ceiling, each one that differs from
the saved one marked (`unsaved`) - until Save (`save_arm_settings`) writes them, with the board settings read off the
board then. The board settings its board has (`board_now`, read BOARD_SETTLE_S after it comes on) are compared with
the saved ones (`board_diff`); `write_saved_board` puts the saved ones on the board, only when asked. Speed and
smoothing are each joint's own (the user's choice: nothing carries over from one joint to another): the Speed a move
or jog goes at, one per mode (`speeds`, never above the cap), and its smoothing (`profile`: the board ramp or the
S-curve); a card given another joint takes that joint's. Bench mode's speed limit and Speed are this machine's
(saved.SavedJoints).

**Limits** (the user's choice: one switch, on by default): while on, every move and jog stays between a min and a max.
Once the joint has a reference they are the arm's saved limits (the user's choice): the joint's min_deg / max_deg,
set on the real arm - any angle: config.JOINTS' limits are the CAD's and cap nothing (the user's choice) - and open on
a side not set. Min / Max here (or a typed angle, joint mode) writes that side to the file at once and the × clears
it (open). Before a reference the saved limits have no place yet:
the limits are then this run's own - set from where the motor is ("here") or typed, a side not set open - kept in
encoder counts, so they stay with the physical position through a change of mode or sign; 0x92 shifts them with the
zero, and homing or a power loss (the zero moves by an unknown amount) clears them, as a reference replaces them.
Switched off, nothing limits the position: only the speed cap and STOP remain. Homing clears the reference while it
runs (it sets it again), so a switch past a saved limit is still found.

**The home angle** (the user's choice: set on the real arm) is the angle homing gives the switch - the joint's saved
home_deg, 0 until one is saved (nothing is set until it is saved: config.JOINTS' home_deg is the CAD's, unused). The Limits box's home row types it, and Set reference on a
joint homed since its encoder's zero last moved names it too (`_home_mark`: the switch's count). A change renames
every joint angle by the same amount, so the saved limits and preset move with it and keep their place on the arm
(the user's choice), and so does the reference (set_home).

**The home switch** (the joint's KY-003 on IN_1, low while it sees the magnet) is read at a pace of its own, IO_S on
the active motor and BACKGROUND_IO_S on the others, so the page shows the magnet passing; `switch` (SwitchLog) counts
its changes and keeps the encoder's count at its last turn on and off, which follow the zero as the limits do.

The safety rules, all on the bus thread's tick so they hold whatever the page does:
- STOP (halt) sends F7 and an immediate F5 stop (and an F6 stop after a speed run) ahead of everything queued.
- A jog aims JOG_LEAD_S of travel ahead (never past a limit) and the page's keep-alives move that target on; it stops
  (ramped) when the keep-alives stop for JOG_KEEPALIVE_S, and a crashed dashboard leaves at most that lead of travel.
- Any motion or test stops when the page has not been heard from for PAGE_TIMEOUT_S.
- A bench speed run stops when it passes a limit.
- A ramped stop is checked: a board still running STOP_CHECK_S after its ramp should have ended gets STOP's frames.
  The arm's V1.0.6 elbow board answered a ramped F5 stop (status 1) at 7 RPM and ran on at that speed toward the
  jog's target, 2 s of full-speed travel ahead, until STOP - seen twice on 2026-11-30, for 7 s and for 56 s (the
  same stop at the same speed took, 02 in 9 ms, a few seconds before). A shaped move or jog ends with the immediate
  F5 stop for it: it is at its floor speed by then, 3 % of its top.
- A board that goes silent for longer than OFFLINE_S and comes back loses the reference and the user's limits: if it
  lost power, its encoder's zero moved.
- A move to a position that comes to rest more than OFF_TARGET_DEG of the joint from its target (_check_landed): the
  board's F4 / F5 coordinate has drifted from what 0x31 reads, so its moves wait for Set zero or homing.
  A landing off its target is judged again once the encoder has held still (within STILL_COUNTS) for REST_S, or
  LAND_WAIT_S after the move ended: the arm's wrist_roll (V1.0.9, a 1:2 drive: 1 deg of the joint is 91 counts) read
  144 counts (+1.58 deg of the joint) past its target the instant its board answered 2, and was back within 0.5 deg
  0.25 s later (2026-12-06, a centre homing's legs, three tries in a row). A landing on its target passes at once.
  A drifted board may never say it has come to rest: wrist_pitch's V1.0.9 board, its coordinate ~2035 counts (9.9 deg
  of the joint) off after a stall, STOP and release-stall (2026-12-05), brought each move to rest past its target and
  then read 3 (slowing down) at 0 RPM, with no second reply, until a stop. So a move whose board reads a motion
  status at 0 RPM while its encoder holds still (within STILL_COUNTS) for REST_S has come to rest (_stuck_at_rest):
  it gets a ramped F5 stop, which put that board's status back to 1, and the landing check above judges it.
- A board that comes on - first seen, or back from a silence - gets Set zero (0x92) once it reports stopped, and no
  move goes out before: after power-on 0x31 reads the encoder's own angle while F4 / F5 count from the power-on
  spot, so every target would land that far off (seen on V1.0.9: 1551 counts) until 0x92 or homing. A board just
  powered may go quiet and answer late: the arm's shoulder board (V1.0.6) answered for 15 ms, sent no encoder
  reading for the next 2.5 s, and answered its 0x92 1.4-1.8 s late. So 0x92 is tried for up to ZERO_WINDOW_S, only
  while the encoder answers, a late status 1 counts, and if none comes, moves wait for Set zero or homing.
  Except a board's first come-on this run whose homing the homing record holds (robotic_arm.homing: the user homed
  the joint, and its encoder reads where the last program left it - the boards stayed powered and nothing zeroed
  them): it keeps that homing instead (_keep_homing, the user's choice), as homed as when the user homed it. Back from
  a silence a board is always zeroed. The record follows each joint's homing as it is made and lost (homing_entry,
  Rig.sync_homing), so another program and the next dashboard can tell.
- A board that comes on is not read for its settings (`board_now`) until BOARD_SETTLE_S later - not by the tick, nor
  by Save, nor into `board_now` by the Settings panel's read: just after power-on every board of the arm (V1.0.6 and
  V1.0.9) read back a working current of 160 mA (0x00 83: 00 A0), and base_yaw's its own 2000 mA 9.6 s later
  (2026-12-06), so a read then flagged a difference that was not there, and a Save would have written 160 mA to the
  arm's settings. When it switches back is not measured: the wait is generous. Until the read, 16 microsteps are
  assumed (speed_factor).
"""

from __future__ import annotations

import collections
import csv
import io
import math
import threading
import time
from collections.abc import Generator
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field, replace
from typing import Any

from robotic_arm import config, homing
from robotic_arm.can_interface import CANInterface
from robotic_arm.config import ENCODER_COUNTS_PER_REV, JointConfig
from robotic_arm.dashboard.bus import BusWorker
from robotic_arm.dashboard.saved import ArmSettingsFile, HomingFile, SavedJoints
from robotic_arm.dashboard.shaping import CURVES, Profile, Shaper
from robotic_arm.joint import Joint
from robotic_arm.motor_driver import (
    HARDWARE_NAMES,
    INT24_MAX,
    MAX_ACC,
    MAX_SPEED_RPM,
    STATUS_NAMES,
    Checksum,
    Cmd,
    Reply,
    decode_encoder,
    decode_int16,
    decode_int32,
    decode_power,
    decode_version,
    emergency_stop_request,
    encode_uint16,
    move_relative_axis_request,
    move_to_axis_request,
    speed_request,
)
from robotic_arm.settings import (
    DEFAULT_MAX_SPEED_DPS,
    DEFAULT_SPEED_DPS,
    SPEED_CEILING_RPM,
    BoardSettings,
    SettingsError,
    span_text,
)

JOG_KEEPALIVE_S = 0.4     # a jog stops this long after the page's last keep-alive (it sends one every 0.1 s)
JOG_LEAD_S = 2.0          # a jog's target runs this much travel ahead of the motor; keep-alives move it on
COUNTS_PER_RPM_S = ENCODER_COUNTS_PER_REV / 60   # encoder counts per second at 1 RPM
PAGE_TIMEOUT_S = 2.0      # motion and tests stop when the page is silent this long (it pings every 0.25 s)
OFFLINE_S = 1.0           # no reply for this long: the board is shown offline
REPLY_S = 0.15            # the dashboard's commands wait this long for their reply
STOP_CHECK_S = 0.5        # a board still running this long after a stop's ramp should have ended gets STOP's frames
ZERO_WINDOW_S = 10.0      # a board that just came on gets Set zero for up to this long (the module's notes) ...
ZERO_RETRY_S = 0.5        # ... a try this long after one not answered
BOARD_SETTLE_S = 10.0     # a board that came on is read for its settings this long after (the module's notes)
BENCH_RPM_CEILING = SPEED_CEILING_RPM   # the manual: no immediate stop (F7, acc 0) above 1000 RPM - the fastest either mode goes
DEFAULT_JOINT_SPEED = DEFAULT_MAX_SPEED_DPS   # joint mode's speed limit with nothing saved (a Bench given no file), deg/s
DEFAULT_SPEED = {"joint": DEFAULT_SPEED_DPS, "bench": 60.0}   # the Speed with none saved: deg/s, RPM (never past the cap)
# The board settings the arm's saved settings hold (settings.BoardSettings), by their codes; work mode first, so a
# write of all of them sets it before the rest.
BOARD_CODES = {"work_mode": 0x82, "current_ma": 0x83, "microsteps": 0x84, "holding_current": 0x9B}
BOARD_NAMES = {"work_mode": "work mode", "current_ma": "working current", "microsteps": "microsteps",
               "holding_current": "holding current"}
LIMIT_DECIMALS = 2        # a saved limit's degrees are rounded to this (a hundredth of a joint degree)
MOTOR_DEG_PER_COUNT = 360.0 / ENCODER_COUNTS_PER_REV
# F4 / F5 take a position as int24: a move, step or jog reaches no further than this from the encoder's zero (a speed
# run, F6, has no such end - 0x31's count is int48). A jog this close to the end (its minimum lead) is at it.
RANGE_NOTE = (f"the board's position range (+/-{INT24_MAX} counts: {round(INT24_MAX / ENCODER_COUNTS_PER_REV)} motor "
              "turns either way of its zero)")
RANGE_END_COUNTS = 64
MOTION_CODES = (Cmd.MOVE_RELATIVE_AXIS, Cmd.MOVE_TO_AXIS, Cmd.SPEED)   # what a stop purges from the queue
BACKGROUND_FAST_S = 0.05  # an inactive motor's encoder / speed / status polling (the active one: 20 ms or set)
BACKGROUND_SLOW_S = 1.0
FAST_POLL = (Cmd.READ_ENCODER, Cmd.READ_SPEED, Cmd.READ_STATUS)
SLOW_POLL = (Cmd.READ_ENABLED, Cmd.READ_STALL, Cmd.READ_POWER, Cmd.READ_ANGLE_ERROR, Cmd.READ_HOME_STATUS)
IO_POLL = (Cmd.READ_IO,)  # the home switch (IN_1), at a pace of its own: the page shows the magnet passing
IO_S = 0.1                # the active motor's
BACKGROUND_IO_S = 0.25    # an inactive one's
SWITCH_GAP_S = 1.0        # IN_1 reads further apart (a test polling other reads): a change between them has no angle
OFF_TARGET_DEG = 1.0      # a move at rest further than this (of the joint) from its target: moves wait for Set zero
REST_S = 0.5              # a move whose board reads a motion status at 0 RPM, its encoder still this long, is at rest
STILL_COUNTS = 4          # ... still: within this many counts (a board at rest reads +/-1; 1 RPM is 273 counts/s)
LAND_WAIT_S = 1.5         # a landing off its target waits for the encoder to hold still REST_S, at most this long
LAND_POLL_S = 0.02        # ... read this often while a move or a test waits for it
SAMPLES_MAX = 120_000     # about 40 min of positions at the 20 ms poll
RECORD_MAX = 2_000_000
# Codes the raw box refuses: they move the motor past every check here. The motion panel and the tests send them.
# (It refuses 0x3F, the factory reset, too: only its button, folded away under the Advanced tab's Danger, sends it.)
RAW_REFUSED = {0x80: "calibration", 0x91: "homing", 0x9A: "single-turn zero return", 0xF4: "relative move",
               0xF5: "absolute move", 0xF6: "speed run", 0xFD: "pulse move", 0xFE: "pulse move",
               0x4A: "synchronized move", 0x4B: "synchronized start"}
# Settings the Settings panel writes: code -> (name, bytes, lowest, highest).
SETTINGS = {
    0x82: ("work mode", 1, 0, 5),
    0x83: ("working current, mA", 2, 0, 3000),
    0x84: ("microsteps", 1, 1, 255),
    0x88: ("stall protection", 1, 0, 1),
    0x89: ("interpolation (MPlyer)", 1, 0, 1),            # 5.2.9: 256-step interpolation, less noise at low speed
    0x8B: ("CAN id", 2, 1, 0x7FF),
    0x98: ("heartbeat, ms (0 = off)", 4, 0, 0xFFFF_FFFF),
    0x9B: ("holding current (0-8 = 10-90 %)", 1, 0, 8),   # 5.2.4: OPEN and CLOSE modes only, not vFOC
}
ACTIONS = {0x3D: "release stall", 0x41: "restart", 0x3F: "restore factory defaults"}
READABLE = (0x82, 0x83, 0x84, 0x88, 0x89, 0x8A, 0x8B, 0x8C, 0x9B, 0x9E)   # 0x00 read-backs the Settings panel shows
# 5.3 (V1.0.8): the position loop's gains, 0-1024 each; code, then 00 + Kp Ki or 01 + Kd Kv. The manual's defaults.
PID_CODES = {"vfoc": 0x96, "close": 0x97}
PID_DEFAULTS = {"vfoc": {"kp": 220, "ki": 100, "kd": 270, "kv": 320}, "close": {"kp": 200, "ki": 80, "kd": 250, "kv": 300}}
WORK_MODES = {0: "CR_OPEN", 1: "CR_CLOSE", 2: "CR_vFOC", 3: "SR_OPEN", 4: "SR_CLOSE", 5: "SR_vFOC"}


def _now_iso() -> str:
    """This machine's local time now, to the second: when a homing was done (the homing record)."""
    return time.strftime("%Y-%m-%d %H:%M:%S")


class Refused(Exception):
    """A command the dashboard did not send, or one the board refused; the message says why."""


@dataclass
class Limits:
    """The limits. `on`: the position limits apply. count_lo / count_hi: the user's own bounds in encoder counts (the
    motor must stay >= count_lo and <= count_hi); None: not set. The speed caps always apply."""

    joint_speed: float
    on: bool = True
    count_lo: int | None = None
    count_hi: int | None = None
    bench_rpm: float = 60.0


@dataclass
class Readout:
    """The board's latest values and when each came (time.monotonic()); None = not read yet."""

    counts: int | None = None
    speed_rpm: int | None = None
    status: int | None = None
    enabled: bool | None = None
    stalled: bool | None = None
    io: int | None = None
    millivolts: int | None = None
    milliamps: int | None = None
    angle_error: int | None = None
    home_status: tuple[int, ...] | None = None
    version: str | None = None
    cmd_rpm: float | None = None      # a shaped move's commanded speed, RPM signed with the encoder's count
    counts_ns: int | None = None      # when `counts` came: its frame's python-can receive time, ns (time.time_ns()'s
    #                                   clock, for another program to line it up: share.py)
    updated: dict[str, float] = field(default_factory=dict)


@dataclass
class SwitchLog:
    """The home switch (IN_1, the joint's KY-003) as the reads saw it change: how often, and the encoder's count at
    its last turn on and off - halfway between the read before the change and the read that saw it (None: not seen,
    or no fresh encoder reading at both). Counted from the encoder's zero, so the angles follow mode, sign and
    reference; 0x92 shifts them with the zero, and homing or a power loss clears them, as it does the limits."""

    in1: int | None = None          # IN_1's level at the last read: 0 low (the magnet over the chip), 1 high
    read_t: float = 0.0             # time.monotonic() of that read
    read_counts: int | None = None  # the encoder then (None: no fresh reading)
    on_counts: int | None = None
    off_counts: int | None = None
    changes: int = 0

    def read(self, in1: int, now: float, counts: int | None) -> None:
        if self.in1 is not None and in1 != self.in1:
            self.changes += 1
            before = None if now - self.read_t > SWITCH_GAP_S else self.read_counts
            edge = None if counts is None or before is None else round((counts + before) / 2)
            if in1 == 0:
                self.on_counts = edge
            else:
                self.off_counts = edge
        self.in1, self.read_t, self.read_counts = in1, now, counts

    def shift(self, by: int) -> None:
        """The encoder's zero moved `by` counts (0x92 at that count)."""
        self.on_counts, self.off_counts, self.read_counts = (
            None if c is None else c - by for c in (self.on_counts, self.off_counts, self.read_counts))

    def forget_counts(self) -> None:
        """The encoder's zero moved by an unknown amount: the angles are lost (the count of changes stays)."""
        self.on_counts = self.off_counts = self.read_counts = None


SAMPLE_FIELDS = ("t", "counts", "speed_rpm", "status", "milliamps", "angle_error", "io", "cmd_rpm")


class Notices:
    """The notices the page shows as pop-ups, numbered; one list for every motor on the bus."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._items: collections.deque[dict[str, Any]] = collections.deque(maxlen=300)
        self._seq = 0

    def add(self, text: str, level: str = "info") -> None:
        with self._lock:
            self._seq += 1
            self._items.append({"seq": self._seq, "t": time.time(), "level": level, "text": text})

    def since(self, seq: int) -> list[dict[str, Any]]:
        with self._lock:
            return [n for n in self._items if n["seq"] > seq]


class Bench:
    """One motor - its board and joint - and the dashboard's rules for it. Thread-safe: the page's requests, the test
    routines and the bus thread all call in.

    Alone it runs its own bus thread on `can`; on a Rig it shares the rig's `worker` and `notices` with the others.
    `arm_settings`: the arm's saved settings (default: settings.defaults(), kept for this run only - a test's);
    `saved` keeps bench mode's speed limit and Speed for the next run on this machine; `joint_speed` (deg/s), when
    given, is every joint's start speed limit instead of the saved one. `homing_file`: the homing record (default:
    an empty one kept for this run only - a test's): a board seen for the first time keeps the homing it holds
    (_keep_homing), and `homing_entry` is what the record should hold for this joint now.
    """

    def __init__(self, can: CANInterface | None = None, *, joint: str = config.JOINTS[0].name,
                 can_id: int | None = None, joint_speed: float | None = None,
                 priority_estop: bool = False, checksum: Checksum = Checksum.SUM8, label: str = "",
                 worker: BusWorker | None = None, notices: Notices | None = None, saved: SavedJoints | None = None,
                 arm_settings: ArmSettingsFile | None = None, homing_file: HomingFile | None = None):
        if joint_speed is not None and not joint_speed > 0:
            raise ValueError("joint_speed must be > 0")
        if (can is None) == (worker is None):
            raise ValueError("a Bench takes either a CAN bus (its own bus thread) or a shared worker")
        self.label = label
        # joint mode's speed limit at the start and on a new joint (None: the joint's saved one, else the default)
        self.start_joint_speed = None if joint_speed is None else float(joint_speed)
        self.saved = saved
        self.arm = arm_settings if arm_settings is not None else ArmSettingsFile()
        self.homing_file = homing_file if homing_file is not None else HomingFile()
        self.priority_estop = priority_estop
        self._owns_worker = worker is None
        if worker is None:
            assert can is not None   # the check above: exactly one of the two
            worker = BusWorker(can, checksum)
        self.worker = worker
        self._notices = notices if notices is not None else Notices()
        if self._owns_worker:
            self.worker.notify = self._notices.add   # the adapter lost and back (bus.py); a Rig's worker posts its own
        self.tagged = False                    # a Rig's motor: its notices start "<joint>: " (its joint now)
        self._background = False                # a Rig's inactive motor: polled slower
        self._lock = threading.RLock()
        self.mode = "joint"
        self.joint_config: JointConfig = self._config_named(joint)
        self.can_id = can_id or self.joint_config.can_id or 1
        self.sign = self.joint_config.sign
        self.zero_deg: float | None = None
        self.reference = "not set"
        self.smoothing_problem: str | None = None   # the saved S-curve this joint could not take (_start_moves)
        self.limits = replace(Limits(0.0), **self._start_speed_limits())
        self.speeds, self.profile = self._start_moves()   # the joint's Speed per mode and its smoothing
        self.board_now: dict[str, int | None] | None = None   # the board's own settings (BOARD_CODES); None: not read
        self.readout = Readout()
        self.switch = SwitchLog()
        self.samples: collections.deque[tuple] = collections.deque(maxlen=SAMPLES_MAX)
        self.sample_seq = 0
        self._recording: list[tuple] | None = None
        self.findings: list[str] = []
        self.motion: str | None = None          # "move", "jog", "run", "home", "calibrate", "step", None
        self._motion_since = 0.0
        self._motion_ended = 0.0                # time.monotonic() of the last motion's end
        self._target: int | None = None         # a move's target, counts, until it comes to rest (not a jog's, a run's)
        self.off_target: float | None = None    # joint deg: the last move came to rest this far off; moves wait
        self._still_counts: int | None = None   # the encoder's count when it last moved more than STILL_COUNTS ...
        self._still_since = 0.0                 # ... and when (time.monotonic()): _stuck_at_rest
        self._last_acc = config.DEFAULT_ACC
        self._jog: int | None = None
        self._jog_keepalive = 0.0
        self._jog_goal: int | None = None       # the running jog's F5 target, counts
        self._jog_rpm = 0
        self._window_stop = False
        self._stop_check: float | None = None   # when a sent stop should have taken (time.monotonic()): see _tick
        self._stop_sent = 0.0
        self._last_page = time.monotonic()
        self._last_page_halt = 0.0
        self._online = False
        self._came_on_at: float | None = None   # time.monotonic() the board came on (first seen, or back from a
        #                                         silence): its settings are read BOARD_SETTLE_S after (_settle_left)
        self._offline_since: float | None = None
        self._zero_pending = True               # Set zero once the board answers, stopped (the module's notes)
        self._zero_epoch = 0                    # bumped whenever the encoder's zero moves (or may have): a reference
        #                                         kept from before one is wrong after it (restore_reference)
        self._home_mark: tuple[int, int] | None = None   # the last homing's (switch's count, _zero_epoch then): the
        #                                         switch's place while the epoch holds (set_reference, set_home)
        self._homed_how: str | None = None      # that homing's kind and time (an ISO time), for the homing record
        self._homed_at: str | None = None
        self._first_on = True                   # not seen this run yet: its first come-on may keep a recorded homing
        self._zeroing = False
        self._zero_failed = False               # every automatic try failed: moves wait for Set zero or homing
        self._zero_replied = 0.0                # time.monotonic() of the last 0x92 status 1
        self.new_can_id: int | None = None      # the id a 0x8B is moving the board to, while it runs
        self._version_asked = 0.0
        self._last_recording: list[tuple] = []
        self.routine = None                     # a routines.Routine while one runs or after it ends
        self._shape_gen = 0                    # bumped by every stop: a running Shaper sends nothing after it
        self._shaper: Shaper | None = None
        self._fast_s = 0.02
        self._poll_profile = (FAST_POLL, SLOW_POLL, self._fast_s)
        self.microsteps: int | None = None      # the board's 0x84, read once it answers (speed_factor)
        self._board_asked = 0.0
        self.worker.driver(self.can_id)
        self._apply_poll()
        self.worker.add_listener(self._on_reply, self._tick)
        if self._owns_worker:
            self.worker.start()

    def close(self) -> None:
        """Stop this motor's tests, polling and listening (and its bus thread, if it has its own)."""
        if self.routine is not None:
            self.routine.cancel.set()
        with self._lock:
            self._stop_shaper()
        self.worker.remove_listener(self._on_reply)
        self.worker.remove_poll(self.can_id)
        if self._owns_worker:
            self.worker.close()

    @property
    def notices(self) -> list[dict[str, Any]]:
        return self._notices.since(0)

    def _apply_poll(self) -> None:
        """Poll the board: the current profile, or - an inactive motor on a Rig, at the default profile - slower.
        The default profile reads the home switch at a pace of its own (IO_POLL); a test's profile names its reads."""
        fast, slow, fast_s = self._poll_profile
        if self._poll_profile != (FAST_POLL, SLOW_POLL, self._fast_s):
            self.worker.set_poll(self.can_id, fast, slow, fast_s)
        elif self._background:
            self.worker.set_poll(self.can_id, fast, slow, BACKGROUND_FAST_S, BACKGROUND_SLOW_S, IO_POLL,
                                 BACKGROUND_IO_S)
        else:
            self.worker.set_poll(self.can_id, fast, slow, fast_s, mid=IO_POLL, mid_s=IO_S)

    def set_background(self, background: bool) -> None:
        with self._lock:
            self._background = background
            self._apply_poll()

    def card(self) -> dict[str, Any]:
        """What a motor card on the page shows."""
        with self._lock:
            r, now = self.readout, time.monotonic()
            fresh = {k: now - t < 1.0 for k, t in r.updated.items()}
            return {
                "joint": self.joint_config.name, "can_id": self.can_id, "mode": self.mode, "online": self._online,
                "value": None if r.counts is None else self.to_value(r.counts),
                "unit": "°" if self.mode == "joint" else "° motor", "referenced": self.zero_deg is not None,
                "speed": None if r.speed_rpm is None else (self.joint().rpm_to_dps(r.speed_rpm) if self.mode == "joint"
                                                            else r.speed_rpm),
                "speed_unit": "°/s" if self.mode == "joint" else "RPM", "speed_cap": self.speed_cap(),
                "enabled": r.enabled if fresh.get("enabled") else None,
                "moving": self._moving(), "stalled": bool(r.stalled), "motion": self.motion,
                "switch_on": None if r.io is None or not fresh.get("io") else (r.io & 1) == 0,
                "switch_changes": self.switch.changes,
                "switch_on_at": None if self.switch.on_counts is None else self.to_value(self.switch.on_counts),
                "switch_off_at": None if self.switch.off_counts is None else self.to_value(self.switch.off_counts),
                "limits_on": self.limits.on,
                "testing": self.routine is not None and self.routine.active,
                "test": None if self.routine is None else self.routine.brief(),
                "homed": self.zero_deg is not None and self.reference.startswith(("homed", "centre homed")),
                "off_target": self.off_target,
                "arm_limits": self.zero_deg is not None,   # the arm's saved limits apply
                "unsaved": bool(self.unsaved()),
                "board_differs": bool(self.board_diff()),
                "twin": self.twin_view(),
            }

    def twin_view(self) -> dict[str, Any]:
        """What the Twin draws for this motor, in joint degrees (the URDF's angle): `deg` the measured angle (from
        the encoder's zero without a reference; None before a reading, and in bench mode, where the motor is no
        joint), `target_deg` the target of the move under way (None: none, or a jog, run or homing, which have none),
        `min_deg` / `max_deg` the limits as the Limits block shows them (None: open)."""
        with self._lock:
            if self.mode != "joint":
                return {"deg": None, "target_deg": None, "min_deg": None, "max_deg": None}
            view = self.limit_view()
            return {"deg": self.value_now(),
                    "target_deg": None if self._target is None else self.to_value(self._target),
                    "min_deg": view["min"], "max_deg": view["max"]}

    def share_view(self) -> dict[str, Any]:
        """What the live angle stream (share.py) sends for this joint: `deg` its angle now (as twin_view: None before
        a reading and in bench mode), `urdf_deg` that angle mapped to the URDF's by the arm's saved settings
        (JointSettings.to_urdf), `t_ns` when the reading behind it came (python-can's receive time, ns), `homed` (by
        a homing, as the card says), `referenced` (homed or set by hand) and `online`."""
        with self._lock:
            deg = self.value_now() if self.mode == "joint" else None
            mapping = self.arm.joint(self.joint_config.name)
            return {"deg": deg, "urdf_deg": None if deg is None else mapping.to_urdf(deg),
                    "t_ns": None if deg is None else self.readout.counts_ns,
                    "homed": self.zero_deg is not None and self.reference.startswith(("homed", "centre homed")),
                    "referenced": self.zero_deg is not None, "online": self._online}

    # --- units ------------------------------------------------------------------------------------------------------

    @staticmethod
    def _config_named(name: str) -> JointConfig:
        for c in config.JOINTS:
            if c.name == name:
                return c
        raise Refused(f"no joint named {name!r} in config.JOINTS")

    def joint(self) -> Joint:
        """The joint with the session's sign and reference (zero_deg 0 when there is none)."""
        cfg = replace(self.joint_config, can_id=self.can_id, sign=self.sign)
        return Joint(cfg, None, 0.0 if self.zero_deg is None else self.zero_deg)

    def counts_per_unit(self) -> float:
        """Encoder counts per the mode's position unit (a joint degree, or a motor degree)."""
        return self.joint().counts_per_deg if self.mode == "joint" else 1 / MOTOR_DEG_PER_COUNT

    def to_value(self, counts: int) -> float:
        """`counts` in the mode's unit: motor degrees, the joint's angle, or (no reference) joint degrees from the
        encoder's zero."""
        with self._lock:
            if self.mode == "bench":
                return counts * MOTOR_DEG_PER_COUNT
            joint = self.joint()
            if self.zero_deg is None:
                return self.sign * counts / joint.counts_per_deg
            return joint.counts_to_deg(counts)

    def value_to_counts(self, value: float) -> int:
        """The mode's unit -> encoder counts (to_value's inverse)."""
        with self._lock:
            if self.mode == "bench":
                return round(value / MOTOR_DEG_PER_COUNT)
            joint = self.joint()
            if self.zero_deg is None:
                return round(self.sign * value * joint.counts_per_deg)
            return joint.deg_to_counts(value)

    def value_now(self) -> float | None:
        counts = self.readout.counts
        return None if counts is None else self.to_value(counts)

    def _value_dir(self) -> int:
        """+1 when the mode's value grows with the encoder's count, -1 when it falls (joint mode, sign -1)."""
        return 1 if self.mode == "bench" or self.sign > 0 else -1

    def _read_board_values(self) -> dict[str, int | None] | None:
        """0x00 reads (5.1.10) of the board settings the arm's settings hold (BOARD_CODES), and with them the
        microsteps the speed values scale by. A setting the board cannot read back (FF FF; firmware before V1.0.6) is
        None, and 16 microsteps stay assumed; None when a read gets no reply (or the bench moved to another board)."""
        can_id, got = self.can_id, {}
        for name, code in BOARD_CODES.items():
            reply = self.worker.request(can_id, bytes([Cmd.READ_PARAM, code]), code=code, timeout=0.3)
            if reply is None:
                return None
            raw = bytes(reply.data[1:1 + SETTINGS[code][1]])
            got[name] = None if not raw or bytes(reply.data[1:3]) == b"\xff\xff" else int.from_bytes(raw, "big")
        with self._lock:
            if can_id != self.can_id:
                return None
            if got["microsteps"] is not None:
                self.microsteps = got["microsteps"]
        return got

    def _settle_left(self, now: float | None = None) -> float:
        """Seconds until a board that came on may be read for its settings (BOARD_SETTLE_S after; the module's
        notes); 0 once it may, or while it has not answered yet (a read then gets no reply anyway)."""
        if self._came_on_at is None:
            return 0.0
        return max(0.0, BOARD_SETTLE_S - ((time.monotonic() if now is None else now) - self._came_on_at))

    def _read_board(self) -> None:
        """The tick's read of the board settings, BOARD_SETTLE_S after the board came on (`board_now`; tried again in
        5 s while a read gets no reply): it says when the microsteps scale the speeds, and when the settings differ
        from the saved."""
        got = self._read_board_values()
        if got is None:
            return
        with self._lock:
            self.board_now = got
        if self.microsteps is not None and self.microsteps not in (16, 32, 64):
            self.notice(f"{self.microsteps} microsteps: the board's speed unit is {self.speed_factor:g} RPM; the "
                        "dashboard scales every speed to match")
        if diff := self.board_diff():
            self.notice("The board's settings differ from the arm's saved ones: " + self._diff_text(diff)
                        + " - Write saved settings (Setup) puts the saved ones on it", "warn")

    def _saved_bounds(self) -> tuple[int | None, int | None] | None:
        """The arm's saved limits in counts (lo, hi) under the reference - None on a side not set (open); None
        without a reference. Under the lock."""
        if self.zero_deg is None:
            return None
        joint = self.joint()
        a, b = (joint.deg_to_counts(d) if math.isfinite(d) else None
                for d in self.arm.joint(self.joint_config.name).limits_deg())
        return (a, b) if self.sign > 0 else (b, a)   # sign -1: the joint's max is the low count end

    def home_angle(self) -> float:
        """The joint's angle at its home switch: its saved home_deg, else 0 (none saved: the switch is the zero)."""
        return self.arm.joint(self.joint_config.name).home()

    def _homed_count(self) -> int | None:
        """The home switch's encoder count from the last homing, while the encoder's zero has not moved since (None
        otherwise). Under the lock."""
        mark = self._home_mark
        return mark[0] if mark is not None and mark[1] == self._zero_epoch else None

    def search_span(self) -> float:
        """How far homing looks for the switch, joint degrees: the saved limits' span when both are set, else a
        whole turn of the joint - a distance to look, not a limit."""
        lo, hi = self.arm.joint(self.joint_config.name).limits_deg()
        return hi - lo if math.isfinite(lo) and math.isfinite(hi) else 360.0

    def _bounds(self, *, even_off: bool = False) -> tuple[int | None, int | None]:
        """(lo, hi) in counts: with a reference the arm's saved limits, without one the limits set for this run (None
        for an open side); both None while the limits are off (unless `even_off`, for showing them)."""
        if not self.limits.on and not even_off:
            return None, None
        saved = self._saved_bounds()
        return saved if saved is not None else (self.limits.count_lo, self.limits.count_hi)

    def limit_view(self) -> dict[str, Any]:
        """The limits as the page shows them: min and max in the mode's unit (None: open); `arm`: they are the arm's
        saved limits (a reference), each side's `*_set` whether one is set; the preset; the home angle (joint
        degrees: `home`, 0 unless `home_set`)."""
        with self._lock:
            lo, hi = self._bounds(even_off=True)
            low, high = (None if c is None else self.to_value(c) for c in (lo, hi))
            mn, mx = (low, high) if self._value_dir() > 0 else (high, low)
            saved = self.arm.joint(self.joint_config.name)
            view = {"on": self.limits.on, "min": mn, "max": mx, "arm": self.zero_deg is not None,
                    "min_set": mn is not None, "max_set": mx is not None, "home": saved.home(),
                    "home_set": saved.home_deg is not None}
            if view["arm"]:
                # the page's min / max are the joint's in joint mode; in bench mode (motor degrees) min is the low
                # count end, the joint's min only with sign +1
                low_side, high_side = ("min_deg", "max_deg") if self.sign > 0 else ("max_deg", "min_deg")
                sides = ("min_deg", "max_deg") if self.mode == "joint" else (low_side, high_side)
                view["min_set"], view["max_set"] = (getattr(saved, s) is not None for s in sides)
                if saved.preset_deg is not None:
                    view["preset"] = self.to_value(self.joint().deg_to_counts(saved.preset_deg))
            view.setdefault("preset", None)   # where homing ends (the saved preset), once the joint has a reference
            return view

    def window(self) -> tuple[float | None, float | None]:
        """The travel the limits allow now, in the mode's unit; None for an open side (or the limits off)."""
        with self._lock:
            if not self.limits.on:
                return None, None
            view = self.limit_view()
            return view["min"], view["max"]

    def speed_cap(self) -> float:
        """The fastest the mode allows: deg/s of the joint, or RPM of the motor."""
        with self._lock:
            if self.mode == "bench":
                return min(self.limits.bench_rpm, BENCH_RPM_CEILING)
            return min(self.limits.joint_speed, self.joint_speed_ceiling())

    def _start_speed_limits(self) -> dict[str, float]:
        """The speed limits a card starts with, and gets on a new joint: joint_speed is start_joint_speed when given
        (--max-joint-speed), else the joint's saved one (the arm's settings) - never past the joint's ceiling;
        bench_rpm is the joint's saved one on this machine, else Limits' default: nothing carries over from the last
        joint."""
        name = self.joint_config.name
        bench = self.saved.bench_rpm(name) if self.saved is not None else None
        speed = self.start_joint_speed or self.arm.joint(name).max_speed_dps
        return {"joint_speed": min(speed, self.joint_speed_ceiling()),
                "bench_rpm": min(bench or Limits.bench_rpm, BENCH_RPM_CEILING)}

    def _start_moves(self) -> tuple[dict[str, float], Profile]:
        """The Speed per mode and the smoothing a card starts with, and gets on a new joint: joint mode's Speed and
        the smoothing the arm's saved ones, bench mode's Speed this machine's (else DEFAULT_SPEED). A saved smoothing
        value the dashboard would refuse keeps shaping.Profile's default, and `smoothing_problem` says so."""
        name = self.joint_config.name
        saved = self.arm.joint(name)
        bench = self.saved.bench_speed(name) if self.saved is not None else None
        values = {**saved.smoothing, "acc": saved.acc}
        profile = Profile().with_saved(values)
        refused = [k for k, v in values.items() if getattr(profile, k, None) != v]
        self.smoothing_problem = (None if not refused else f"the saved {', '.join(refused)} cannot be used here: "
                                  "the default holds (Save writes what the page shows)")
        return {"joint": saved.speed_dps, "bench": bench or DEFAULT_SPEED["bench"]}, profile

    def move_speed(self) -> float:
        """The Speed the mode's moves and jogs go at when the page gives none: the joint's own, never above the cap."""
        with self._lock:
            return min(self.speeds[self.mode], self.speed_cap())

    def set_move_speed(self, speed: float) -> None:
        """The mode's Speed for this joint (held to the cap): joint mode's a trial value until Save, bench mode's
        saved on this machine (`saved`)."""
        if not (math.isfinite(speed) and speed > 0):
            raise Refused(f"speed {speed:g}: a speed above 0")
        with self._lock:
            self.speeds[self.mode] = min(float(speed), self.speed_cap())
            bench, name, value = self.mode == "bench", self.joint_config.name, self.speeds[self.mode]
        if bench and self.saved is not None:
            try:
                self.saved.put_bench_speed(name, value)
            except OSError as e:
                self.notice(f"Bench speed set, but not saved for the next run: {e}", "warn")

    def joint_speed_ceiling(self) -> float:
        """The fastest joint speed limit the page may set, deg/s: BENCH_RPM_CEILING of the motor through the joint's
        gearing (the wrist roll's 2:1 3000 deg/s, the elbow's 22.5:1 266.7)."""
        return abs(self.joint().rpm_to_dps(BENCH_RPM_CEILING))

    @property
    def speed_factor(self) -> float:
        """Real motor RPM per unit of the board's speed value: 1 at 16, 32 or 64 microsteps, 16 / microsteps at any
        other (9.1: "the speed value is calibrated based on 16/32/64 subdivisions ... other subdivisions ... based
        on 16": at 128 a value of 1200 runs 150 RPM). 16 is assumed until the board's 0x84 has been read."""
        m = self.microsteps or 16
        return 1.0 if m in (16, 32, 64) else 16 / m

    def speed_to_rpm(self, speed: float) -> int:
        """`speed` in the mode's unit -> the board's speed value (whole RPM at 16/32/64 microsteps, finer at more:
        speed_factor), never above the cap - rounded down where rounding would pass it."""
        cap = self.speed_cap()
        if not 0 < speed <= cap + 1e-9:
            raise Refused(f"speed {speed:g} outside 0..{cap:g} {'RPM' if self.mode == 'bench' else 'deg/s'} (the cap)")
        f = self.speed_factor
        joint = self.joint()
        actual = speed if self.mode == "bench" else joint.dps_to_rpm(speed)
        in_unit = (lambda rpm: rpm) if self.mode == "bench" else joint.rpm_to_dps
        value = max(1, round(actual / f))
        while value > 1 and in_unit(value * f) > cap + 1e-9:
            value -= 1
        if in_unit(value * f) > cap + 1e-9:
            raise Refused(f"{cap:g} is under the board's slowest step ({in_unit(f):.3g} at {self.microsteps or 16} "
                          "microsteps)")
        if value > MAX_SPEED_RPM:
            raise Refused(f"{speed:g} needs a speed value of {value}, past the board's {MAX_SPEED_RPM} "
                          f"({MAX_SPEED_RPM * f:g} RPM at {self.microsteps} microsteps)")
        return value

    def check(self, value: float, speed: float, acc: int) -> tuple[int, int]:
        """(position counts, RPM) for a move to `value` at `speed` (the mode's units); raises Refused."""
        with self._lock:
            if not 0 <= acc <= MAX_ACC:
                raise Refused(f"acc {acc} outside 0..{MAX_ACC}")
            if not math.isfinite(value):
                raise Refused(f"not a position: {value}")
            rpm = self.speed_to_rpm(speed)
            counts = self.value_to_counts(value)
            if abs(counts) > INT24_MAX:
                raise Refused(f"{value:g} is past {RANGE_NOTE}: Set zero nearer it first (the motor does not move)")
            lo, hi = self._bounds()
            if (lo is not None and counts < lo) or (hi is not None and counts > hi):
                mn, mx = self.window()
                span = f"{'open' if mn is None else f'{mn:.2f}'} .. {'open' if mx is None else f'{mx:.2f}'}"
                side = "min" if mn is not None and value < mn else "max"
                raise Refused(f"{value:g} is outside the limits ({span}): {self._limit_hint(side)}")
            return counts, rpm

    def _limit_hint(self, side: str) -> str:
        """What the page's `side` limit ("min" / "max") is, and how to get past it. Under the lock."""
        if not self.limit_view()["arm"]:
            return "switch the limits off to go past them"
        return f"the arm's saved {side} - set it again, × beside it (Limits) clears it, or switch the limits off"

    # --- page settings ----------------------------------------------------------------------------------------------

    def touch(self) -> None:
        """The page is there (every request it makes)."""
        self._last_page = time.monotonic()

    def notice(self, text: str, level: str = "info") -> None:
        if self.tagged:
            text = f"{self.joint_config.name}: {text}"
        self._notices.add(text, level)
        self.worker.note(text)

    def _require_idle(self, what: str, *, routine: bool = False) -> None:
        """Refused while the motor moves, or (unless `routine`: the test's own step) while a test runs."""
        if not routine and self.routine is not None and self.routine.active:
            raise Refused(f"a test is running ({self.routine.title}): cancel it before {what}")
        if self.motion is not None:
            raise Refused(f"the motor is busy ({self.motion}): stop it before {what}")

    def select(self, joint: str, can_id: int) -> None:
        """Drive `joint`'s board at `can_id` (the joint's own id need not be set on the board yet)."""
        if not 1 <= can_id <= 0x7FF:
            raise Refused("a CAN id is 1..2047")
        cfg = self._config_named(joint)
        with self._lock:
            self._require_idle("changing the board")
            changed = (cfg.name, can_id) != (self.joint_config.name, self.can_id)
            new_joint = cfg.name != self.joint_config.name
            if can_id != self.can_id:
                self.worker.remove_poll(self.can_id)
            self.joint_config, self.can_id, self.sign = cfg, can_id, cfg.sign
            if changed:
                self.zero_deg, self.reference = None, "not set"
                self._zero_epoch += 1
                self.readout = Readout()
                self.switch = SwitchLog()
                self._back_on_target()
                self.limits = replace(self.limits, on=True, count_lo=None, count_hi=None)
                self.microsteps = None
                self.board_now = None
            if new_joint:   # its own speeds and smoothing: the last joint's may be far too fast for this one's gearing
                self.limits = replace(self.limits, **self._start_speed_limits())
                self.speeds, self.profile = self._start_moves()
            self.worker.driver(can_id)
            self._apply_poll()
        self.notice(f"Board: {cfg.name} at CAN id {can_id} (0x{can_id:02X})")

    def set_mode(self, mode: str) -> None:
        if mode not in ("joint", "bench"):
            raise Refused("the mode is joint or bench")
        with self._lock:
            if mode != self.mode:
                self._require_idle("changing the mode")
                self.mode = mode
        if mode == "bench":
            self.notice("Bench mode: motor degrees and RPM; your limits apply while they are on", "warn")

    def set_speed_limits(self, joint_speed: float | None = None, bench_rpm: float | None = None) -> None:
        """The speed caps: joint mode's deg/s (up to joint_speed_ceiling) - a trial value until Save - and bench mode's
        RPM (up to BENCH_RPM_CEILING), saved on this machine (`saved`): the next run starts there."""
        with self._lock:
            new = self.limits
            if joint_speed is not None:
                ceiling = self.joint_speed_ceiling()
                if not 0 < joint_speed <= ceiling + 1e-9:
                    raise Refused(f"joint speed limit 0..{math.floor(ceiling * 10) / 10:g} deg/s (the motor's "
                                  f"{BENCH_RPM_CEILING} RPM through {self.joint_config.name}'s gearing)")
                new = replace(new, joint_speed=float(joint_speed))
            if bench_rpm is not None:
                if not 1 <= bench_rpm <= BENCH_RPM_CEILING:
                    raise Refused(f"bench speed limit 1..{BENCH_RPM_CEILING} RPM")
                new = replace(new, bench_rpm=float(bench_rpm))
            self.limits = new
            joint = self.joint_config.name
        if bench_rpm is not None and self.saved is not None:
            try:
                self.saved.put_bench_rpm(joint, new.bench_rpm)
            except OSError as e:
                self.notice(f"Bench speed limit set, but not saved for the next run: {e}", "warn")

    def set_profile(self, **values: Any) -> None:
        """This joint's smoothing (shaping.Profile): kind 'board' or 'scurve', curve, ease_s, rate_hz, follow_acc,
        and acc (the board ramp). It applies to the next move or jog: a trial value until Save."""
        with self._lock:
            new = replace(self.profile, **{k: v for k, v in values.items() if k in asdict(self.profile) and v is not None})
            new.ease_s, new.rate_hz = float(new.ease_s), float(new.rate_hz)
            new.follow_acc, new.acc = int(new.follow_acc), int(new.acc)
            if (problem := new.problem()) is not None:
                raise Refused(problem)
            self.profile = new

    def set_poll_period(self, ms: float) -> None:
        """How often the encoder, speed and status are read (the graph's detail): 5, 10 or 20 ms."""
        if ms not in (5, 10, 20):
            raise Refused("the poll period is 5, 10 or 20 ms")
        with self._lock:
            default = self._poll_profile == (FAST_POLL, SLOW_POLL, self._fast_s)
            self._fast_s = ms / 1000
            if default:
                self._poll_profile = (FAST_POLL, SLOW_POLL, self._fast_s)
                self._apply_poll()

    def write_pid(self, loop: str, **gains: int) -> str:
        """5.3 (firmware V1.0.8+): the position loop's Kp, Ki (sent together) and Kd, Kv (together), 0-1024 each."""
        if loop not in PID_CODES:
            raise Refused("the loop is vfoc or close")
        with self._lock:
            self._require_idle("changing the PID gains")
        code, sent = PID_CODES[loop], []
        for sub, (a, b) in ((0, ("kp", "ki")), (1, ("kd", "kv"))):
            if gains.get(a) is None and gains.get(b) is None:
                continue
            if gains.get(a) is None or gains.get(b) is None:
                raise Refused(f"{a} and {b} go together")
            for name in (a, b):
                if not 0 <= int(gains[name]) <= 1024:
                    raise Refused(f"{name} {gains[name]} outside 0..1024")
            data = bytes([code, sub]) + int(gains[a]).to_bytes(2, "big") + int(gains[b]).to_bytes(2, "big")
            self._status_command(data, f"set {a}/{b} ({loop}; firmware V1.0.8+)", timeout=0.5)
            sent.append(f"{a} {gains[a]}, {b} {gains[b]}")
        return f"{loop}: " + "; ".join(sent) if sent else "nothing to write"

    def read_pid(self, loop: str) -> dict[str, str | None]:
        """5.3's read-backs (00 code 00 / 00 code 01), as the raw bytes the board sends."""
        if loop not in PID_CODES:
            raise Refused("the loop is vfoc or close")
        code, out = PID_CODES[loop], {}
        for sub, name in ((0, "kp_ki"), (1, "kd_kv")):
            reply = self.worker.request(self.can_id, bytes([Cmd.READ_PARAM, code, sub]), code=code, timeout=0.3)
            out[name] = None if reply is None else bytes(reply.data[1:]).hex(" ")
        return out

    # --- the arm's saved settings ------------------------------------------------------------------------------------

    def trial(self) -> dict[str, Any]:
        """The page's values for what the arm's settings hold: joint mode's Speed limit and Speed (deg/s), the board
        ramp and the S-curve."""
        with self._lock:
            smoothing = asdict(self.profile)
            acc = smoothing.pop("acc")
            return {"max_speed_dps": self.limits.joint_speed,
                    "speed_dps": min(self.speeds["joint"], self.limits.joint_speed), "acc": acc, "smoothing": smoothing}

    def saved_view(self) -> dict[str, Any]:
        """The joint's saved settings as the page shows them: the S-curve as saved, shaping.Profile's defaults filling
        in a field not saved (a value the dashboard cannot take shows as it is: smoothing_problem)."""
        s = self.arm.joint(self.joint_config.name)
        smoothing = {**asdict(Profile()), **s.smoothing}
        smoothing.pop("acc")
        return {"min_deg": s.min_deg, "max_deg": s.max_deg, "preset_deg": s.preset_deg, "home_deg": s.home_deg,
                "max_speed_dps": s.max_speed_dps, "speed_dps": s.speed_dps,
                "acc": s.acc, "smoothing": smoothing, "board": asdict(s.board)}

    def unsaved(self) -> list[str]:
        """What the page shows that differs from the saved settings: max_speed_dps, speed_dps, acc, smoothing."""
        trial, saved = self.trial(), self.saved_view()
        out = [k for k in ("max_speed_dps", "speed_dps") if abs(trial[k] - saved[k]) > 1e-9]
        return out + [k for k in ("acc", "smoothing") if trial[k] != saved[k]]

    def board_diff(self) -> list[dict[str, Any]]:
        """The board settings the board has (read) that differ from the saved ones (recorded): field, name, board,
        saved - work mode first."""
        with self._lock:
            now, saved = self.board_now, self.arm.joint(self.joint_config.name).board
        if now is None:
            return []
        return [{"field": f, "name": BOARD_NAMES[f], "board": now[f], "saved": getattr(saved, f)} for f in BOARD_CODES
                if getattr(saved, f) is not None and now.get(f) is not None and now[f] != getattr(saved, f)]

    @staticmethod
    def _board_value(field_name: str, value: int | None) -> str:
        if value is None:
            return "not readable"
        if field_name == "work_mode":
            return f"{value} {WORK_MODES.get(value, '?')}"
        if field_name == "current_ma":
            return f"{value} mA"
        if field_name == "holding_current":
            return f"holding {(value + 1) * 10} %"
        return f"{value} microsteps"

    def _diff_text(self, diff: list[dict[str, Any]]) -> str:
        return ", ".join(f"{d['name']} {self._board_value(d['field'], d['board'])} (saved "
                         f"{self._board_value(d['field'], d['saved'])})" for d in diff)

    def save_arm_settings(self) -> str:
        """Save: the page's Speed limit, Speed, board ramp and S-curve become the joint's saved settings, with the
        board settings read off the board now (the saved ones kept when it does not answer, or came on less than
        BOARD_SETTLE_S ago: the module's notes); written to the file at once. Returns what was saved."""
        name = self.joint_config.name
        settling = self._settle_left()
        got = None if settling else self._read_board_values()
        changes: dict[str, Any] = self.trial()
        if got is not None:
            with self._lock:
                self.board_now = got
            changes["board"] = BoardSettings(**got)
        t = changes
        shape = (f"S-curve {t['smoothing']['curve']} {t['smoothing']['ease_s']:g} s" if t["smoothing"]["kind"] == "scurve"
                 else "no S-curve")
        board = (f"board settings not read (the board just came on: they are read {BOARD_SETTLE_S:g} s after): the "
                 "saved ones kept" if settling else
                 "board settings not read (no reply): the saved ones kept" if got is None else
                 "board " + ", ".join(self._board_value(f, got[f]) for f in BOARD_CODES))
        text = (f"Saved: speed limit {t['max_speed_dps']:g} °/s, speed {t['speed_dps']:g} °/s, board ramp {t['acc']}, "
                f"{shape}; {board}")
        try:
            self.arm.update(name, **changes)
        except SettingsError as e:
            raise Refused(f"not saved: {e}") from e
        except OSError as e:
            self.notice(f"{text} - for this run only: the settings file could not be written ({e})", "warn")
            return f"{text} (this run only: not written)"
        if self.arm.path is None:
            text += " (this run only: no settings file is written)"
        self.notice(text)
        return text

    def write_saved_board(self) -> str:
        """Write the saved board settings that differ from the board's own (board_diff) to the board, work mode first;
        each write is checked (write_setting). Returns what was written."""
        if self.board_now is None:
            if left := self._settle_left():
                raise Refused(f"the board just came on: its settings are read {BOARD_SETTLE_S:g} s after - try again "
                              f"in {math.ceil(left)} s")
            raise Refused("the board's settings are not read yet: is it answering?")
        diff = self.board_diff()
        if not diff:
            return "the board has the saved settings already"
        for d in diff:
            self.write_setting(BOARD_CODES[d["field"]], d["saved"])
        text = "Wrote the saved board settings: " + ", ".join(
            f"{d['name']} {self._board_value(d['field'], d['saved'])}" for d in diff)
        self.notice(text)
        return text

    # --- shaped moves (shaping.Shaper) ------------------------------------------------------------------------------

    def _stop_shaper(self) -> None:
        """Under the lock: no shaped speed is sent after this."""
        self._shape_gen += 1
        self._shaper = None
        self.readout.cmd_rpm = None

    def _start_shaper(self, start: int, value: int, *, target: int | None = None, jog_dir: int | None = None) -> None:
        """A Shaper up to the board's speed `value` (as speed_to_rpm gives it)."""
        with self._lock:
            f = self.speed_factor
            shaper = Shaper(self, self._shape_gen, start, value * f, target=target, jog_dir=jog_dir, lead_s=JOG_LEAD_S,
                            factor=f)
            self._shaper = shaper
        shaper.start()

    def _shaper_done(self, shaper: Shaper) -> None:
        with self._lock:
            if self._shaper is shaper:
                self._shaper = None

    def set_limits_on(self, on: bool) -> None:
        with self._lock:
            self.limits = replace(self.limits, on=bool(on))
        if not on:
            self.notice("Limits off: nothing limits the position now - only the speed cap and STOP", "warn")

    def set_limit(self, side: str, value: float | None = None, *, here: bool = False) -> str:
        """Set the min or max limit: where the motor is now (`here`), at `value` (the mode's unit), or clear it
        (`value` None). With a reference it is the arm's saved limit, written to the file at once (joint mode; a
        cleared side is open); without one it is this run's (a cleared side is open too). Returns what was done."""
        if side not in ("min", "max"):
            raise Refused("a limit is min or max")
        with self._lock:
            if here:
                counts = self.readout.counts
                if counts is None or self._stale("counts", 0.5):
                    raise Refused("no fresh encoder reading: is the board answering?")
            elif value is None:
                counts = None
            else:
                if not math.isfinite(value):
                    raise Refused(f"not a position: {value}")
                counts = self.value_to_counts(value)
                if abs(counts) > INT24_MAX:
                    raise Refused(f"{value:g} is past {RANGE_NOTE}")
            if self.zero_deg is not None:
                if self.mode != "joint":
                    raise Refused("the arm's saved limits are the joint's degrees: set them in joint mode")
                deg = None if counts is None else self.to_value(counts)
            else:
                key = "count_lo" if (side == "min") == (self._value_dir() > 0) else "count_hi"
                new = replace(self.limits, **{key: counts})
                if new.count_lo is not None and new.count_hi is not None and new.count_lo >= new.count_hi:
                    raise Refused("the min limit must be below the max")
                self.limits = new
                return (f"{side} cleared: open" if counts is None else f"{side} limit set for this run"
                        " (not saved: the joint has no reference)")
        return self._save_limit(side, deg)

    def _save_limit(self, side: str, deg: float | None) -> str:
        """The arm's saved `side` limit at `deg` - any angle (config.JOINTS' are the CAD's and cap nothing) - or
        cleared (None: open that side), written to the file at once."""
        saved = self.arm.joint(self.joint_config.name)
        if deg is not None:
            deg = round(deg, LIMIT_DECIMALS)
            a, b = saved.limits_deg()
            if (side == "min" and deg >= b) or (side == "max" and deg <= a):
                raise Refused(f"the min limit must be below the max ({span_text(a, b)} now)")
        text = f"{side} saved: {deg:.2f}°" if deg is not None else f"{side} cleared: open (no limit that side)"
        return self._write_saved(text, **{f"{side}_deg": deg})

    def _write_saved(self, text: str, **changes: Any) -> str:
        """The joint's saved settings changed (`changes`) and written to the file at once; `text` says what, in a
        notice and the result. A value the arm cannot take is Refused (nothing changes); a file that cannot be
        written leaves the change for this run."""
        try:
            self.arm.update(self.joint_config.name, **changes)
        except SettingsError as e:
            raise Refused(str(e)) from e
        except OSError as e:
            self.notice(f"{text} for this run, but the settings file could not be written: {e}", "warn")
            return f"{text} (this run only: not written)"
        if self.arm.path is None:
            text += " (this run only: no settings file is written)"
        self.notice(text)
        return text

    def set_preset(self, value: float | None = None, *, here: bool = False) -> str:
        """The joint's preset - where it goes after homing (the Homing tab's "then go to preset"): where it is now
        (`here`), at `value` (joint degrees), or cleared (None). The arm's saved setting, written to the file at once;
        it is the joint's angle, so it needs a reference and joint mode, and it lies inside the joint's limits."""
        cfg = self.joint_config
        with self._lock:
            if self.zero_deg is None:
                raise Refused("the preset is the joint's angle: home the joint (or set where it is) first")
            if self.mode != "joint":
                raise Refused("the preset is the joint's degrees: set it in joint mode")
            if here:
                counts = self.readout.counts
                if counts is None or self._stale("counts", 0.5):
                    raise Refused("no fresh encoder reading: is the board answering?")
                value = self.to_value(counts)
            if value is not None:
                if not math.isfinite(value):
                    raise Refused(f"not a position: {value}")
                value = round(value, LIMIT_DECIMALS)
                lo, hi = self.arm.joint(cfg.name).limits_deg()
                if not lo <= value <= hi:
                    raise Refused(f"{value:.2f}° is outside {cfg.name}'s limits {span_text(lo, hi)}: the preset lies "
                                  "inside them")
        text = f"preset saved: {value:.2f}°" if value is not None else "preset cleared: homing ends at home"
        return self._write_saved(text, preset_deg=value)

    def set_home(self, value: float | None) -> str:
        """The joint's home angle - the angle homing gives its switch - at `value` (joint degrees), or cleared
        (None: none saved, the switch is 0). The arm's saved setting, written to the file at once. It renames every
        joint angle by the change (the user's choice): the saved limits and preset move with it, keeping their place
        on the arm, and so does the reference."""
        with self._lock:
            self._require_idle("changing the home angle")
            if self.mode != "joint":
                raise Refused("the home angle is the joint's degrees: set it in joint mode")
            if value is not None and not math.isfinite(value):
                raise Refused(f"not an angle: {value}")
            return self._rename(value, "")

    def _rename(self, value: float | None, why: str) -> str:
        """Under the lock: the home angle at `value` (None: cleared, 0) - every joint angle renamed by the change: the
        saved limits, preset and URDF offset (written with it, at once) and the reference. `why` starts the notice."""
        cfg = self.joint_config
        saved = self.arm.joint(cfg.name)
        new = 0.0 if value is None else round(value, LIMIT_DECIMALS)
        delta = new - saved.home()
        moved = {side: round(getattr(saved, side) + delta, LIMIT_DECIMALS)
                 for side in ("min_deg", "max_deg", "preset_deg") if getattr(saved, side) is not None}
        text = why + (f"home angle saved: {new:g}°" if value is not None else "home angle cleared: the switch is 0°")
        if moved and delta:
            text += (f" - the saved {', '.join(s.removesuffix('_deg') for s in moved)} moved with it "
                     f"({delta:+.2f}°), in the same place on the arm")
        if saved.urdf_offset_deg is not None and delta:   # the same place on the arm, renamed: the same URDF angle
            shift = -saved.urdf_dir() * delta
            moved["urdf_offset_deg"] = round(saved.urdf_offset_deg + shift, LIMIT_DECIMALS)
            text += f"; the Twin's URDF offset by {shift:+.2f}°, drawing the arm where it is"
        result = self._write_saved(text, home_deg=None if value is None else new, **moved)
        count = self._homed_count()
        if count is not None:   # homed: the switch is at its new angle
            self.zero_deg = new - self.sign * count / self.joint().counts_per_deg
            self.reference = f"homed: the switch is at the home angle, {new:g}°"
        elif self.zero_deg is not None:
            self.zero_deg += delta
        return result

    def _clear_user_limits(self, why: str) -> None:
        if self.limits.count_lo is not None or self.limits.count_hi is not None:
            self.limits = replace(self.limits, count_lo=None, count_hi=None)
            self.notice(f"Your limits are cleared: {why} - set them again", "warn")

    def _referenced(self) -> None:
        """Under the lock: the joint has a reference now, so the arm's saved limits apply - they replace this run's."""
        had = self.limits.count_lo is not None or self.limits.count_hi is not None
        self.limits = replace(self.limits, count_lo=None, count_hi=None)
        lo, hi = self.arm.joint(self.joint_config.name).limits_deg()
        self.notice(f"The arm's saved limits apply: {span_text(lo, hi)}°" + (" (they replace this run's)" if had else ""))

    def set_sign(self, sign: int, *, routine: bool = False) -> None:
        if sign not in (1, -1):
            raise Refused("sign is +1 or -1")
        with self._lock:
            if not routine:
                self._require_idle("changing the sign")
            if sign != self.sign:
                self.sign = sign
                self._zero_epoch += 1   # a reference kept from before counts the other way
                if self.zero_deg is not None:
                    self.zero_deg, self.reference = None, "not set"
                    self.notice("Sign changed: the reference is cleared - set it again", "warn")

    def set_reference(self, deg: float) -> str:
        """The joint is at `deg` now: zero_deg follows from the encoder's count. On a joint homed since its encoder's
        zero last moved (joint mode), that names the switch's angle too: the joint's saved home angle follows, and its
        saved limits and preset move with it, keeping their place on the arm (set_home). Returns what was done."""
        with self._lock:
            self._require_idle("setting the reference")
            if self._moving():
                raise Refused("the motor is moving: set the reference with it stopped")
            counts = self.readout.counts
            if counts is None or self._stale("counts", 0.5):
                raise Refused("no fresh encoder reading: is the board answering?")
            if not math.isfinite(deg):
                raise Refused(f"not an angle: {deg}")
            joint = self.joint()
            zero_deg = deg - self.sign * counts / joint.counts_per_deg
            homed = self._homed_count()
            if homed is not None and self.mode == "joint":
                had = self.zero_deg is not None
                text = self._rename(zero_deg + self.sign * homed / joint.counts_per_deg,
                                    f"{self.joint_config.name} is at {deg:g}° now: ")
                if not had:
                    self._referenced()
                return text
            self.zero_deg = zero_deg
            self.reference = f"set by hand: {deg:g} deg at {counts} counts"
            text = f"Reference set: {self.joint_config.name} is at {deg:g} deg now (this run: not homed, so no home angle)"
            self.notice(text)
            self._referenced()
            return text

    def clear_reference(self, why: str = "") -> None:
        """No reference: angles count from the encoder's zero, and the arm's saved limits pause until one is set
        again (`why`, when given: the notice says so)."""
        with self._lock:
            had = self.zero_deg is not None
            self.zero_deg, self.reference = None, "not set"
        if had:
            self.notice(f"Reference cleared{f' ({why})' if why else ''}: the arm's saved limits pause until the joint "
                        "is homed or its reference set", "warn")

    def reference_at(self, counts: int, deg: float, why: str) -> None:
        """Centre homing's result: the joint is at `deg` where the encoder reads `counts` - the switch's middle, its
        home angle. The encoder's zero does not move; the arm's saved limits apply from now."""
        with self._lock:
            self.zero_deg = deg - self.sign * counts / self.joint().counts_per_deg
            self.reference = why
            self._home_mark = (counts, self._zero_epoch)
            self._homed_how, self._homed_at = "centre homed", _now_iso()
            self._referenced()

    def reference_snapshot(self) -> tuple[float | None, str, int]:
        """The reference now, to bring back if what clears it ends without a new one (restore_reference)."""
        with self._lock:
            return self.zero_deg, self.reference, self._zero_epoch

    def restore_reference(self, snapshot: tuple[float | None, str, int], why: str) -> bool:
        """Bring back the reference of `snapshot` - only if there was one, there is none now, and the encoder's zero
        has not moved (or may not have) since it was taken. True when it came back."""
        zero_deg, reference, epoch = snapshot
        with self._lock:
            if zero_deg is None or self.zero_deg is not None or epoch != self._zero_epoch:
                return False
            self.zero_deg, self.reference = zero_deg, reference
            self.notice(f"Reference back ({why})")
            self._referenced()
            return True

    def cancel_homing(self) -> str:
        """The Homing tab's Cancel: end this motor's homing and stop it at once - STOP's frames, to this board only
        (the user's choice: the others go on homing). Centre homing brings back the reference it cleared."""
        with self._lock:
            r = self.routine
            if r is None or not r.active or r.kind not in ("centre", "home"):
                raise Refused(f"{self.joint_config.name} is not homing")
        confirmed = self.halt("homing cancelled")
        return "homing cancelled: stopped" + ("" if confirmed else " (no confirmation from the board)")

    def clear_switch_log(self) -> None:
        """The page's Clear: the home switch's count of changes and its last on / off angles start again."""
        with self._lock:
            s = self.switch
            s.changes, s.on_counts, s.off_counts = 0, None, None

    def homed(self) -> None:
        """Homing succeeded: the encoder's zero is the switch's edge - joint mode's reference is the joint's home angle
        there, and the arm's saved limits apply; this run's limits, counted from the old zero, are cleared (in bench
        mode the reference too: it counted from the old zero)."""
        with self._lock:
            self._zero_pending = self._zero_failed = False   # homing zeroes the coordinate and the encoder alike
            self._zero_epoch += 1
            self._home_mark = (0, self._zero_epoch)
            self._homed_how, self._homed_at = "homed", _now_iso()
            self.switch.forget_counts()
            self._back_on_target()
            if self.mode == "joint":
                self.zero_deg = home = self.home_angle()
                self.reference = f"homed: the switch's edge is the home angle, {home:g} deg"
                self._referenced()
            else:
                self.zero_deg, self.reference = None, "not set"
                self._clear_user_limits("homing moved the encoder's zero")

    # --- the homing record (robotic_arm.homing, saved.HomingFile) -----------------------------------------------------

    def homing_entry(self) -> tuple[bool, homing.Homed | None]:
        """What the homing record should hold for this joint now (Rig.sync_homing): (decided, entry). Not decided
        until the board has come on this run - the record keeps what it holds, and the first come-on keeps it or not
        (_keep_homing). Then the joint's entry - homed by the user since the encoder's zero last moved, its zero
        settled and its coordinate on its reading - or None."""
        with self._lock:
            if self._first_on:
                return False, None
            switch, counts = self._homed_count(), self.readout.counts
            if (switch is None or counts is None or self._homed_at is None or self._zero_pending or self._zeroing
                    or self._zero_failed or self.off_target is not None):
                return True, None
            return True, homing.Homed(self.can_id, self.sign, switch, counts, self._homed_how or "homed",
                                      self._homed_at)

    def _keep_homing(self) -> bool:
        """The board's first come-on this run, under the lock: the user's homing the record holds for this joint
        (homing.holds: the same board and sign, its encoder where the last program left it) is kept instead of the
        board being zeroed (the user's choice). True when it was."""
        self._first_on = False
        name = self.joint_config.name
        entry = self.homing_file.get(name)
        if entry is None:
            return False
        why = homing.holds(entry, self.can_id, self.sign, self.readout.counts)
        if why is not None:
            self.notice(f"{name}: your homing from {entry.at} no longer holds ({why}) - home it again", "warn")
            return False
        self._zero_pending = self._zero_failed = False
        self._zero_epoch += 1
        self._home_mark = (entry.switch_counts, self._zero_epoch)
        self._homed_how, self._homed_at = entry.how, entry.at
        self._back_on_target()
        if self.mode == "joint":
            self.zero_deg = entry.zero_deg(self.home_angle(), self.joint().counts_per_deg)
            self.reference = f"homed ({entry.how} at {entry.at}, kept: the encoder reads where it was left)"
            self._referenced()
        self.notice(f"{name}: your homing from {entry.at} is kept - its encoder reads where it was left")
        return True

    # --- bus replies and the safety tick (bus thread) -----------------------------------------------------------------

    def _stale(self, key: str, age: float) -> bool:
        t = self.readout.updated.get(key)
        return t is None or time.monotonic() - t > age

    def _on_reply(self, reply: Reply, is_poll: bool) -> None:
        if reply.can_id != self.can_id:
            return
        r, d, code, now = self.readout, reply.data, reply.code, time.monotonic()
        with self._lock:
            if code == Cmd.READ_ENCODER and (counts := decode_encoder(reply)) is not None:
                r.counts, r.updated["counts"] = counts, now
                r.counts_ns = round(reply.timestamp * 1e9)
                if self._still_counts is None or abs(counts - self._still_counts) > STILL_COUNTS:
                    self._still_counts, self._still_since = counts, now
                self._add_sample()
            elif code == Cmd.READ_SPEED and len(d) >= 3:
                r.speed_rpm, r.updated["speed_rpm"] = decode_int16(d[1:3]), now
            elif code == Cmd.READ_STATUS and len(d) >= 2:
                r.status, r.updated["status"] = d[1], now
            elif code == Cmd.READ_ENABLED and len(d) >= 2:
                r.enabled, r.updated["enabled"] = d[1] == 1, now
            elif code == Cmd.READ_STALL and len(d) >= 2:
                r.stalled, r.updated["stalled"] = d[1] == 1, now
            elif code == Cmd.READ_IO and len(d) >= 2:
                r.io, r.updated["io"] = d[1], now
                self.switch.read(d[1] & 1, now, None if self._stale("counts", 0.2) else r.counts)
            elif code == Cmd.READ_POWER and (p := decode_power(reply)) is not None:
                r.millivolts, r.milliamps, r.updated["power"] = p.millivolts, p.milliamps, now
            elif code == Cmd.READ_ANGLE_ERROR and len(d) >= 5:
                r.angle_error, r.updated["angle_error"] = decode_int32(d[1:5]), now
            elif code == Cmd.READ_HOME_STATUS and len(d) >= 2:
                r.home_status, r.updated["home_status"] = tuple(d[1:]), now
            elif code == Cmd.READ_VERSION and (v := decode_version(reply)) is not None:
                r.version = f"{v.firmware_text} ({HARDWARE_NAMES.get(v.hardware, v.hardware)})"
            elif code == Cmd.SET_ZERO and reply.status == 1:
                self._zero_replied = now   # its waiter's, or a late one (_auto_zero)
                if self._zero_failed:      # every automatic try had timed out: this one took after all
                    self._zero_set_late()
                    self.notice("Zero set: the board answered a Set zero late")
            elif (code in (Cmd.MOVE_TO_AXIS, Cmd.MOVE_RELATIVE_AXIS, Cmd.SPEED) and not is_poll
                  and reply.status in (2, 3) and self.motion in ("move", "jog", "run", "step")
                  and self._shaper is None):   # a shaped move ends when its Shaper does (an update's 2 is not it)
                if reply.status == 3:
                    self.notice("The board stopped the move at a limit (status 3)", "warn")
                    self._target = None   # short of it, by the board's limit
                self._end_motion()

    def _add_sample(self) -> None:
        r = self.readout
        self.sample_seq += 1
        row = (self.sample_seq, time.time(), r.counts, r.speed_rpm, r.status, r.milliamps, r.angle_error, r.io,
               r.cmd_rpm)
        self.samples.append(row)
        if self._recording is not None and len(self._recording) < RECORD_MAX:
            self._recording.append(row)

    def _end_motion(self) -> None:
        self.motion, self._jog, self._jog_goal = None, None, None
        self._motion_ended = time.monotonic()

    def _check_landed(self) -> bool:
        """A move has come to rest: further than OFF_TARGET_DEG of the joint from its target, the board's F4 / F5
        coordinate has drifted from what 0x31 reads (seen on the shoulder's V1.0.6 board: 8.37 deg, after jogs and
        STOPs), so every target - the limits' too - lands that far off. Moves wait for Set zero (0x92 puts both back
        on one count) or homing. A landing off its target is not judged until the encoder has held still for REST_S
        or the move ended LAND_WAIT_S ago (a shaft still springing back: the module's notes): False then, and the
        target stays for a later look. Under the lock."""
        target, counts = self._target, self.readout.counts
        read_at = self.readout.updated.get("counts", 0)
        if target is None or counts is None or read_at <= self._motion_ended:
            self._target = None
            return True   # no reading since it came to rest: no measure of where it landed
        off = self.sign * (counts - target) / self.joint().counts_per_deg
        if (abs(off) > OFF_TARGET_DEG and read_at - self._still_since < REST_S
                and time.monotonic() - self._motion_ended < LAND_WAIT_S):
            return False
        self._target = None
        if abs(off) > OFF_TARGET_DEG:
            self.off_target = off
            self.notice(f"A move came to rest {off:+.2f} deg (of the joint) from its target: the board's target "
                        "coordinate has drifted from what it reads, so every move would land that far off. Moves "
                        "wait for Set zero (it does not move the motor) or homing", "warn")
        return True

    def _await_landing(self) -> None:
        """The last move has ended: judge where it came to rest (_check_landed) before what comes next, reading the
        encoder now - a poll from before it arrived would be short of it - and again while a landing off its target
        settles (at most LAND_WAIT_S after the move ended). Not under the lock."""
        while True:
            with self._lock:
                if self._target is None or self.motion is not None:
                    return
            self.fresh_counts()
            with self._lock:
                if self._target is None or self.motion is not None or self._check_landed():
                    return
            time.sleep(LAND_POLL_S)

    def _stuck_at_rest(self, since: float) -> bool:
        """The board still reads a motion status (2-4) at 0 RPM, but its encoder has held still for REST_S, all of it
        after `since`: the move has come to rest and the board will not say so (a drifted coordinate: the module's
        notes). A stalled board is not this. Under the lock."""
        r = self.readout
        return (r.status in (2, 3, 4) and r.speed_rpm == 0 and not r.stalled
                and not any(self._stale(k, 0.5) for k in ("status", "speed_rpm", "counts"))
                and time.monotonic() - max(self._still_since, since) >= REST_S)

    def _settle_stuck(self) -> None:
        """Under the lock: a move at rest whose board still reads it moving (_stuck_at_rest). A ramped F5 stop puts
        the board's status back to stopped (seen: 01, 02, then status 1) and the move ends; its target is kept, so the
        landing check judges where it came to rest."""
        self._stop_shaper()
        self.worker.purge(self.can_id, MOTION_CODES)
        self.worker.send(self.can_id, move_to_axis_request(0, 0, self._last_acc), priority=True)
        self._end_motion()
        self._expect_stopped(self._last_acc, 0)
        self.worker.note(f"{self.joint_config.name}: at rest, though its board still reads it moving: stop sent")

    def check_landing(self) -> float | None:
        """A test's move has ended: judge where it came to rest (_await_landing). Returns off_target: None when it
        landed on its target."""
        self._await_landing()
        with self._lock:
            return self.off_target

    def _back_on_target(self) -> None:
        """Set zero or homing put the board's coordinate and its reading back on one count. Under the lock."""
        self.off_target, self._target = None, None

    def _moving(self) -> bool:
        return self.readout.status in (2, 3, 4, 5, 6) and not self._stale("status", 0.5)

    def _tick(self, now: float) -> None:
        with self._lock:
            if self._jog is not None and now - self._jog_keepalive > JOG_KEEPALIVE_S:
                self._jog = None
                self._soft_stop_frames()   # the page lost: the board's own ramp, not an eased stop
            if self._stop_check is not None and now >= self._stop_check:
                if self.readout.status == 3 and not self._stale("status", 0.5) and now - self._stop_sent < 20.0:
                    self._stop_check = now + STOP_CHECK_S   # still slowing down: a longer ramp than reckoned (the
                    #                                         longest, 1000 RPM at acc 1, takes 12.75 s)
                else:
                    self._stop_check = None
                    if self._moving() and self._shaper is None and self._jog is None:
                        self._halt_frames("the board ran on after a ramped stop (the module's notes)")
            busy = self.motion is not None or self._moving() or (self.routine is not None and self.routine.active)
            if busy and now - self._last_page > PAGE_TIMEOUT_S and now - self._last_page_halt > 0.5:
                self._last_page_halt = now
                self._halt_frames(f"the page has been silent for {PAGE_TIMEOUT_S:g} s")
            if self.motion == "run" and not self._window_stop and self.readout.counts is not None:
                lo, hi = self._bounds()
                if (lo is not None and self.readout.counts < lo) or (hi is not None and self.readout.counts > hi):
                    self._window_stop = True   # once: the run's stop is on its way
                    self._soft_stop_frames()
                    self.notice("The speed run reached a limit: stopped", "warn")
            if (self.motion in ("move", "jog", "run") and now - self._motion_since > 0.3 and self.readout.status == 1
                    and self.readout.updated.get("status", 0) > self._motion_since + 0.2 and self._jog is None):
                self._end_motion()   # stopped by status (when no second reply came)
            if self.motion == "move" and self._jog is None and self._stuck_at_rest(self._motion_since):
                self._settle_stuck()   # at rest, though the board reads it moving: its target stays to be judged
            if (self._target is not None and self.motion is None and self.readout.status == 1
                    and not self._stale("status", 0.3)
                    and self.readout.updated.get("counts", 0) > self._motion_ended + 0.05):
                self._check_landed()   # the move is at rest: did it land on its target?
            last = self.worker.last_reply.get(self.can_id)
            online = last is not None and now - last < OFFLINE_S
            if online and self.readout.version is None and now - self._version_asked > 2.0:
                self._version_asked = now
                self.worker.send(self.can_id, bytes([Cmd.READ_VERSION]))
            if online and not self._online:   # first seen, or back from a silence: read its settings once it settles,
                self._came_on_at, self._board_asked = now, 0.0   # whenever the last read before was
            if online and self.board_now is None and now - self._board_asked > 5.0 and not self._settle_left(now):
                self._board_asked = now   # blocking reads: off the bus thread
                threading.Thread(target=self._read_board, name="dashboard-board-settings", daemon=True).start()
            if self._online and not online:
                self._offline_since = last
                self.notice(f"Board {self.can_id} stopped answering", "warn")
            elif not self._online and online and self._offline_since is not None:
                if self.zero_deg is not None:
                    self.zero_deg, self.reference = None, "not set"
                    self.notice("The board was silent and came back: if it lost power its encoder's zero moved, so "
                                "the reference is cleared - home it or set it again", "warn")
                self._clear_user_limits("the board was silent and came back (its encoder's zero may have moved)")
                self.board_now = None    # read again: it may have restarted with other settings
                self.switch.forget_counts()
                self.switch.in1 = None   # its first read after the silence is no change seen
                self._back_on_target()   # Set zero comes again (_zero_pending)
                self._zero_epoch += 1    # it may have lost power: its zero may have moved
                self._offline_since = None
                self._zero_pending = True
            self._online = online
            if (self._zero_pending and online and not self._zeroing and self.motion is None
                    and not (self.routine is not None and self.routine.active)
                    and self.readout.status == 1 and not self._stale("status", 0.5)):
                if self._first_on and (self.readout.counts is None or self._stale("counts", 0.5)):
                    pass   # its first come-on waits for a reading: it may keep a recorded homing
                elif not (self._first_on and self._keep_homing()):
                    self._first_on = False
                    self._zero_pending, self._zeroing = False, True
                    threading.Thread(target=self._auto_zero, name="dashboard-auto-zero", daemon=True).start()   # blocks

    # --- stopping ---------------------------------------------------------------------------------------------------

    def _soft_stop_frames(self) -> None:
        """A ramped stop for what is running, queued ahead of everything (any thread, never blocks); queued moves
        and a shaped move's further speeds are dropped first."""
        rpm = max(abs(self.readout.speed_rpm or 0), abs(self.readout.cmd_rpm or 0))   # before _stop_shaper clears it
        self._stop_shaper()
        self._target = None   # stopped short of it, on purpose
        self.worker.purge(self.can_id, MOTION_CODES)
        acc = self._last_acc
        if self.motion == "run":
            self.worker.send(self.can_id, speed_request(0, 0, acc), priority=True)
        elif self.motion in ("home", "calibrate"):
            self.worker.send(self.can_id, emergency_stop_request(self.priority_estop), priority=True)
            acc = 0
        else:
            self.worker.send(self.can_id, move_to_axis_request(0, 0, acc), priority=True)
        self._motion_since = time.monotonic()
        self._expect_stopped(acc, rpm)

    def _expect_stopped(self, acc: int, rpm: float) -> None:
        """Under the lock: a stop just went out at `acc` from `rpm` (real RPM). The tick checks that it took: still
        running STOP_CHECK_S after the ramp (9.1: one speed value per (256 - acc) x 50 us), the board gets STOP's
        frames - the arm's V1.0.6 boards sometimes answer a ramped stop and run on (the module's notes)."""
        ramp = 0.0 if acc == 0 else abs(rpm) / self.speed_factor * (256 - acc) * 50e-6
        self._stop_sent = time.monotonic()
        self._stop_check = self._stop_sent + ramp + STOP_CHECK_S

    def _halt_frames(self, reason: str) -> None:
        """STOP: F7 first, then the immediate F5 stop (and F6's after a run) - all ahead of everything queued."""
        if self.routine is not None and self.routine.active:
            self.routine.cancel.set()
        run = self.motion == "run"
        self._end_motion()
        self._stop_shaper()
        self._stop_check = None
        self._target = None   # stopped short of it, on purpose
        self.worker.purge(self.can_id, MOTION_CODES)   # no move queued before the stop goes out after it
        if run:
            self.worker.send(self.can_id, speed_request(0, 0, 0), priority=True)
        self.worker.send(self.can_id, move_to_axis_request(0, 0, 0), priority=True)
        self.worker.send(self.can_id, emergency_stop_request(self.priority_estop), priority=True)
        self.notice(f"STOP: {reason}", "warn")

    def halt(self, reason: str = "STOP pressed") -> bool | None:
        """Stop everything now; True when the board confirmed F7, None when it did not answer."""
        seq = self.worker.event_seq
        with self._lock:
            self._halt_frames(reason)
        reply = self.worker.wait_event(seq, lambda r: r.can_id == self.can_id and r.code == Cmd.EMERGENCY_STOP, 0.5)
        return None if reply is None else reply.status == 1

    def stop(self) -> None:
        """A ramped stop of the running motion (the Stop button beside the motion controls)."""
        with self._lock:
            if self.routine is not None and self.routine.active:
                self.routine.cancel.set()
            self._jog = None
            self._soft_stop_frames()

    # --- commands ---------------------------------------------------------------------------------------------------

    def _status_command(self, data: bytes, what: str, ok: tuple[int, ...] = (1,), timeout: float = REPLY_S) -> Reply:
        reply = self.worker.request(self.can_id, data, timeout=timeout)
        if reply is None:
            raise Refused(f"{what}: no reply from board {self.can_id} - is it powered, on this id, on the bus?")
        if reply.status not in ok:
            raise Refused(f"{what}: the board answered status {reply.status}")
        return reply

    def enable(self, on: bool) -> None:
        if not on:
            with self._lock:
                if self.routine is not None and self.routine.active:
                    self.routine.cancel.set()
                self._end_motion()
                self._stop_shaper()
        self._status_command(bytes([Cmd.ENABLE, int(on)]), "enable" if on else "disable")

    def _start_motion(self, kind: str, data: bytes, acc: int, *, routine: bool = False,
                      target: int | None = None) -> int:
        """Send a motion frame; returns the event seq from before it (to wait for its end). Raises Refused. `target`:
        a move's position in counts, checked when it comes to rest (_check_landed)."""
        self._await_landing()   # the last move, at rest (a test's next leg comes before the tick's check)
        with self._lock:
            self._require_zeroed()
            if not routine:
                if self.routine is not None and self.routine.active:
                    raise Refused(f"a test is running ({self.routine.title}): cancel it first")
                if self.motion in ("home", "calibrate"):
                    raise Refused(f"the board is {'homing' if self.motion == 'home' else 'calibrating'}: wait or STOP")
            self.motion, self._motion_since, self._last_acc = kind, time.monotonic(), acc
            self._target = target
            self._window_stop = False
            self._stop_check = None   # a new motion: a stop before it is no longer the board's last word
        seq = self.worker.event_seq
        reply = self.worker.request(self.can_id, data, timeout=REPLY_S)
        if reply is None or reply.status not in (1, 2):
            with self._lock:
                self._target = None
                self._end_motion()
            if reply is None:
                raise Refused(f"no reply to the move from board {self.can_id}")
            raise Refused(f"the board refused the move (status {reply.status}): is the motor enabled and the work "
                          f"mode a bus mode (SR_vFOC)?")
        if reply.status == 2:
            with self._lock:
                self._end_motion()
        return seq

    def move_plain(self, value: float, speed: float, acc: int) -> int:
        """A test's move to `value` straight to the board at `speed` on its own ramp (`acc`), whatever the joint's
        smoothing: a steady speed through a measurement. Sent while a move runs, it changes that move's target and
        speed (F5, V1.0.5+). Checked as every move; returns the event seq from before it."""
        counts, rpm = self.check(value, speed, acc)
        with self._lock:
            self._stop_shaper()
        return self._start_motion("move", move_to_axis_request(counts, rpm, acc), acc, routine=True, target=counts)

    def move_to(self, value: float, speed: float, acc: int, *, routine: bool = False) -> int:
        """A move to `value` (the mode's unit): straight to the board (its own ramp, `acc`), or shaped (the S-curve
        profile: a slow first F5, then the Shaper's updates up to `speed`)."""
        counts, rpm = self.check(value, speed, acc)
        with self._lock:
            self._stop_shaper()
            shaped, start = self.profile.kind == "scurve", self.readout.counts
        if not shaped or start is None:
            return self._start_motion("move", move_to_axis_request(counts, rpm, acc), acc, routine=routine,
                                      target=counts)
        follow = self.profile.follow_acc
        seq = self._start_motion("move", move_to_axis_request(counts, max(1, round(0.03 * rpm)), follow), follow,
                                 routine=routine, target=counts)
        self._start_shaper(start, rpm, target=counts)
        return seq

    def move_by(self, delta: float, speed: float, acc: int) -> int:
        now = self.value_now()
        if now is None or self._stale("counts", 0.5):
            raise Refused("no position to step from: is the board answering?")
        return self.move_to(now + delta, speed, acc)

    def move_counts_relative(self, delta_counts: int, speed: float, acc: int, *, routine: bool = False) -> int:
        """A relative move by encoder counts - the direction check's, which works before the reference is set."""
        rpm = self.speed_to_rpm(speed)
        return self._start_motion("move", move_relative_axis_request(delta_counts, rpm, acc), acc, routine=routine)

    def _jog_target(self, here: int, direction: int, rpm: int, acc: int) -> int | None:
        """A jog's F5 target in counts: JOG_LEAD_S of travel ahead (and at least twice the braking distance, so it
        does not slow for it), never past a limit or the end of RANGE_NOTE; None when already at either that way
        (_jog_end says which)."""
        cdir = direction * self._value_dir()
        f = self.speed_factor   # `rpm` is the board's speed value; its ramp steps by one value too (9.1)
        v = rpm * f * COUNTS_PER_RPM_S
        brake = 0.0 if acc == 0 else v * v / (2 * COUNTS_PER_RPM_S * f / ((256 - acc) * 50e-6))
        target = here + cdir * max(v * JOG_LEAD_S, 2 * brake, RANGE_END_COUNTS)
        lo, hi = self._bounds()
        if cdir > 0 and hi is not None:
            target = min(target, hi)
        if cdir < 0 and lo is not None:
            target = max(target, lo)
        if self._at_range_end(here, cdir):
            return None
        target = max(-INT24_MAX, min(INT24_MAX, round(target)))
        return None if (target - here) * cdir <= 0 else target

    @staticmethod
    def _at_range_end(here: int, cdir: int) -> bool:
        """`here` is at the end of RANGE_NOTE (within RANGE_END_COUNTS, or past it) going `cdir` (+1 / -1 counts)."""
        return (cdir * INT24_MAX - here) * cdir < RANGE_END_COUNTS

    def _jog_end(self, here: int, direction: int) -> str:
        """Why a jog `direction` from `here` has nowhere to go: your limit, or the end of RANGE_NOTE."""
        cdir = direction * self._value_dir()
        lo, hi = self._bounds()
        bound = hi if cdir > 0 else lo
        if bound is not None and (here - bound) * cdir >= 0 and abs(bound) <= INT24_MAX:
            side = "max" if direction > 0 else "min"
            return f"at the {side} limit ({self._limit_hint(side)})"
        return (f"at the end of {RANGE_NOTE}: Set zero here to go on (the motor does not move)"
                + (", or Run for nonstop turning" if self.mode == "bench" else ""))

    def jog(self, direction: int, speed: float, acc: int) -> str:
        """Start a jog (+1 / -1 in the mode's unit), or keep the running one alive - the page repeats this every
        0.1 s, and each keep-alive moves the target on once a quarter of its lead is used (or the speed changed)."""
        if direction not in (1, -1):
            raise Refused("jog direction is +1 or -1")
        if not 0 <= acc <= MAX_ACC:
            raise Refused(f"acc {acc} outside 0..{MAX_ACC}")
        rpm = self.speed_to_rpm(speed)
        now_t = time.monotonic()
        with self._lock:
            here = self.readout.counts
            if here is None or self._stale("counts", 0.5):
                raise Refused("no fresh encoder reading: is the board answering?")
            shaper = self._shaper if self._shaper is not None and self._shaper.jog_dir is not None else None
            if shaper is not None and shaper.jog_dir == direction * self._value_dir():
                if self._at_range_end(here, shaper.jog_dir):   # its target stops there: the page stops the jog
                    self._jog = None
                    shaper.release()
                    raise Refused(self._jog_end(here, direction))
                self._jog, self._jog_keepalive = direction, now_t   # a shaped jog: kept alive, sped up or resumed
                shaper.vmax = rpm * self.speed_factor
                shaper.resume()
                return "jogging"
            if self.profile.kind == "scurve":
                follow = self.profile.follow_acc
                target = self._jog_target(here, direction, rpm, follow)
                if target is None:
                    raise Refused(self._jog_end(here, direction))
                self._stop_shaper()
                self._jog, self._jog_keepalive, self._jog_goal, self._jog_rpm = direction, now_t, target, rpm
                shaped = True
            else:
                shaped = False
        if shaped:
            self._start_motion("jog", move_to_axis_request(target, max(1, round(0.03 * rpm)), follow), follow)
            with self._lock:
                self._jog = direction   # _start_motion's reply path may have cleared it
            self._start_shaper(here, rpm, jog_dir=direction * self._value_dir())
            return "jog started"
        with self._lock:
            if self._jog == direction:
                self._jog_keepalive = now_t
                new, goal = self._jog_target(here, direction, rpm, acc), self._jog_goal
                if new is None or goal is None or (rpm == self._jog_rpm and abs(new - goal) * 4 < abs(new - here)):
                    return "jogging"
                self._jog_goal, self._jog_rpm, self._last_acc = new, rpm, acc
                retarget = move_to_axis_request(new, rpm, acc)
            else:
                target = self._jog_target(here, direction, rpm, acc)
                if target is None:
                    raise Refused(self._jog_end(here, direction))
                self._jog, self._jog_keepalive, self._jog_goal, self._jog_rpm = direction, now_t, target, rpm
                retarget = None
        if retarget is not None:
            self.worker.send(self.can_id, retarget)   # 11.4 note 2: F5 takes a new target while it runs
            return "jogging"
        self._start_motion("jog", move_to_axis_request(target, rpm, acc), acc)
        return "jog started"

    def jog_release(self) -> None:
        with self._lock:
            if self._jog is not None:
                self._jog = None
                if self._shaper is not None and self._shaper.jog_dir is not None:
                    self._shaper.release()   # eases down along the curve, then stops
                else:
                    self._soft_stop_frames()

    def run(self, cw: bool, rpm: float, acc: int) -> None:
        """Bench mode only: a constant-speed run (F6), stopped by a limit, the page's silence or a stop."""
        with self._lock:
            if self.mode != "bench":
                raise Refused("a constant-speed run is bench mode's only: a joint's moves stay position moves, so "
                              "a lost page or a crashed dashboard leaves at most a jog's lead of travel")
            counts = self.readout.counts
            if counts is None:
                raise Refused("no position reading yet")
            lo, hi = self._bounds()
            if (lo is not None and counts < lo) or (hi is not None and counts > hi):
                raise Refused("the motor is outside the limits")
            whole = self.speed_to_rpm(rpm)
            if not 0 <= acc <= MAX_ACC:
                raise Refused(f"acc {acc} outside 0..{MAX_ACC}")
        self._start_motion("run", speed_request(int(cw), whole, acc), acc)

    def set_zero(self, *, routine: bool = False) -> None:
        """0x92: the current position becomes the encoder's zero; the reference and your limits follow it. `routine`:
        a test's own (centre homing starts with it), sent while that test runs."""
        with self._lock:
            self._require_idle("setting the zero", routine=routine)
            shift = self.readout.counts
            if shift is None or self._stale("counts", 0.5):
                raise Refused("no fresh encoder reading: is the board answering?")
            deg = self.to_value(shift) if self.mode == "joint" and self.zero_deg is not None else None
        self._status_command(bytes([Cmd.SET_ZERO]), "set zero")
        with self._lock:
            homed = self._homed_count()
            self._zero_pending = self._zero_failed = False
            self._zero_epoch += 1
            if homed is not None:   # the switch's count follows the zero, as the reference does
                self._home_mark = (homed - shift, self._zero_epoch)
            self.readout.counts = 0
            lim = self.limits
            self.limits = replace(lim, count_lo=None if lim.count_lo is None else lim.count_lo - shift,
                                  count_hi=None if lim.count_hi is None else lim.count_hi - shift)
            self.switch.shift(shift)
            self._back_on_target()
            if deg is not None:
                self.zero_deg = deg
                self.reference = f"kept through set zero: the encoder's zero is {deg:g} deg"

    def _require_zeroed(self) -> None:
        """No move to a board that just came on until its zero is set (the module's notes). Under the lock."""
        if self._zero_pending or self._zeroing:
            raise Refused(f"{self.joint_config.name} just came on and its zero is not set yet: wait a moment, or "
                          "press Set zero")
        if self._zero_failed:
            raise Refused(f"{self.joint_config.name} came on and its zero could not be set: press Set zero")
        if self.off_target is not None:
            raise Refused(f"{self.joint_config.name}'s last move came to rest {self.off_target:+.2f} deg from its "
                          "target - its target coordinate has drifted: press Set zero (it does not move the motor)")

    def _auto_zero(self) -> None:
        """Set zero for a board that just came on (the tick starts it, off the bus thread: it waits for the replies).
        One just powered may go quiet and answer late (the module's notes), so 0x92 is tried for up to ZERO_WINDOW_S,
        ZERO_RETRY_S apart and only while the encoder answers, and a late reply to an earlier try counts."""
        start = time.monotonic()
        tries, error = 0, None
        try:
            while time.monotonic() - start < ZERO_WINDOW_S:
                if self._zero_replied > start:   # an earlier try answered after its wait
                    with self._lock:
                        self._zero_set_late()
                    self.notice("Zero set: the board just came on (it answered late)")
                    return
                if self._stale("counts", 0.2):   # not answering (yet): waiting is not a try
                    time.sleep(0.05)
                    continue
                tries += 1
                try:
                    self.set_zero()
                except Refused as e:
                    error = e
                    time.sleep(ZERO_RETRY_S)
                    continue
                self.notice("Zero set: the board just came on" + (f" (try {tries})" if tries > 1 else ""))
                return
            with self._lock:
                self._zero_failed = True
            self.notice(f"The board just came on and its zero could not be set in {ZERO_WINDOW_S:g} s ({tries} "
                        f"tries{'' if error is None else f', last: {error}'}): moves wait until you press Set zero",
                        "warn")
        finally:
            with self._lock:
                self._zeroing = False

    def _zero_set_late(self) -> None:
        """A 0x92 status 1 after its wait ran out: the board's zero is set, without set_zero's bookkeeping (a
        reference or limits counted from the old zero would be off: cleared). Under the lock."""
        self._zero_pending = self._zero_failed = False
        self._zero_epoch += 1
        if self.zero_deg is not None:
            self.zero_deg, self.reference = None, "not set"
            self.notice("The reference is cleared: a late Set zero moved the encoder's zero - set it again", "warn")
        self._clear_user_limits("a late Set zero moved the encoder's zero")
        self.switch.forget_counts()
        self._back_on_target()

    def release_stall(self) -> None:
        self._status_command(bytes([Cmd.RELEASE_STALL]), "release stall")

    def write_setting(self, code: int, value: int | None = None) -> str:
        if code in ACTIONS:
            with self._lock:
                self._require_idle(ACTIONS[code])
            reply = self.worker.request(self.can_id, bytes([code]), timeout=0.5)
            if code == 0x3F:
                with self._lock:
                    self.microsteps = None   # back to the factory's 16, read again
                    self.board_now = None
                self.notice("Factory defaults restored: the board's CAN id is 1 again and its work mode CR_vFOC "
                            "(a pulse mode) - set SR_vFOC and the id again", "warn")
            if reply is None:
                return f"{ACTIONS[code]} sent (no reply - the board may be restarting)"
            return f"{ACTIONS[code]}: status {reply.status}"
        if code not in SETTINGS:
            raise Refused(f"0x{code:02X} is not a setting the dashboard writes")
        name, size, lo, hi = SETTINGS[code]
        if value is None or not lo <= value <= hi:
            raise Refused(f"{name}: {value} outside {lo}..{hi}")
        with self._lock:
            self._require_idle(f"setting the {name}")
        if code == 0x8B:
            return self._set_can_id(value)
        data = bytes([code]) + value.to_bytes(size, "big")
        self._status_command(data, f"set {name}", ok=(1, 2) if code == 0x83 else (1,), timeout=0.5)
        with self._lock:
            field_name = next((k for k, c in BOARD_CODES.items() if c == code), None)
            if field_name is not None and self.board_now is not None:
                self.board_now = {**self.board_now, field_name: value}
        if code == 0x84:
            with self._lock:
                self.microsteps = value
            if value not in (16, 32, 64):
                self.notice(f"{value} microsteps: the board's speed unit is {self.speed_factor:g} RPM now; the "
                            "dashboard scales every speed to match (the ramp, acc, is that much gentler too)")
        return f"{name} set to {value}"

    def _set_can_id(self, new: int) -> str:
        """0x8B (5.2.11), then follow the board to `new`. Once the board takes it, it answers on `new` only - the arm's
        elbow board sent no 0x8B reply on its old id, and whether one comes on the new id is not known - so a reply on
        either id is taken (a status 0 refuses), and the board answering 0x40 on `new`, where nothing did before,
        confirms the change."""
        old = self.can_id
        if new == old:
            return f"the CAN id is {new} already"
        if self.worker.request(new, bytes([Cmd.READ_VERSION]), timeout=0.4) is not None:
            raise Refused(f"a board answers on CAN id {new} already: two boards on one id answer as one - pick a free id")
        self.worker.remove_poll(old)   # its reads go unanswered once the board moves
        self.new_can_id = new          # the Rig's watch must not add the board on `new` as another motor meanwhile
        try:
            try:
                seq = self.worker.event_seq
                self.worker.send(old, bytes([0x8B]) + new.to_bytes(2, "big"))
                reply = self.worker.wait_event(seq, lambda r: r.code == 0x8B and r.can_id in (old, new), timeout=0.5)
                if reply is not None and reply.status != 1:
                    raise Refused(f"set CAN id: the board answered status {reply.status}")
                if self.worker.request(new, bytes([Cmd.READ_VERSION]), timeout=0.4) is None:
                    raise Refused(f"set CAN id: nothing answers on {new}"
                                  + ("" if reply else f", and board {old} sent no reply - is it powered, on the bus?"))
            except Refused:
                self._apply_poll()   # still on the old id
                raise
            with self._lock:
                self.can_id = new
                self.worker.driver(new)
                self._apply_poll()
        finally:
            self.new_can_id = None
        self.notice(f"The board's CAN id is {new} now; the dashboard follows it. config.JOINTS has "
                    f"{self.joint_config.name} at {self.joint_config.can_id}")
        return f"CAN id set to {new}" + ("" if reply else f" (no reply to 8B; the board answers on {new})")

    def read_settings(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for code in READABLE:
            reply = self.worker.request(self.can_id, bytes([Cmd.READ_PARAM, code]), code=code, timeout=0.2)
            if reply is None:
                out[f"{code:02X}"] = None
                continue
            raw = bytes(reply.data[1:])
            value = None if raw == b"\xff\xff" or not raw else int.from_bytes(raw, "big")
            out[f"{code:02X}"] = {"raw": raw.hex(" "), "value": value}
        board = {name: out[f"{code:02X}"] for name, code in BOARD_CODES.items()}
        # every one answered: the board's own, now - unless it came on just before (the module's notes)
        if all(v is not None for v in board.values()) and not self._settle_left():
            with self._lock:
                self.board_now = {name: v["value"] for name, v in board.items()}
        return out

    def raw(self, text: str) -> dict[str, Any]:
        try:
            data = bytes.fromhex(text.replace(",", " "))
        except ValueError as e:
            raise Refused(f"not hex bytes: {text!r}") from e
        if not 1 <= len(data) <= 7:
            raise Refused("1-7 bytes: the code and its data, without the CAN id or the check byte")
        if data[0] in RAW_REFUSED:
            raise Refused(f"0x{data[0]:02X} ({RAW_REFUSED[data[0]]}) moves the motor past the dashboard's checks: "
                          "use the motion panel or a test")
        if data[0] == Cmd.RESTORE_DEFAULTS:   # folded away on the page on purpose: no one-word way round that
            raise Refused("0x3F (factory reset) sets every setting on the board back to the factory's, its CAN id "
                          "too: use Factory reset under Danger on the Advanced tab")
        reply = self.worker.request(self.can_id, data, timeout=0.4)
        return {"sent": data.hex(" "), "reply": None if reply is None else reply.data.hex(" ")}

    def scan(self, first: int, last: int) -> list[dict[str, Any]]:
        """0x40 to every id in first..last; the ones that answer. Boards on one id answer as one."""
        if not 1 <= first <= last <= 0x7FF or last - first > 255:
            raise Refused("scan 1..2047, at most 256 ids at a time")
        futures = {i: self.worker.submit(i, bytes([Cmd.READ_VERSION]), timeout=0.4) for i in range(first, last + 1)}
        found = []
        for i, future in futures.items():
            reply = future.result(3.0)
            if reply is None:
                continue
            v = decode_version(reply)
            found.append({"can_id": i, "board": None if v is None else HARDWARE_NAMES.get(v.hardware, str(v.hardware)),
                          "firmware": None if v is None else v.firmware_text,
                          "calibrated": None if v is None else v.calibrated})
        return found

    # --- recording --------------------------------------------------------------------------------------------------

    def set_recording(self, on: bool) -> None:
        with self._lock:
            if on and self._recording is None:
                self._recording = []
            elif not on and self._recording is not None:
                self._last_recording, self._recording = self._recording, None

    def recording_csv(self) -> str:
        with self._lock:
            rows = list(self._recording if self._recording is not None else self._last_recording)
            return self.samples_csv(rows)

    def samples_csv(self, rows: list[tuple]) -> str:
        """Samples as CSV: time, counts, the position in the mode's unit, speed, status, current, error, IN_1."""
        buf = io.StringIO()
        out = csv.writer(buf)
        unit = "joint_deg" if self.mode == "joint" else "motor_deg"
        out.writerow(["time_s", "counts", unit, "speed_rpm", "status", "milliamps", "angle_error_motor_deg", "in1",
                      "commanded_rpm"])
        t0 = rows[0][1] if rows else 0.0
        for _, t, counts, rpm, status, ma, err, io_bits, cmd in rows:
            value = None if counts is None else self.to_value(counts)
            out.writerow([f"{t - t0:.4f}", counts, "" if value is None else f"{value:.4f}", rpm,
                          STATUS_NAMES.get(status, status) if status is not None else "", ma,
                          "" if err is None else f"{err * 360 / 51200:.4f}",
                          "" if io_bits is None else io_bits & 1, "" if cmd is None else f"{cmd:.2f}"])
        return buf.getvalue()

    def samples_since(self, seq: int) -> list[tuple]:
        with self._lock:
            return [s for s in self.samples if s[0] > seq]

    @contextmanager
    def poll_profile(self, fast: tuple[int, ...], slow: tuple[int, ...], fast_s: float) -> Generator[None]:
        """Poll other reads, or faster, for a while (a test that needs them)."""
        with self._lock:
            before, self._poll_profile = self._poll_profile, (fast, slow, fast_s)
            self._apply_poll()
        try:
            yield
        finally:
            with self._lock:
                self._poll_profile = before
                self._apply_poll()

    # --- the page's view --------------------------------------------------------------------------------------------

    def state(self, samples_after: int = 0, log_after: int = 0, notices_after: int = 0) -> dict[str, Any]:
        with self._lock:
            r = self.readout
            now = time.monotonic()
            cfg = self.joint_config
            joint = self.joint()
            fresh = {k: now - t < 1.0 for k, t in r.updated.items()}
            routine = None if self.routine is None else self.routine.snapshot()
            samples = [s for s in self.samples if s[0] > samples_after]
            if samples_after == 0:
                samples = samples[-3000:]
            return {
                "label": self.label,
                "online": self._online,
                "bus_error": self.worker.bus_error,
                "mode": self.mode,
                "joint": cfg.name,
                "joints": [{"name": c.name, "can_id": c.can_id, "gear_ratio": c.gear_ratio, "sign": c.sign,
                            "home_deg": self.arm.joint(c.name).home(),
                            "urdf_offset_deg": self.arm.joint(c.name).urdf_offset(),
                            "urdf_direction": self.arm.joint(c.name).urdf_dir()} for c in config.JOINTS],
                "can_id": self.can_id,
                "config_can_id": cfg.can_id,
                "gear_ratio": cfg.gear_ratio,
                "sign": self.sign,
                "config_sign": cfg.sign,
                "home_deg": self.home_angle(),   # the saved home angle, else 0
                "reference": self.reference,
                "zero_deg": self.zero_deg,
                "counts_per_joint_deg": joint.counts_per_deg,
                "counts_per_unit": self.counts_per_unit(),
                "joint_speed_ceiling": self.joint_speed_ceiling(),
                "bench_rpm_ceiling": BENCH_RPM_CEILING,
                "limits": {**self.limit_view(), "joint_speed": self.limits.joint_speed,
                           "bench_rpm": self.limits.bench_rpm},
                "arm_settings": {
                    "saved": self.saved_view(), "trial": self.trial(), "unsaved": self.unsaved(),
                    "board_now": self.board_now, "board_diff": self.board_diff(),
                    "smoothing_problem": self.smoothing_problem,
                    "file": None if self.arm.path is None else str(self.arm.path),
                    "uncommitted": self.arm.uncommitted(),
                },
                "profile": asdict(self.profile),
                "curves": list(CURVES),
                "shaping": self._shaper is not None,
                "poll_ms": round(self._fast_s * 1000),
                "pid_defaults": PID_DEFAULTS,
                "microsteps": self.microsteps,
                "speed_factor": self.speed_factor,
                "window": self.window(),
                "speed_cap": self.speed_cap(),
                "speed": self.move_speed(),
                "motion": self.motion,
                "jog": self._jog,
                "priority_estop": self.priority_estop,
                "readout": {
                    "counts": r.counts, "value": None if r.counts is None else self.to_value(r.counts),
                    "speed_rpm": r.speed_rpm, "status": r.status,
                    "status_name": None if r.status is None else STATUS_NAMES.get(r.status, f"unknown ({r.status})"),
                    "enabled": r.enabled, "stalled": r.stalled, "io": r.io,
                    "millivolts": r.millivolts, "milliamps": r.milliamps,
                    "angle_error_deg": None if r.angle_error is None else r.angle_error * 360 / 51200,
                    "home_status": r.home_status, "version": r.version, "fresh": fresh,
                },
                "skipped_reads": [f"0x{c:02X}" for c in self.worker.skipped_reads(self.can_id)],
                "counts_bus": dict(self.worker.counts),
                "sample_fields": ("seq", *SAMPLE_FIELDS),
                "samples": samples,
                "log": [asdict(e) for e in self.worker.log_since(log_after)][-500:],
                "notices": self._notices.since(notices_after),
                "recording": None if self._recording is None else len(self._recording),
                "routine": routine,
                "findings": list(self.findings),
                "log_polls": self.worker.log_polls,
                "settings": {f"{k:02X}": {"name": v[0], "lo": v[2], "hi": v[3]} for k, v in SETTINGS.items()},
                "work_modes": WORK_MODES,
            }

    # --- for the routines ---------------------------------------------------------------------------------------------

    def wait_motion_end(self, after_seq: int, timeout: float, cancel: threading.Event) -> int | None:
        """Wait until the motion started after event `after_seq` ends: its second reply (2 complete, 3 at a limit)
        or the board polling stopped. Returns that status (1 for a stop seen by polling), None on timeout or cancel."""
        start = time.monotonic()
        deadline = start + timeout
        moving = (Cmd.MOVE_TO_AXIS, Cmd.MOVE_RELATIVE_AXIS, Cmd.SPEED)
        with self._lock:
            shaper = self._shaper
        if shaper is not None:   # a shaped move: its Shaper ends at the target, then the board's own reply
            while not shaper.done.wait(0.01):
                if cancel.is_set() or time.monotonic() > deadline:
                    return None
        while time.monotonic() < deadline and not cancel.is_set():
            for _, reply in self.worker.events_since(after_seq):
                if reply.can_id == self.can_id and reply.code in moving and reply.status in (2, 3):
                    with self._lock:
                        self._end_motion()
                    return reply.status
            with self._lock:
                t = self.readout.updated.get("status", 0)
                if self.readout.status == 1 and t > start + 0.25 and self.readout.speed_rpm == 0:
                    self._end_motion()
                    return 1
            time.sleep(0.01)
        return None

    def read_now(self, code: int) -> Reply | None:
        return self.worker.request(self.can_id, bytes([code]), timeout=REPLY_S)

    def fresh_counts(self) -> int | None:
        reply = self.read_now(Cmd.READ_ENCODER)
        return None if reply is None else decode_encoder(reply)

    def add_finding(self, text: str) -> None:
        with self._lock:
            self.findings.append(text)

    def set_motion(self, kind: str | None) -> None:
        with self._lock:
            self.motion, self._motion_since = kind, time.monotonic()

    def send_home(self, trigger: int, direction: int, rpm: int, end_limit: bool, hm_mode: int | None) -> int:
        """0x90 then 0x91; returns the event seq from before 0x91. Raises Refused."""
        data = bytes([Cmd.SET_HOME_PARAMS, trigger, direction]) + encode_uint16(rpm) + bytes([int(end_limit)])
        if hm_mode is not None:
            data += bytes([hm_mode])
        self._status_command(data, "set home parameters")
        self.set_motion("home")
        seq = self.worker.event_seq
        try:
            self._status_command(bytes([Cmd.GO_HOME]), "go home", ok=(1, 2))
        except Refused:
            self.set_motion(None)
            raise
        return seq
