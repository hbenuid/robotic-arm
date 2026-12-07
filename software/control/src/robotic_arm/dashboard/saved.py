"""What the dashboard keeps from one run to the next: the arm's saved settings, and this machine's bench preferences.

**The arm's settings** (ArmSettingsFile): robotic_arm.settings' arm_settings.json in the repo - each joint's position
limits, Speed limit, Speed, board ramp, S-curve and board settings - the values every program that drives the arm
uses. The page's Min / Max here (on a joint with a reference) write a limit at once; the rest are trial values on the
page until its Save writes them (the user's choice). The file is written in the checkout the dashboard runs from, and
`uncommitted` says when git sees it changed there. `--fake` reads it and writes nothing.

**Bench preferences** (SavedJoints): bench mode is a motor alone, not the arm, so its speed limit and Speed (RPM) stay
this machine's, in `dashboard.json` in its settings folder (`default_path`; `--fake` keeps its own), saved as the page
changes them. The bench checks each value again when it reads it back.

**The homing record** (HomingFile): robotic_arm.homing's `homing.json` in the same folder (`homing-fake.json` for
--fake) - the joints the user homed, where each switch sits on its encoder, and the encoders' last readings - kept
current as the motors home and lose their homing (Rig.sync_homing), and written with the last readings when the
dashboard closes, so the next program (another one, or the dashboard again) can tell the homing still holds.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import threading
import time
from dataclasses import replace
from pathlib import Path
from typing import Any

from robotic_arm import homing, settings
from robotic_arm.settings import ArmSettings, JointSettings

GIT_CHECK_S = 10.0   # how often `uncommitted` asks git again


def default_path(fake: bool = False) -> Path:
    """`dashboard.json` (`dashboard-fake.json` for --fake) in this machine's settings folder (homing.settings_folder:
    %APPDATA%\\robotic-arm on Windows, $XDG_CONFIG_HOME/robotic-arm or ~/.config/robotic-arm elsewhere)."""
    return homing.settings_folder() / ("dashboard-fake.json" if fake else "dashboard.json")


class HomingFile:
    """The homing record (robotic_arm.homing) as the dashboard keeps it: read once at the start, each joint's entry
    replaced as its motor homes or loses its homing (`update`, from Rig.sync_homing), written whole when it changed.
    `path` None: kept for this run only (a test's). A record that cannot be read counts as nothing homed (`problem`
    says why) and is written fresh."""

    def __init__(self, path: Path | None = None):
        self.path = path
        self.problem: str | None = None
        self._lock = threading.Lock()
        self._joints: dict[str, homing.Homed] = {}
        if path is not None:
            try:
                self._joints = homing.load(path)
            except ValueError as e:
                self.problem = str(e)
        self._written = dict(self._joints)

    def get(self, joint: str) -> homing.Homed | None:
        with self._lock:
            return self._joints.get(joint)

    def joints(self) -> dict[str, homing.Homed]:
        with self._lock:
            return dict(self._joints)

    def update(self, changes: dict[str, homing.Homed | None], *, final: bool = False) -> None:
        """Each joint of `changes` at its entry now (None: no longer homed). Written when a joint came or went or its
        homing changed, or a reading moved more than half of homing.MATCH_COUNTS - and always when `final` (the
        dashboard closing: the last readings)."""
        with self._lock:
            for name, entry in changes.items():
                if entry is None:
                    self._joints.pop(name, None)
                else:
                    self._joints[name] = entry
            if self.path is None or not ((final and (self._joints or self._written)) or self._changed()):
                return   # nothing new - or closing with nothing homed and nothing written: no file for nothing
            homing.save(self._joints, self.path)
            self._written = dict(self._joints)

    def _changed(self) -> bool:
        if self._joints.keys() != self._written.keys():
            return True
        for name, entry in self._joints.items():
            was = self._written[name]
            if (replace(entry, counts=0) != replace(was, counts=0)
                    or abs(entry.counts - was.counts) > homing.MATCH_COUNTS // 2):
                return True
        return False


def _speed(value: object) -> float | None:
    """A saved speed or speed limit: a finite number above 0, else None (skipped)."""
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value) or value <= 0:
        return None
    return float(value)


class SavedJoints:
    """Each joint's bench-mode speed limit and Speed (RPM), read from `path` at the start and written back on every
    change. A missing file is an empty one; an unreadable one too, and `problem` says what was wrong with it. A value
    of the wrong kind is skipped, and so are the joint-mode values a file from before the arm's settings holds (they
    are the arm's now: ArmSettingsFile); the next write leaves them out."""

    def __init__(self, path: Path):
        self.path = path
        self.problem: str | None = None
        self._lock = threading.Lock()
        self._limits: dict[str, float] = {}
        self._speeds: dict[str, float] = {}
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, ValueError) as e:
            self.problem = f"{path} unreadable ({e})"
            return
        if not isinstance(data, dict):
            self.problem = f"{path} holds no tables"
            return
        limits, moves = data.get("speed_limits"), data.get("move_settings")
        for joint, values in (limits if isinstance(limits, dict) else {}).items():
            if isinstance(values, dict) and (v := _speed(values.get("bench_rpm"))) is not None:
                self._limits[str(joint)] = v
        for joint, values in (moves if isinstance(moves, dict) else {}).items():
            speed = values.get("speed") if isinstance(values, dict) else None
            if isinstance(speed, dict) and (v := _speed(speed.get("bench"))) is not None:
                self._speeds[str(joint)] = v

    def bench_rpm(self, joint: str) -> float | None:
        """`joint`'s saved bench-mode speed limit, RPM; None if none."""
        with self._lock:
            return self._limits.get(joint)

    def bench_speed(self, joint: str) -> float | None:
        """`joint`'s saved bench-mode Speed, RPM; None if none."""
        with self._lock:
            return self._speeds.get(joint)

    def put_bench_rpm(self, joint: str, rpm: float) -> None:
        """Keep `joint`'s bench speed limit and write the file. Raises OSError when it cannot write."""
        with self._lock:
            self._limits[joint] = float(rpm)
            self._write()

    def put_bench_speed(self, joint: str, rpm: float) -> None:
        """Keep `joint`'s bench Speed and write the file. Raises OSError when it cannot write."""
        with self._lock:
            self._speeds[joint] = float(rpm)
            self._write()

    def _write(self) -> None:
        """The whole file, through a temporary one beside it, so a write cut short leaves the last whole file."""
        data = {"speed_limits": {j: {"bench_rpm": v} for j, v in self._limits.items()},
                "move_settings": {j: {"speed": {"bench": v}} for j, v in self._speeds.items()}}
        text = json.dumps(data, indent=2, sort_keys=True) + "\n"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_name(f"{self.path.name}.tmp")
        tmp.write_text(text, encoding="utf-8")
        os.replace(tmp, self.path)


class ArmSettingsFile:
    """The arm's saved settings as the dashboard reads and changes them: thread-safe, and each change written to
    `path` at once (None: kept for this run only - --fake's, a test's, or a Bench given none)."""

    def __init__(self, arm: ArmSettings | None = None, path: Path | None = None):
        self.path = path
        self._arm = settings.defaults() if arm is None else arm
        self._lock = threading.Lock()
        self._uncommitted: bool | None = None
        self._git_checked = 0.0
        self._git_running = False
        self._writes = 0   # a git answer started before the last write is stale: asked again

    @classmethod
    def open(cls, path: Path | None = None, *, write: bool = True) -> ArmSettingsFile:
        """The settings in `path` (default: the repo's arm_settings.json); written back on change only with `write`.
        Raises settings.SettingsError when the file is missing or broken."""
        path = settings.DEFAULT_PATH if path is None else path
        return cls(settings.load(path), path if write else None)

    def joint(self, name: str) -> JointSettings:
        with self._lock:
            return self._arm.joint(name)

    def update(self, name: str, **changes: Any) -> JointSettings:
        """Change `name`'s settings and write the file. Raises settings.SettingsError for a value the arm cannot take
        (nothing changes then), OSError when the file cannot be written - the change holds for this run then."""
        with self._lock:
            self._arm = self._arm.with_joint(name, **changes)
            joint = self._arm.joint(name)
            if self.path is not None:
                self._writes += 1
                self._git_checked = 0.0   # ask git again
                settings.save(self._arm, self.path)
            return joint

    def uncommitted(self) -> bool | None:
        """True when git sees the file changed in this checkout (saved, not committed yet), False when it does not,
        None when that is not known (not written, no git, not a checkout). Asks git at most every GIT_CHECK_S, off
        the caller's thread: the answer may be that old."""
        if self.path is None:
            return None
        with self._lock:
            if not self._git_running and time.monotonic() - self._git_checked > GIT_CHECK_S:
                self._git_running = True
                threading.Thread(target=self._ask_git, name="dashboard-git", daemon=True).start()
            return self._uncommitted

    def _ask_git(self) -> None:
        path = self.path
        assert path is not None   # uncommitted() asks only for a written file
        with self._lock:
            writes = self._writes
        try:
            out = subprocess.run(["git", "status", "--porcelain", "--", path.name], cwd=path.parent, check=False,
                                 capture_output=True, text=True, timeout=5)
            answer = None if out.returncode != 0 else bool(out.stdout.strip())
        except (OSError, subprocess.SubprocessError):
            answer = None
        with self._lock:
            self._uncommitted, self._git_running = answer, False
            self._git_checked = time.monotonic() if writes == self._writes else 0.0
