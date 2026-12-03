"""What the page set for each joint, kept on this machine from one dashboard run to the next.

The user's choice: every joint has its own speed limits (Setup), its own Speed (the Speed box, one per mode) and its own
smoothing (the board ramp and the S-curve: shaping.Profile), none carried over from one joint to another, and a restart
brings each joint's back. The file is `dashboard.json` in this machine's settings folder (`default_path`); `--fake`
keeps its own, so a simulated run never changes the arm's. Only what the bench took is written (`Bench.set_speed_limits`,
`Bench.set_move_speed`, `Bench.set_profile`), and the bench checks each value again when it reads it back: the speeds
held to the joint's limits, a smoothing value it would refuse skipped.
"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
from pathlib import Path
from typing import Any

KEYS = ("joint_speed", "bench_rpm")   # the speed limits: joint mode's deg/s, bench mode's RPM
MODES = ("joint", "bench")            # the Speed box's, one per mode: deg/s of the joint, RPM of the motor


def default_path(fake: bool = False) -> Path:
    """`dashboard.json` (`dashboard-fake.json` for --fake) in this machine's settings folder: %APPDATA%\\robotic-arm
    on Windows, $XDG_CONFIG_HOME/robotic-arm or ~/.config/robotic-arm elsewhere."""
    if sys.platform == "win32" and os.environ.get("APPDATA"):
        base = Path(os.environ["APPDATA"])
    else:
        base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return base / "robotic-arm" / ("dashboard-fake.json" if fake else "dashboard.json")


def _speed(value: object) -> float | None:
    """A saved speed or speed limit: a finite number above 0, else None (skipped)."""
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value) or value <= 0:
        return None
    return float(value)


def _scalar(value: object) -> bool:
    """A saved smoothing value the bench may take: a string or a finite number (not a bool)."""
    if isinstance(value, bool):
        return False
    return isinstance(value, str) or (isinstance(value, int | float) and math.isfinite(value))


class SavedJoints:
    """Each joint's speed limits, Speed and smoothing, read from `path` at the start and written back on every change.
    A missing file is an empty one; an unreadable one too, and `problem` says what was wrong with it. A value of the
    wrong kind is skipped."""

    def __init__(self, path: Path):
        self.path = path
        self.problem: str | None = None
        self._lock = threading.Lock()
        self._limits: dict[str, dict[str, float]] = {}
        self._moves: dict[str, dict[str, dict[str, Any]]] = {}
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
            if isinstance(values, dict):
                kept = {k: v for k in KEYS if (v := _speed(values.get(k))) is not None}
                if kept:
                    self._limits[str(joint)] = kept
        for joint, values in (moves if isinstance(moves, dict) else {}).items():
            if not isinstance(values, dict):
                continue
            speed, profile = values.get("speed"), values.get("profile")
            speed = {m: v for m in MODES if (v := _speed(speed.get(m))) is not None} if isinstance(speed, dict) else {}
            profile = {str(k): v for k, v in profile.items() if _scalar(v)} if isinstance(profile, dict) else {}
            self._moves[str(joint)] = {"speed": speed, "profile": profile}

    def limits(self, joint: str) -> dict[str, float]:
        """`joint`'s saved speed limits: joint_speed (deg/s) and bench_rpm, each only if saved."""
        with self._lock:
            return dict(self._limits.get(joint, {}))

    def moves(self, joint: str) -> dict[str, dict[str, Any]]:
        """`joint`'s saved Speed and smoothing: {"speed": {mode: speed}, "profile": {field: value}}, each value only
        if saved."""
        with self._lock:
            kept = self._moves.get(joint, {})
            return {"speed": dict(kept.get("speed", {})), "profile": dict(kept.get("profile", {}))}

    def put_limits(self, joint: str, joint_speed: float, bench_rpm: float) -> None:
        """Keep `joint`'s speed limits and write the file. Raises OSError when it cannot write."""
        with self._lock:
            self._limits[joint] = {"joint_speed": float(joint_speed), "bench_rpm": float(bench_rpm)}
            self._write()

    def put_moves(self, joint: str, speed: dict[str, float], profile: dict[str, Any]) -> None:
        """Keep `joint`'s Speed (per mode) and smoothing and write the file. Raises OSError when it cannot write."""
        with self._lock:
            self._moves[joint] = {"speed": {m: float(speed[m]) for m in MODES if m in speed}, "profile": dict(profile)}
            self._write()

    def _write(self) -> None:
        """The whole file, through a temporary one beside it, so a write cut short leaves the last whole file."""
        text = json.dumps({"speed_limits": self._limits, "move_settings": self._moves}, indent=2, sort_keys=True) + "\n"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_name(f"{self.path.name}.tmp")
        tmp.write_text(text, encoding="utf-8")
        os.replace(tmp, self.path)
