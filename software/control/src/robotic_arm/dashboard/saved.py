"""The speed limits the page set, per joint, kept on this machine from one dashboard run to the next.

The user's choice: a restart brings back each joint's last speed limits (Setup), while the page's Speed box starts low
again. The file is `dashboard.json` in this machine's settings folder (`default_path`); `--fake` keeps its own, so a
simulated run never changes the arm's. Only the limits the bench took (`Bench.set_speed_limits`) are written, and each
is held to the joint's ceiling again when it is read back.
"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
from pathlib import Path

KEYS = ("joint_speed", "bench_rpm")   # joint mode's deg/s, bench mode's RPM


def default_path(fake: bool = False) -> Path:
    """`dashboard.json` (`dashboard-fake.json` for --fake) in this machine's settings folder: %APPDATA%\\robotic-arm
    on Windows, $XDG_CONFIG_HOME/robotic-arm or ~/.config/robotic-arm elsewhere."""
    if sys.platform == "win32" and os.environ.get("APPDATA"):
        base = Path(os.environ["APPDATA"])
    else:
        base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return base / "robotic-arm" / ("dashboard-fake.json" if fake else "dashboard.json")


def _limit(value: object) -> float | None:
    """A saved limit: a finite number above 0, else None (skipped)."""
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value) or value <= 0:
        return None
    return float(value)


class SavedLimits:
    """Each joint's speed limits, read from `path` at the start and written back on every change. A missing file is an
    empty one; an unreadable one too, and `problem` says what was wrong with it. A value that is not a number above 0
    is skipped."""

    def __init__(self, path: Path):
        self.path = path
        self.problem: str | None = None
        self._lock = threading.Lock()
        self._limits: dict[str, dict[str, float]] = {}
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        except (OSError, ValueError) as e:
            self.problem = f"{path} unreadable ({e})"
            return
        table = data.get("speed_limits") if isinstance(data, dict) else None
        if not isinstance(table, dict):
            self.problem = f"{path} has no speed_limits table"
            return
        for joint, values in table.items():
            if isinstance(values, dict):
                kept = {k: v for k in KEYS if (v := _limit(values.get(k))) is not None}
                if kept:
                    self._limits[str(joint)] = kept

    def get(self, joint: str) -> dict[str, float]:
        """`joint`'s saved limits: joint_speed (deg/s) and bench_rpm, each only if saved."""
        with self._lock:
            return dict(self._limits.get(joint, {}))

    def put(self, joint: str, joint_speed: float, bench_rpm: float) -> None:
        """Keep `joint`'s limits and write the file, through a temporary one beside it, so a write cut short leaves
        the last whole file. Raises OSError when it cannot write."""
        with self._lock:
            self._limits[joint] = {"joint_speed": float(joint_speed), "bench_rpm": float(bench_rpm)}
            text = json.dumps({"speed_limits": self._limits}, indent=2, sort_keys=True) + "\n"
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_name(f"{self.path.name}.tmp")
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, self.path)
