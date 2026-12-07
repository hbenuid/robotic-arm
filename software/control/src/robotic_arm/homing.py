"""The homing record: which joints the user homed in the dashboard, where each one's switch sits on its board's
encoder, and what the encoders read when the program on the bus last wrote it - so the next program can tell that the
homing still holds.

The user's choices (2026-12-06): only the user homes, from the dashboard; a homing run is the only way a joint gets
into the record (a reference set by hand does not count); another program moves the arm only when all six joints are
in it and hold (`arm.Arm.check_homing`); a dashboard started again keeps a homing that holds, instead of zeroing.

A joint's homing holds while its board stays powered and nothing moves its encoder's zero. What `holds` checks: the
joint is on the same board (CAN id) with the same sign as when it was written, and its board's encoder (0x31) reads
within MATCH_COUNTS of the record's last reading. After a power cut 0x31 reads the encoder's own angle - anywhere in
one motor turn, COUNTS_PER_TURN counts - so a cut leaves a board within MATCH_COUNTS of its last reading only by chance
(about 1 in 200), and all six at once (one motor supply) practically never; a move that still lands off its target is
the dashboard's landing check's. A program that ends without writing its last readings (a crash) leaves the readings
before: the check fails if the arm moved since, and the user homes again.

The file: `homing.json` in this machine's settings folder (`default_path`; `homing-fake.json` for --fake boards),
written whole: a temporary file renamed over it. Standard library only, like settings.py.
"""

from __future__ import annotations

import json
import os
import sys
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from pathlib import Path

VERSION = 1
MATCH_COUNTS = 40          # a holding board's encoder stays this close to its last reading (0.9 deg of the motor)
COUNTS_PER_TURN = 0x4000   # the encoder's counts in one motor turn


@dataclass(frozen=True)
class Homed:
    """One homed joint: its board (`can_id`) and `sign` then, `switch_counts` where the home angle sits on its board's
    encoder (0 after the board's own homing, 0x91, which zeroes the encoder at the switch's edge; the switch's middle
    after centre homing, which leaves the zero where it was), `counts` the encoder's last reading the record holds, and
    `how` / `at` the homing (the dashboard's reference text, an ISO time)."""

    can_id: int
    sign: int
    switch_counts: int
    counts: int
    how: str
    at: str

    def zero_deg(self, home_deg: float, counts_per_deg: float) -> float:
        """The joint angle at the encoder's zero, given the joint's home angle: the home angle sits at
        switch_counts."""
        return home_deg - self.sign * self.switch_counts / counts_per_deg


def settings_folder() -> Path:
    """This machine's settings folder: %APPDATA%\\robotic-arm on Windows, $XDG_CONFIG_HOME/robotic-arm or
    ~/.config/robotic-arm elsewhere (the dashboard keeps its bench preferences there too)."""
    if sys.platform == "win32" and os.environ.get("APPDATA"):
        base = Path(os.environ["APPDATA"])
    else:
        base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return base / "robotic-arm"


def default_path(fake: bool = False) -> Path:
    """`homing.json` in this machine's settings folder (`homing-fake.json` for the dashboard's --fake boards)."""
    return settings_folder() / ("homing-fake.json" if fake else "homing.json")


def load(path: Path) -> dict[str, Homed]:
    """The homed joints in `path`, by joint name: none when the file is not there. Raises ValueError for a file this
    reader does not take - a caller treats that as nothing homed."""
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("version") != VERSION:
            raise ValueError(f"version {data.get('version')!r}, not {VERSION}")
        joints = {}
        for name, j in data["joints"].items():
            joints[str(name)] = Homed(int(j["can_id"]), int(j["sign"]), int(j["switch_counts"]), int(j["counts"]),
                                      str(j["how"]), str(j["at"]))
    except (OSError, KeyError, TypeError, AttributeError, json.JSONDecodeError) as e:
        raise ValueError(f"{path}: not a homing record this reader takes ({e!r})") from e
    for name, h in joints.items():
        if h.sign not in (1, -1):
            raise ValueError(f"{path}: {name}'s sign {h.sign} is not +1 or -1")
    return joints


def save(joints: Mapping[str, Homed], path: Path) -> None:
    """Write the record whole: a temporary file beside it, renamed over it."""
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps({"version": VERSION, "joints": {name: asdict(h) for name, h in sorted(joints.items())}},
                      indent=1) + "\n"
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def holds(entry: Homed | None, can_id: int | None, sign: int, counts: int | None) -> str | None:
    """Why a joint's homing does not hold now - its record `entry`, its board, its sign and its encoder's reading -
    or None when it holds."""
    if entry is None:
        return "not homed (no record of a homing)"
    if counts is None:
        return "no encoder reading"
    if can_id != entry.can_id:
        return f"homed on board {entry.can_id}, now on board {can_id}"
    if sign != entry.sign:
        return f"homed with sign {entry.sign:+d}, now {sign:+d}"
    if abs(counts - entry.counts) > MATCH_COUNTS:
        return (f"its encoder reads {counts} counts, {counts - entry.counts:+d} from where it was left "
                f"({entry.counts}): it moved, or lost power")
    return None
