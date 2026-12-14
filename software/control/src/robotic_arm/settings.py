"""The arm's saved settings: what every program that drives the arm uses, kept in the repo beside this file.

`arm_settings.json` holds, for each joint of config.JOINTS:

- min_deg / max_deg: its position limits, joint degrees, set on the real arm; null = open (no limit that side).
  config.JOINTS' limits_deg are the CAD's numbers and cap nothing here (the user's choice: the arm's limits come from
  the arm, not the CAD).
- preset_deg: where it goes after homing (the dashboard's Homing tab), inside those limits; written only once set
  (absent = none).
- home_deg: the angle homing gives the joint at its home switch (the switch's middle for centre homing, its edge for
  the board's own); written only once set (absent = none: the switch is 0 deg - config.JOINTS' home_deg is the CAD's
  and is not used, the user's choice: nothing is set until it is saved). Joint degrees count from it, so the limits
  and the preset are angles under it.
- urdf_offset_deg, urdf_direction: how the joint's angle maps to the CAD's (cad/robot/arm.urdf's): it stands at the
  URDF angle urdf_offset_deg + urdf_direction x its own. urdf_offset_deg is the URDF angle of the place where the
  joint reads 0; urdf_direction is +1 where the joint's + turns it as the URDF's +, -1 where it turns it the other
  way (its `sign` in config.py not yet set to the URDF's: the saved angles keep their meaning). The dashboard's Twin
  draws the arm so; any program can turn the arm's angles into the CAD's with them. Measured on the arm (its pose
  at each joint's 0 matched to the CAD, which way each + turns); written only once set (absent: 0 and +1, the CAD's).
  A home angle change moves the offset with the joint's angles.
- max_speed_dps: the fastest it may turn (the dashboard's Speed limit), deg/s of the joint.
- speed_dps: its normal speed - what a move given none goes at - never above max_speed_dps.
- acc: its board ramp (0-255, the MKS acc: 0 no ramp, larger steeper) - what a move given none ramps with.
- smoothing: the dashboard's S-curve (dashboard/shaping.Profile: kind, curve, ease_s, rate_hz, follow_acc). Only the
  dashboard shapes moves so far; the package sends the board ramp (docs/architecture.md, the plan).
- board: the settings its MKS board should have - work_mode, current_ma, holding_current (0-8 = 10-90 %), microsteps;
  null = not recorded. The boards keep their own; the dashboard compares them and writes these on request.

The dashboard writes the file - Min / Max, the preset and the home angle at once, the rest with its Save button - in
the checkout it runs from,
and the change reaches main through a branch and a pull request like any other. arm.Arm loads it by default and every
joint.Joint it makes checks each move against it; a caller narrows it for a run (joint.JointLimits), never widens it.

A missing or broken file raises SettingsError: nothing guesses a limit. Standard library only, like config.py.
"""

from __future__ import annotations

import json
import math
import os
from collections.abc import Mapping
from dataclasses import dataclass, field, fields, replace
from pathlib import Path
from typing import Any

from robotic_arm.config import DEFAULT_ACC, JOINTS, JointConfig

DEFAULT_PATH = Path(__file__).with_name("arm_settings.json")
# The MKS manual rules out stopping dead (F7, acc 0) above 1000 RPM, and STOP always stops dead: no joint is set to
# turn faster than this at its motor.
SPEED_CEILING_RPM = 1000
MAX_ACC = 255
DEFAULT_MAX_SPEED_DPS = 50.0   # a joint with nothing saved (defaults(): tests, a dashboard given no file)
DEFAULT_SPEED_DPS = 5.0
BOARD_RANGES = {"work_mode": (0, 5), "current_ma": (0, 3000), "holding_current": (0, 8), "microsteps": (1, 255)}
SMOOTHING_TYPES: dict[str, type] = {"kind": str, "curve": str, "ease_s": float, "rate_hz": float, "follow_acc": int}
OPTIONAL = ("preset_deg", "home_deg", "urdf_offset_deg", "urdf_direction")   # written only once set
ABOUT = ("The arm's saved settings, which every program that drives the arm uses: robotic_arm/settings.py says what "
         "each field means. The dashboard writes this file (Min / Max here at once, the rest with Save); commit it "
         "through a branch and a pull request.")


class SettingsError(ValueError):
    """The settings file is missing, unreadable, or holds a value the arm cannot take."""


@dataclass(frozen=True)
class BoardSettings:
    """What a joint's MKS board should have; None = not recorded."""

    work_mode: int | None = None
    current_ma: int | None = None
    holding_current: int | None = None
    microsteps: int | None = None


@dataclass(frozen=True)
class JointSettings:
    """One joint's saved settings (the module's notes)."""

    min_deg: float | None = None
    max_deg: float | None = None
    preset_deg: float | None = None
    home_deg: float | None = None
    urdf_offset_deg: float | None = None
    urdf_direction: int | None = None
    max_speed_dps: float = DEFAULT_MAX_SPEED_DPS
    speed_dps: float = DEFAULT_SPEED_DPS
    acc: int = DEFAULT_ACC
    smoothing: Mapping[str, Any] = field(default_factory=dict)
    board: BoardSettings = field(default_factory=BoardSettings)

    def limits_deg(self) -> tuple[float, float]:
        """The range a move must keep: these limits, -inf / inf where a side is open (not set)."""
        return (-math.inf if self.min_deg is None else self.min_deg, math.inf if self.max_deg is None else self.max_deg)

    def home(self) -> float:
        """The joint's angle at its home switch: the saved home_deg, else 0 (none saved: the switch is the zero)."""
        return 0.0 if self.home_deg is None else self.home_deg

    def urdf_offset(self) -> float:
        """The URDF angle where the joint reads 0: the saved urdf_offset_deg, else 0 (the CAD's zero)."""
        return 0.0 if self.urdf_offset_deg is None else self.urdf_offset_deg

    def urdf_dir(self) -> int:
        """+1 where the joint's + turns it as the URDF's +, -1 the other way: the saved urdf_direction, else +1."""
        return 1 if self.urdf_direction is None else self.urdf_direction

    def to_urdf(self, deg: float) -> float:
        """The URDF angle of the joint's angle `deg`."""
        return self.urdf_offset() + self.urdf_dir() * deg


@dataclass(frozen=True)
class ArmSettings:
    """Every joint's settings, by name."""

    joints: Mapping[str, JointSettings]

    def joint(self, name: str) -> JointSettings:
        return self.joints[name]

    def with_joint(self, name: str, **changes: Any) -> ArmSettings:
        """These settings with `name`'s fields changed; checked (SettingsError)."""
        if name not in self.joints:
            raise SettingsError(f"no joint named {name!r} in config.JOINTS")
        new = ArmSettings({**self.joints, name: replace(self.joints[name], **changes)})
        check(new)
        return new


def speed_ceiling_dps(config: JointConfig) -> float:
    """SPEED_CEILING_RPM of the motor through the joint's gearing, deg/s."""
    return SPEED_CEILING_RPM * 6.0 * config.gear_ratio


RAMP_TICK_S = 50e-6     # the MKS board ramp's tick (manual V1.0.9 9.1): the motor gains 1 RPM every (256 - acc) ticks


def ramp_dps2(config: JointConfig, acc: int) -> float:
    """The joint's acceleration, deg/s^2, under the board ramp `acc` (the MKS acc: the motor's speed rises 1 RPM every
    (256 - acc) x RAMP_TICK_S), through the joint's gearing; inf for acc 0, which is no ramp. What a plan for the arm
    (MoveIt's limits, a path follower) takes as the joint's acceleration when it moves with the saved ramp."""
    if acc == 0:
        return math.inf
    return 6.0 * config.gear_ratio / ((256 - acc) * RAMP_TICK_S)


def defaults() -> ArmSettings:
    """Every joint with nothing saved: no position limits, no home angle (the switch is 0), DEFAULT_MAX_SPEED_DPS,
    DEFAULT_SPEED_DPS, DEFAULT_ACC."""
    return ArmSettings({c.name: JointSettings() for c in JOINTS})


def _number(value: object) -> bool:
    return not isinstance(value, bool) and isinstance(value, int | float) and math.isfinite(value)


def _integer(value: object) -> bool:
    return not isinstance(value, bool) and isinstance(value, int)


def check(settings: ArmSettings) -> None:
    """Raise SettingsError unless every joint of config.JOINTS has settings the arm can take."""
    names = [c.name for c in JOINTS]
    if set(settings.joints) != set(names):
        missing = [n for n in names if n not in settings.joints]
        unknown = [n for n in settings.joints if n not in names]
        raise SettingsError("the joints must be config.JOINTS' " + ", ".join(
            ([f"missing {missing}"] if missing else []) + ([f"unknown {unknown}"] if unknown else [])))
    for config in JOINTS:
        _check_joint(config, settings.joints[config.name])


def span_text(lo: float, hi: float) -> str:
    """A range of joint degrees for a message: "-30 .. 120", an open side as "open"."""
    return " .. ".join(f"{v:g}" if math.isfinite(v) else "open" for v in (lo, hi))


def _check_joint(config: JointConfig, s: JointSettings) -> None:
    name = config.name

    def bad(what: str) -> SettingsError:
        return SettingsError(f"{name}.{what}")

    for side in ("min_deg", "max_deg", "home_deg", "urdf_offset_deg"):
        v = getattr(s, side)
        if v is not None and not _number(v):
            raise bad(f"{side}: {v!r} is not an angle")
    if s.urdf_direction is not None and not (_integer(s.urdf_direction) and s.urdf_direction in (1, -1)):
        raise bad(f"urdf_direction: {s.urdf_direction!r} is not 1 or -1")
    a, b = s.limits_deg()
    if not a < b:
        raise bad(f"min_deg {a:g} must be below max_deg {b:g}")
    if s.preset_deg is not None and not (_number(s.preset_deg) and a <= s.preset_deg <= b):
        raise bad(f"preset_deg: {s.preset_deg!r} is not inside the joint's limits {span_text(a, b)} - move or clear "
                  "the preset first")
    ceiling = speed_ceiling_dps(config)
    if not (_number(s.max_speed_dps) and 0 < s.max_speed_dps <= ceiling + 1e-9):
        raise bad(f"max_speed_dps: {s.max_speed_dps!r} is not 0..{ceiling:g} deg/s (the motor's {SPEED_CEILING_RPM} "
                  "RPM through the joint's gearing)")
    if not (_number(s.speed_dps) and 0 < s.speed_dps <= s.max_speed_dps + 1e-9):
        raise bad(f"speed_dps: {s.speed_dps!r} is not above 0 and at most max_speed_dps {s.max_speed_dps!r}")
    if not (_integer(s.acc) and 0 <= s.acc <= MAX_ACC):
        raise bad(f"acc: {s.acc!r} is not a whole number 0..{MAX_ACC}")
    if not isinstance(s.smoothing, Mapping):
        raise bad("smoothing: not a table")
    for key, value in s.smoothing.items():
        kind = SMOOTHING_TYPES.get(key)
        if kind is None:
            raise bad(f"smoothing: no field {key!r} (the fields: {', '.join(SMOOTHING_TYPES)})")
        ok = (_number(value) if kind is float else _integer(value) if kind is int else isinstance(value, kind))
        if not ok:
            raise bad(f"smoothing.{key}: {value!r} is not a {kind.__name__}")
    for f in fields(BoardSettings):
        v, (low, high) = getattr(s.board, f.name), BOARD_RANGES[f.name]
        if v is not None and not (_integer(v) and low <= v <= high):
            raise bad(f"board.{f.name}: {v!r} is not a whole number {low}..{high}")


def parse(data: object) -> ArmSettings:
    """Settings from the file's JSON; checked (SettingsError)."""
    if not isinstance(data, dict):
        raise SettingsError("the file holds no table")
    if unknown := set(data) - {"about", "joints"}:
        raise SettingsError(f"unknown entries {sorted(unknown)} (the file holds about and joints)")
    joints = data.get("joints")
    if not isinstance(joints, dict):
        raise SettingsError("no joints table")
    out = {}
    optional = set(OPTIONAL)   # written only once set
    keys = {f.name for f in fields(JointSettings)}
    board_keys = {f.name for f in fields(BoardSettings)}
    for name, values in joints.items():
        if not isinstance(values, dict):
            raise SettingsError(f"{name}: not a table")
        missing, unknown = keys - optional - set(values), set(values) - keys
        if missing or unknown:
            raise SettingsError(f"{name}: the entries must be {', '.join(sorted(keys - optional))} (and "
                                f"{', '.join(sorted(optional))} once set)"
                                + (f"; missing {sorted(missing)}" if missing else "")
                                + (f"; unknown {sorted(unknown)}" if unknown else ""))
        board = values["board"]
        if not isinstance(board, dict) or set(board) != board_keys:
            raise SettingsError(f"{name}.board: the entries must be {', '.join(sorted(board_keys))}")
        smoothing = values["smoothing"]
        if not isinstance(smoothing, dict):
            raise SettingsError(f"{name}.smoothing: not a table")
        out[str(name)] = JointSettings(
            min_deg=_float_or_none(values["min_deg"]), max_deg=_float_or_none(values["max_deg"]),
            preset_deg=_float_or_none(values.get("preset_deg")), home_deg=_float_or_none(values.get("home_deg")),
            urdf_offset_deg=_float_or_none(values.get("urdf_offset_deg")), urdf_direction=values.get("urdf_direction"),
            max_speed_dps=_float(values["max_speed_dps"]), speed_dps=_float(values["speed_dps"]), acc=values["acc"],
            smoothing={k: _float(v) if SMOOTHING_TYPES.get(k) is float else v for k, v in smoothing.items()},
            board=BoardSettings(**board))
    settings = ArmSettings(out)
    check(settings)
    return settings


def _float(value: Any) -> Any:
    """A JSON whole number where a float belongs, as a float; anything else as it is (check() judges it)."""
    return float(value) if _integer(value) else value


def _float_or_none(value: Any) -> Any:
    return None if value is None else _float(value)


def load(path: Path | None = None) -> ArmSettings:
    """The settings in `path` (default: DEFAULT_PATH, the repo's arm_settings.json). Raises SettingsError when the
    file is missing, unreadable or holds a value the arm cannot take."""
    path = DEFAULT_PATH if path is None else path
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError as e:
        raise SettingsError(f"{path}: no settings file - the repo has one: git checkout it") from e
    except (OSError, ValueError) as e:
        raise SettingsError(f"{path}: unreadable ({e})") from e
    try:
        return parse(data)
    except SettingsError as e:
        raise SettingsError(f"{path}: {e}") from e


def to_json(settings: ArmSettings) -> str:
    """The file's text: the joints in config.JOINTS' order, one entry a line, smoothing and board each on one line,
    so a change reads as one line of the diff."""
    check(settings)
    blocks = []
    for config in JOINTS:
        s = settings.joints[config.name]
        values = {f.name: getattr(s, f.name) for f in fields(JointSettings)
                  if not (f.name in OPTIONAL and getattr(s, f.name) is None)}   # written only once set
        values["smoothing"] = {k: s.smoothing[k] for k in SMOOTHING_TYPES if k in s.smoothing}   # check(): no others
        values["board"] = {f.name: getattr(s.board, f.name) for f in fields(BoardSettings)}
        lines = ",\n".join(f"      {json.dumps(k)}: {json.dumps(v)}" for k, v in values.items())
        blocks.append(f"    {json.dumps(config.name)}: {{\n{lines}\n    }}")
    return f'{{\n  "about": {json.dumps(ABOUT)},\n  "joints": {{\n' + ",\n".join(blocks) + "\n  }\n}\n"


def save(settings: ArmSettings, path: Path | None = None) -> None:
    """Write `settings` to `path` (default: DEFAULT_PATH) through a temporary file beside it, so a write cut short
    leaves the last whole file. Raises SettingsError for settings the arm cannot take, OSError when it cannot write."""
    path = DEFAULT_PATH if path is None else path
    text = to_json(settings)
    tmp = path.with_name(f"{path.name}.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)
