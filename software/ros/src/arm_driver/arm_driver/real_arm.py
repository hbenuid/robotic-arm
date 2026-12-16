"""The real arm's plugin's numbers, and its last readings back - plain Python, no ROS, so the tests need none (the
user's choice, software/ros/plan.md step 4.5: Python prepares, C++ drives).

Before ROS drives the arm, `joint_numbers` turns the arm's saved settings (arm_settings.json) and the homing record
the dashboard writes into what arm_hardware's MksServoSystem takes for each arm joint in its ros2_control block: its
board, the straight line from its URDF angle to board counts, the reading its homing expects, its top speed and its
ramp. It refuses an arm the record does not cover - a joint not homed, or homed on another board or with another sign
- as robotic_arm's Arm.check_homing does; the plugin then checks every encoder against the reading the record
expects, within robotic_arm.homing.MATCH_COUNTS, before anything moves. The record and its rules stay robotic_arm's:
the C++ reads none of it.

When ROS ends, `write_back` puts the encoders' last readings into the homing record - the plugin's last_counts_file,
written only by a plugin that held the adapter throughout - so the dashboard started next finds the homing still
holds. A plugin that ended without writing it (a crash) leaves the record's readings as they were: the next check
then fails if the arm moved since, and the user homes again (robotic_arm.homing's rules).
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping
from dataclasses import replace
from pathlib import Path

import yaml

from robotic_arm import config, homing
from robotic_arm.config import ENCODER_COUNTS_PER_REV, JointConfig
from robotic_arm.motor_driver import MAX_SPEED_RPM
from robotic_arm.settings import ArmSettings, JointSettings

HEARTBEAT_MS = 250   # the boards stop by themselves after this long with no frame (the user's choice)


class NotHomed(ValueError):
    """The homing record does not cover the arm: the user homes it in the dashboard."""


def counts_per_deg(joint: JointConfig) -> float:
    """Encoder counts per joint degree (robotic_arm.joint.Joint.counts_per_deg)."""
    return ENCODER_COUNTS_PER_REV / 360.0 / joint.gear_ratio


def numbers(joint: JointConfig, saved: JointSettings, homed: homing.Homed) -> dict[str, float | int]:
    """One joint's numbers for the plugin. A URDF angle t (rad) is the joint angle d = dir * (deg(t) - offset) (the
    saved mapping, JointSettings.to_urdf turned round), and the board's counts are sign * (d - zero) * counts_per_deg
    (Joint.deg_to_counts), zero the joint angle at the encoder's zero by the homing (Homed.zero_deg): together a
    straight line, counts = counts_at_zero + counts_per_rad * t."""
    cpd = counts_per_deg(joint)
    zero = homed.zero_deg(saved.home(), cpd)
    direction, offset = saved.urdf_dir(), saved.urdf_offset()
    top_rpm = saved.max_speed_dps / 6.0 / joint.gear_ratio   # Joint.dps_to_rpm
    return {
        "can_id": int(homed.can_id),
        "counts_per_rad": joint.sign * cpd * direction * 180.0 / math.pi,
        "counts_at_zero": -joint.sign * cpd * (direction * offset + zero),
        "expect_counts": int(homed.counts),
        "max_rpm": max(1, min(MAX_SPEED_RPM, math.floor(top_rpm))),   # never past the saved top speed
        "acc": int(saved.acc),
    }


def joint_numbers(settings: ArmSettings, record: Mapping[str, homing.Homed],
                  joints: Iterable[JointConfig] = config.JOINTS) -> dict[str, dict[str, float | int]]:
    """Every arm joint's numbers, by name. Raises NotHomed naming every joint the record does not cover."""
    out, problems = {}, []
    for joint in joints:
        entry = record.get(joint.name)
        # the record's own reading as the encoder's: the board, the sign and the record itself checked here, the
        # encoder by the plugin, on the bus
        why = homing.holds(entry, joint.can_id, joint.sign, None if entry is None else entry.counts)
        if joint.can_id is None:
            why = "no board for it here"
        if why is not None or entry is None:
            problems.append(f"{joint.name}: {why}")
            continue
        out[joint.name] = numbers(joint, settings.joint(joint.name), entry)
    if problems:
        raise NotHomed("the arm is not homed - home it in the dashboard (" + "; ".join(problems) + ")")
    return out


def write_numbers(path: Path, joint_numbers_: Mapping[str, Mapping[str, float | int]]) -> None:
    """The numbers as the description's xacro reads them (arm.urdf.xacro's joint_params_file)."""
    path.write_text(yaml.safe_dump({k: dict(v) for k, v in joint_numbers_.items()}, sort_keys=False),
                    encoding="utf-8")


def read_last_counts(path: Path) -> dict[str, int]:
    """The plugin's last readings ("<joint> <counts>" a line); none when it wrote no file."""
    if not path.is_file():
        return {}
    out = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        name, counts = line.split()
        out[name] = int(counts)
    return out


def write_back(record_path: Path, last_counts: Path) -> list[str]:
    """The plugin's last readings into the homing record; returns the joints written (none: no file, the record
    as it was)."""
    counts = read_last_counts(last_counts)
    if not counts:
        return []
    record = homing.load(record_path)
    written = sorted(name for name in counts if name in record)
    homing.save({name: replace(entry, counts=counts[name]) if name in counts else entry
                 for name, entry in record.items()}, record_path)
    return written
