"""The dashboard's angle stream as ROS joint positions - plain Python, no ROS, so the tests need none.

The stream is robotic_arm.dashboard.share's (VERSION 1, UDP to 127.0.0.1:8766): JSON with each joint's angle, its
URDF angle by the saved mapping (`urdf_deg`), the reading's time and whether it is homed, referenced and online. The
mirror draws every joint at its URDF angle, the user's choices (software/ros/plan.md): a joint not homed, with no
reading or offline is drawn anyway - at its last angle - and named in a warning; with no angles arriving the arm keeps
its last pose, and before any arrive it stands at its home pose (every joint's 0, through the saved mapping). The
jaws are drawn fully open until the gripper has firmware.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass, field

from robotic_arm import config
from robotic_arm.settings import ArmSettings

STREAM_VERSION = 1      # robotic_arm.dashboard.share.VERSION (tests/test_angles.py checks)
STREAM_PORT = 8766      # robotic_arm.dashboard.share.DEFAULT_PORT (likewise)
ARM_JOINTS = tuple(c.name for c in config.JOINTS)


class StreamError(ValueError):
    """A datagram that is not the dashboard's angle stream, or of another version."""


def parse(data: bytes) -> dict:
    """One datagram's JSON object, checked to be the stream's VERSION 1."""
    try:
        message = json.loads(data)
    except ValueError as e:
        raise StreamError(f"not JSON: {e}") from None
    if not isinstance(message, dict) or not isinstance(message.get("joints"), dict):
        raise StreamError("no joints in it")
    if message.get("v") != STREAM_VERSION:
        raise StreamError(f"stream version {message.get('v')!r}, this mirror reads {STREAM_VERSION}")
    return message


def home_urdf_deg(saved: ArmSettings) -> dict[str, float]:
    """Every arm joint's URDF angle at the arm's 0 (homed, at its preset): its saved urdf_offset_deg."""
    return {name: saved.joint(name).to_urdf(0.0) for name in ARM_JOINTS}


def named_pose(srdf_text: str, name: str) -> dict[str, float]:
    """The joint values of the SRDF's group state `name` ("homed": the arm joints, radians; "open": the jaws)."""
    for state in ET.fromstring(srdf_text).iter("group_state"):
        if state.get("name") == name:
            return {joint.get("name", ""): float(joint.get("value", "nan")) for joint in state.iter("joint")}
    raise ValueError(f'the SRDF has no "{name}" group state')


def open_jaws(urdf_text: str, srdf_text: str) -> dict[str, float]:
    """The jaws' joint values, metres, at the SRDF's "open" state: the joints it names, and each joint that mimics one
    of them (multiplier x value + offset, from the URDF)."""
    values = named_pose(srdf_text, "open")
    for joint in ET.fromstring(urdf_text).iter("joint"):
        mimic = joint.find("mimic")
        if mimic is not None and mimic.get("joint") in values:
            source = values[mimic.get("joint", "")]
            multiplier, offset = float(mimic.get("multiplier", "1")), float(mimic.get("offset", "0"))
            values[joint.get("name", "")] = multiplier * source + offset
    return values


def doubts(joint: Mapping | None) -> list[str]:
    """Why a joint's angle may not be the arm's: empty when it is homed, online and read."""
    if joint is None:
        return ["not on the dashboard's page"]
    out = []
    if not joint.get("online"):
        out.append("offline")
    if joint.get("urdf_deg") is None:
        out.append("no reading")
    if not joint.get("homed"):
        out.append("not homed" if joint.get("referenced") else "not homed, no reference: its angle counts from the "
                   "encoder's zero")
    return out


@dataclass
class Mirror:
    """The last pose taken from the stream, every arm joint's URDF angle in degrees, and what is doubtful about it."""

    urdf_deg: dict[str, float]
    jaws: Mapping[str, float]
    doubtful: dict[str, tuple[str, ...]] = field(default_factory=dict)
    stamp_ns: int | None = None      # the newest reading taken, time.time_ns()'s clock; None before the first

    def take(self, message: Mapping) -> str | None:
        """Take one parsed datagram: each joint with a reading moves to it, one without keeps its last angle. Returns
        a warning when what is doubtful changed (None when it did not)."""
        joints = message["joints"]
        doubtful = {}
        for name in ARM_JOINTS:
            joint = joints.get(name)
            if joint is not None and joint.get("urdf_deg") is not None:
                self.urdf_deg[name] = float(joint["urdf_deg"])
                if joint.get("t_ns") is not None:
                    self.stamp_ns = max(self.stamp_ns or 0, int(joint["t_ns"]))
            reasons = doubts(joint)
            if reasons:
                doubtful[name] = tuple(reasons)
        changed = doubtful != self.doubtful
        self.doubtful = doubtful
        if not changed:
            return None
        if not doubtful:
            return "every joint is homed, online and read: the arm is drawn as it stands"
        return "drawn anyway, at its last angle - " + "; ".join(
            f"{name}: {', '.join(reasons)}" for name, reasons in doubtful.items())

    def positions(self) -> tuple[list[str], list[float]]:
        """The joint names and positions for a JointState: the arm joints in radians, the jaws in metres."""
        names = [*ARM_JOINTS, *self.jaws]
        values = [math.radians(self.urdf_deg[n]) for n in ARM_JOINTS] + [float(v) for v in self.jaws.values()]
        return names, values
