"""make_srdf.py: the CAD's SRDF for ROS - its "home" (the CAD's zero) out, a "homed" pose (the arm's 0 through the
saved mapping) in, the rest as it is. On the repo's own cad/robot/arm.srdf; the settings are the test's."""

from __future__ import annotations

import importlib.util
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from robotic_arm import config, kinematics, settings

PACKAGE_DIR = Path(__file__).resolve().parents[1]
CAD_SRDF = kinematics.URDF.with_suffix(".srdf")
SPEC = importlib.util.spec_from_file_location("make_srdf", PACKAGE_DIR / "scripts" / "make_srdf.py")
assert SPEC is not None and SPEC.loader is not None
make_srdf = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(make_srdf)


def states(srdf_text: str) -> dict[str, dict[str, float]]:
    return {s.get("name", ""): {j.get("name", ""): float(j.get("value", "nan")) for j in s.iter("joint")}
            for s in ET.fromstring(srdf_text).iter("group_state")}


def test_home_goes_and_homed_is_each_joints_saved_offset():
    saved = (settings.defaults()
             .with_joint("shoulder_pitch", urdf_offset_deg=-134.41, urdf_direction=-1)
             .with_joint("wrist_roll", urdf_offset_deg=178.9))
    out = states(make_srdf.ros_srdf(CAD_SRDF.read_text(), saved))
    assert "home" not in out
    homed = out["homed"]
    assert list(homed) == [j.name for j in config.JOINTS]
    assert math.isclose(homed["shoulder_pitch"], math.radians(-134.41), abs_tol=1e-6)
    assert math.isclose(homed["wrist_roll"], math.radians(178.9), abs_tol=1e-6)
    assert homed["base_yaw"] == 0.0


def test_everything_else_in_the_srdf_stays():
    cad = ET.fromstring(CAD_SRDF.read_text())
    out = ET.fromstring(make_srdf.ros_srdf(CAD_SRDF.read_text(), settings.defaults()))
    assert out.get("name") == cad.get("name")
    for tag in ("group", "virtual_joint", "end_effector", "disable_collisions"):
        assert [ET.tostring(e) for e in out.iter(tag)] == [ET.tostring(e) for e in cad.iter(tag)], tag
    cad_states = states(CAD_SRDF.read_text())
    out_states = states(ET.tostring(out, encoding="unicode"))
    for name in cad_states.keys() - {"home"}:
        assert out_states[name] == cad_states[name], name


def test_the_homed_state_belongs_to_the_arm_group_the_srdf_defines():
    out = ET.fromstring(make_srdf.ros_srdf(CAD_SRDF.read_text(), settings.defaults()))
    groups = {g.get("name") for g in out.iter("group")}
    homed = next(s for s in out.iter("group_state") if s.get("name") == "homed")
    assert homed.get("group") in groups
