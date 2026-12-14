"""make_urdf.py: the CAD's URDF for ROS - package:// mesh paths and the saved limits, through each joint's URDF
mapping. On the repo's own cad/robot/arm.urdf; the settings are the test's, never the arm's saved file."""

from __future__ import annotations

import importlib.util
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from robotic_arm import kinematics, settings

PACKAGE_DIR = Path(__file__).resolve().parents[1]
CAD_URDF = kinematics.URDF
SPEC = importlib.util.spec_from_file_location("make_urdf", PACKAGE_DIR / "scripts" / "make_urdf.py")
assert SPEC is not None and SPEC.loader is not None
make_urdf = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(make_urdf)


def limits(urdf_text: str) -> dict[str, tuple[float, float]]:
    root = ET.fromstring(urdf_text)
    out = {}
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        if limit is not None:
            out[joint.get("name", "")] = (float(limit.get("lower", "nan")), float(limit.get("upper", "nan")))
    return out


def test_every_mesh_is_a_package_uri_to_a_file_cad_robot_has():
    """The visuals (meshes/) and the collision pieces (collision/) alike, each a file the package installs."""
    root = ET.fromstring(make_urdf.ros_urdf(CAD_URDF.read_text(), settings.defaults()))
    prefix = "package://arm_description/"
    for tag, folder in (("visual", "meshes/"), ("collision", "collision/")):
        meshes = [m.get("filename", "") for element in root.iter(tag) for m in element.iter("mesh")]
        assert meshes, tag
        assert all(m.startswith(prefix + folder) for m in meshes), (tag, meshes[:3])
        assert all((CAD_URDF.parent / m.removeprefix(prefix)).is_file() for m in meshes), tag


def test_nothing_saved_keeps_the_cads_limits():
    cad = limits(CAD_URDF.read_text())
    out = limits(make_urdf.ros_urdf(CAD_URDF.read_text(), settings.defaults()))
    assert out.keys() == cad.keys()
    for name, ends in cad.items():
        assert out[name] == pytest.approx(ends), name


def test_saved_limits_go_through_the_joints_urdf_mapping():
    saved = (settings.defaults()
             .with_joint("elbow_pitch", min_deg=-60.0, max_deg=80.0, urdf_offset_deg=90.0, urdf_direction=-1)
             .with_joint("base_yaw", min_deg=-170.0, max_deg=175.0, urdf_offset_deg=2.0, urdf_direction=1))
    out = limits(make_urdf.ros_urdf(CAD_URDF.read_text(), saved))
    # direction -1: the saved max (80) is the URDF's lower end, 90 - 80 = 10; the min (-60) its upper, 90 + 60 = 150
    assert out["elbow_pitch"] == pytest.approx((math.radians(10.0), math.radians(150.0)), abs=1e-6)
    assert out["base_yaw"] == pytest.approx((math.radians(-168.0), math.radians(177.0)), abs=1e-6)


def test_a_side_not_saved_keeps_the_cads_limit_there():
    cad = limits(CAD_URDF.read_text())
    saved = settings.defaults().with_joint("wrist_pitch", max_deg=20.0)
    out = limits(make_urdf.ros_urdf(CAD_URDF.read_text(), saved))
    assert out["wrist_pitch"] == pytest.approx((cad["wrist_pitch"][0], math.radians(20.0)), abs=1e-6)


def test_the_jaws_and_every_joint_the_settings_do_not_know_are_untouched():
    cad = limits(CAD_URDF.read_text())
    saved = settings.defaults()
    for name in saved.joints:
        saved = saved.with_joint(name, min_deg=-10.0, max_deg=10.0)
    out = limits(make_urdf.ros_urdf(CAD_URDF.read_text(), saved))
    assert out.keys() == cad.keys()
    for name in cad.keys() - saved.joints.keys():
        assert out[name] == pytest.approx(cad[name]), name


def test_main_writes_the_file_from_paths(tmp_path):
    saved_path = tmp_path / "arm_settings.json"
    saved_path.write_text(settings.to_json(settings.defaults().with_joint("wrist_roll", min_deg=-90.0, max_deg=90.0)))
    out = tmp_path / "out" / "arm.urdf"
    assert make_urdf.main([str(CAD_URDF), str(saved_path), str(out)]) == 0
    text = out.read_text()
    assert "Written at build by arm_description/scripts/make_urdf.py" in text
    assert ET.fromstring(text).get("name") == ET.fromstring(CAD_URDF.read_text()).get("name")
