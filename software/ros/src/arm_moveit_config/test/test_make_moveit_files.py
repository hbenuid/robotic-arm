"""make_moveit_files.py: MoveIt's joint limits from the saved speeds and ramps, and the fake arm's URDF - mock hardware
from the homed pose, the jaws held open. On the repo's own URDF / SRDF made ROS's here; the settings are the test's."""

from __future__ import annotations

import importlib.util
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from robotic_arm import config, kinematics, settings

PACKAGES = Path(__file__).resolve().parents[2]


def load(package: str, script: str):
    spec = importlib.util.spec_from_file_location(script, PACKAGES / package / "scripts" / f"{script}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


make_moveit_files = load("arm_moveit_config", "make_moveit_files")
make_urdf = load("arm_description", "make_urdf")
make_srdf = load("arm_description", "make_srdf")
SAVED = (settings.defaults()
         .with_joint("elbow_pitch", speed_dps=12.0, acc=1, urdf_offset_deg=89.41, urdf_direction=-1)
         .with_joint("base_yaw", speed_dps=20.0, acc=0))
URDF = make_urdf.ros_urdf(kinematics.URDF.read_text(), SAVED)
SRDF = make_srdf.ros_srdf(kinematics.URDF.with_suffix(".srdf").read_text(), SAVED)


def test_joint_limits_are_each_joints_saved_speed_and_ramp():
    limits = yaml.safe_load(make_moveit_files.joint_limits_yaml(SAVED))["joint_limits"]
    assert list(limits) == [j.name for j in config.JOINTS]
    elbow = next(j for j in config.JOINTS if j.name == "elbow_pitch")
    assert limits["elbow_pitch"]["max_velocity"] == pytest.approx(math.radians(12.0), abs=1e-6)
    assert limits["elbow_pitch"]["max_acceleration"] == pytest.approx(
        math.radians(settings.ramp_dps2(elbow, 1)), abs=1e-6)
    assert limits["base_yaw"]["has_acceleration_limits"] is False     # acc 0: no ramp, MoveIt's default
    assert all(v["has_velocity_limits"] for v in limits.values())


def start(joint: ET.Element) -> float:
    """A ros2_control joint's initial position."""
    value = joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
    assert value is not None, joint.get("name")
    return float(value)


def test_the_fake_arm_is_mock_hardware_from_the_homed_pose_with_the_jaws_open():
    root = ET.fromstring(make_moveit_files.fake_urdf(URDF, SRDF))
    block = root.find("ros2_control")
    assert block is not None
    assert block.findtext("hardware/plugin") == "mock_components/GenericSystem"
    joints = {j.get("name"): j for j in block.findall("joint")}
    homed = make_moveit_files.group_state(SRDF, "homed")
    assert [n for n in joints if n in homed] == list(homed)
    for name, value in homed.items():
        assert [c.get("name") for c in joints[name].findall("command_interface")] == ["position"]
        assert start(joints[name]) == pytest.approx(value, abs=1e-6)
    assert math.isclose(start(joints["elbow_pitch"]), math.radians(89.41), abs_tol=1e-6)
    jaw = joints["jaw_a"]
    assert jaw.find("command_interface") is None                       # read only: the jaws are fixed
    assert start(jaw) == pytest.approx(make_moveit_files.group_state(SRDF, "open")["jaw_a"])


def test_the_fake_urdf_is_the_ros_urdf_plus_the_block():
    plain = ET.fromstring(URDF)
    fake = ET.fromstring(make_moveit_files.fake_urdf(URDF, SRDF))
    for tag in ("link", "joint"):
        assert [e.get("name") for e in fake.findall(tag)] == [e.get("name") for e in plain.findall(tag)], tag
