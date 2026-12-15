"""arm.urdf.xacro: the built arm.urdf with a ros2_control block that follows the launch's hardware switch -
hardware:=mock (ros2_control's mock hardware), hardware:=echo (the arm's own EchoSystem) and hardware:=sim (arm_mujoco's
MuJoCoSystem, given arm.xml and the table) driving the arm joints from the SRDF's "homed" pose, the jaws read only at
"open". Runs xacro on the colcon build, as the launch does: `pixi run check-all` builds first."""

from __future__ import annotations

import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from arm_driver.scene import TABLE_GAP_M

ROS = Path(__file__).resolve().parents[3]          # software/ros
INSTALL = ROS / "install"
SHARE = INSTALL / "arm_description" / "share" / "arm_description"

pytestmark = pytest.mark.skipif(not (SHARE / "urdf" / "arm.urdf.xacro").is_file(),
                                reason="ros/ is not built: `pixi run build` (`pixi run check-all` builds first)")


def xacro(*args: str) -> ET.Element:
    command = f". '{INSTALL}/setup.bash' && exec xacro '{SHARE}/urdf/arm.urdf.xacro' {' '.join(args)}"
    run = subprocess.run(["bash", "-c", command], check=False, capture_output=True, text=True, timeout=60)
    assert run.returncode == 0, run.stderr
    return ET.fromstring(run.stdout)


def pose_joints(state: str) -> list[str]:
    """The joints of the built SRDF's group state `state` ("homed": the arm group's, "open": the gripper's)."""
    found = next(s for s in ET.parse(SHARE / "srdf" / "arm.srdf").getroot().iter("group_state")
                 if s.get("name") == state)
    return [j.get("name", "") for j in found.iter("joint")]


def start(joint: ET.Element) -> float:
    value = joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
    assert value is not None, joint.get("name")
    return float(value)


@pytest.mark.parametrize(("hardware", "plugin"), [("mock", "mock_components/GenericSystem"),
                                                  ("echo", "arm_hardware/EchoSystem"),
                                                  ("sim", "arm_mujoco/MuJoCoSystem")])
def test_the_hardware_drives_the_arm_joints_from_the_homed_pose(hardware: str, plugin: str):
    block = xacro(f"hardware:={hardware}").findall("ros2_control")
    assert len(block) == 1
    assert block[0].findtext("hardware/plugin") == plugin
    joints = {j.get("name"): j for j in block[0].findall("joint")}
    arm, jaws = pose_joints("homed"), pose_joints("open")
    assert list(joints) == arm + jaws
    starts = yaml.safe_load((SHARE / "config" / "initial_positions.yaml").read_text())
    for name in arm:
        assert [c.get("name") for c in joints[name].findall("command_interface")] == ["position"], name
        assert [s.get("name") for s in joints[name].findall("state_interface")] == ["position", "velocity"], name
        assert math.isclose(start(joints[name]), starts[name], abs_tol=1e-9), name
    for name in jaws:
        assert joints[name].find("command_interface") is None, name       # read only: the jaws are fixed
        assert math.isclose(start(joints[name]), starts[name], abs_tol=1e-9), name


def test_the_sim_is_given_arm_xml_and_the_table_where_moveit_has_it():
    params = {p.get("name"): p.text or "" for p in xacro("hardware:=sim").findall("ros2_control/hardware/param")}
    assert params["mjcf"] == str(SHARE / "arm.xml")
    assert float(params["table_gap_m"]) == pytest.approx(TABLE_GAP_M)      # arm_driver/scene.py: MoveIt's table
    assert not xacro("hardware:=mock").findall("ros2_control/hardware/param")


def test_the_xacro_is_the_built_urdf_plus_the_block():
    plain = ET.parse(SHARE / "urdf" / "arm.urdf").getroot()
    for hardware in ("mock", "echo", "sim"):
        made = xacro(f"hardware:={hardware}")
        assert made.get("name") == plain.get("name")
        for tag in ("link", "joint"):
            assert [e.get("name") for e in made.findall(tag)] == [e.get("name") for e in plain.findall(tag)], tag
