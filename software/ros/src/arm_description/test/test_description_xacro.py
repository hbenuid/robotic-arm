"""arm.urdf.xacro: the built arm.urdf with a ros2_control block that follows the launch's hardware switch -
hardware:=mock (ros2_control's mock hardware), hardware:=echo (the arm's own EchoSystem), hardware:=sim (arm_mujoco's
MuJoCoSystem, given arm.xml and the table) and hardware:=real (arm_hardware's MksServoSystem, given its port, its stops
and each joint's numbers) driving the arm joints from the SRDF's "homed" pose, the jaws read only at "open". Runs xacro
on the colcon build, as the launch does: `pixi run check-all` builds first. The real arm's numbers come from the default
settings and a homing record of the test's own, never the arm's saved file."""

from __future__ import annotations

import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

from arm_driver import real_arm
from arm_driver.scene import TABLE_GAP_M
from robotic_arm import config, homing, settings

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


@pytest.fixture
def real(tmp_path) -> tuple[str, ...]:
    """hardware:=real's arguments, as the launch gives them: each joint's numbers from the default settings and a
    record of every joint homed."""
    record = {j.name: homing.Homed(j.can_id or 0, j.sign, 0, 100 * (j.can_id or 0), "test", "now")
              for j in config.JOINTS}
    real_arm.write_numbers(tmp_path / "numbers.yaml", real_arm.joint_numbers(settings.defaults(), record))
    return ("hardware:=real", "port:=/dev/cu.test", f"joint_params_file:={tmp_path / 'numbers.yaml'}",
            f"last_counts_file:={tmp_path / 'last.txt'}")


def made(hardware: str, real_args: tuple[str, ...]) -> ET.Element:
    return xacro(*real_args) if hardware == "real" else xacro(f"hardware:={hardware}")


def pose_joints(state: str) -> list[str]:
    """The joints of the built SRDF's group state `state` ("homed": the arm group's, "open": the gripper's)."""
    found = next(s for s in ET.parse(SHARE / "srdf" / "arm.srdf").getroot().iter("group_state")
                 if s.get("name") == state)
    return [j.get("name", "") for j in found.iter("joint")]


def start(joint: ET.Element) -> float:
    value = joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
    assert value is not None, joint.get("name")
    return float(value)


@pytest.mark.parametrize(("hardware", "plugin", "rate"), [("mock", "mock_components/GenericSystem", "100"),
                                                          ("echo", "arm_hardware/EchoSystem", "100"),
                                                          ("sim", "arm_mujoco/MuJoCoSystem", "100"),
                                                          ("real", "arm_hardware/MksServoSystem", "50")])
def test_the_hardware_drives_the_arm_joints_from_the_homed_pose(hardware: str, plugin: str, rate: str, real):
    block = made(hardware, real).findall("ros2_control")
    assert len(block) == 1
    assert block[0].findtext("hardware/plugin") == plugin
    # read and written as often as the controller manager runs (ros2_controllers.yaml), the real arm 50 a second
    assert block[0].get("rw_rate") == rate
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


def test_the_real_arm_is_given_its_port_its_stops_and_each_joints_numbers(real, tmp_path):
    block = xacro(*real).find("ros2_control")
    assert block is not None
    params = {p.get("name"): p.text or "" for p in block.findall("hardware/param")}
    assert params["port"] == "/dev/cu.test"
    assert int(params["heartbeat_ms"]) == real_arm.HEARTBEAT_MS   # the user's 250 ms
    assert int(params["match_counts"]) == homing.MATCH_COUNTS     # robotic_arm's homing rule
    assert params["last_counts_file"] == str(tmp_path / "last.txt")
    numbers = yaml.safe_load((tmp_path / "numbers.yaml").read_text())
    for joint in block.findall("joint"):
        given = {p.get("name"): p.text or "" for p in joint.findall("param")}
        name = joint.get("name", "")
        if name in numbers:
            assert {k: float(v) for k, v in given.items()} == pytest.approx(numbers[name]), name
        else:
            assert not given, name   # the jaws: no board


def test_the_xacro_is_the_built_urdf_plus_the_block(real):
    plain = ET.parse(SHARE / "urdf" / "arm.urdf").getroot()
    for hardware in ("mock", "echo", "sim", "real"):
        whole = made(hardware, real)
        assert whole.get("name") == plain.get("name")
        for tag in ("link", "joint"):
            assert [e.get("name") for e in whole.findall(tag)] == [e.get("name") for e in plain.findall(tag)], tag
