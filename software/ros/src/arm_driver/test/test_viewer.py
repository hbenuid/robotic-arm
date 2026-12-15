"""The sim's window: the scene it draws (the arm on the table where MoveIt's stands, nothing driven), the pose it
takes from joint positions (jaw_b following jaw_a), and the node in this process with a stand-in window - a joint state
published reaches the drawing. On a ROS domain of its own; the description share from the repo's files, the homed pose
from the default settings - never the arm's saved file, never the colcon build."""

from __future__ import annotations

import contextlib
import math
import random
import time
import xml.etree.ElementTree as ET

import mujoco
import pytest
import rclpy
from sensor_msgs.msg import JointState

from arm_driver import angles, viewer
from arm_driver.scene import TABLE_GAP_M
from robotic_arm import kinematics, settings

MJCF = kinematics.URDF.with_suffix(".xml")
WAIT_S = 10.0


class Window:
    """Stands in for MuJoCo's viewer: open until `close()`, counting its redraws."""

    def __init__(self) -> None:
        self.open, self.synced = True, 0

    def is_running(self) -> bool:
        return self.open

    def lock(self):
        return contextlib.nullcontext()

    def sync(self) -> None:
        self.synced += 1

    def close(self) -> None:
        self.open = False


def qpos(model: mujoco.MjModel, data: mujoco.MjData, joint: str) -> float:
    return float(data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint)]])


def test_the_scene_is_the_arm_on_the_table_with_nothing_driven():
    model = viewer.scene(MJCF).compile()
    table = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "table")
    assert table >= 0
    assert model.geom_pos[table][2] == pytest.approx(-TABLE_GAP_M)
    assert model.nu == 0                                     # it draws; the plugin drives
    assert {model.joint(i).name for i in range(model.njnt)} >= set(angles.ARM_JOINTS) | {"jaw_a", "jaw_b"}


def test_a_pose_places_the_named_joints_and_jaw_b_follows_jaw_a():
    model = viewer.scene(MJCF).compile()
    data = mujoco.MjData(model)
    viewer.pose(model, data, {"base_yaw": 0.4, "jaw_a": 0.008, "no_such_joint": 1.0})
    assert qpos(model, data, "base_yaw") == pytest.approx(0.4)
    assert qpos(model, data, "jaw_a") == pytest.approx(0.008)
    assert qpos(model, data, "jaw_b") == pytest.approx(-0.008)   # the equality: jaw_b mirrors jaw_a


def homed_srdf() -> str:
    """The repo's SRDF with the "homed" state arm_description's build adds (here from the default settings)."""
    root = ET.fromstring(kinematics.URDF.with_suffix(".srdf").read_text())
    state = ET.SubElement(root, "group_state", name="homed", group="arm")
    for name, deg in angles.home_urdf_deg(settings.defaults()).items():
        ET.SubElement(state, "joint", name=name, value=repr(math.radians(deg)))
    return ET.tostring(root, encoding="unicode")


@pytest.fixture
def node(monkeypatch, tmp_path):
    share = tmp_path / "share"
    (share / "urdf").mkdir(parents=True)
    (share / "srdf").mkdir()
    (share / "urdf" / "arm.urdf").write_text(kinematics.URDF.read_text())
    (share / "srdf" / "arm.srdf").write_text(homed_srdf())
    for name in ("arm.xml", "meshes", "collision"):        # arm.xml names its meshes relative to itself
        (share / name).symlink_to(kinematics.URDF.parent / name)
    monkeypatch.setattr(viewer, "get_package_share_directory", lambda _name: str(share))
    rclpy.init(domain_id=random.randint(60, 99))   # not 0, at most 101 (software/ros/AGENTS.md)
    node = viewer.ViewerNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_before_any_joint_state_the_arm_stands_homed(node):
    window = Window()
    node.draw(window)
    homed = {n: math.radians(d) for n, d in angles.home_urdf_deg(settings.defaults()).items()}
    for name, value in homed.items():
        assert qpos(node.model, node.data, name) == pytest.approx(value), name
    assert window.synced == 1


def test_a_joint_state_published_reaches_the_drawing(node):
    publisher = node.create_publisher(JointState, "joint_states", 10)
    window = Window()
    msg = JointState(name=["base_yaw", "elbow_pitch"], position=[0.25, 1.0])
    deadline = time.monotonic() + WAIT_S
    while qpos(node.model, node.data, "base_yaw") != pytest.approx(0.25):
        assert time.monotonic() < deadline, "the joint state never reached the drawing"
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
        node.draw(window)
    assert qpos(node.model, node.data, "elbow_pitch") == pytest.approx(1.0)


def test_the_window_closing_ends_the_loop(node):
    window = Window()
    window.close()
    viewer.run(node, window)      # returns at once: nothing to draw into
    assert window.synced == 0
