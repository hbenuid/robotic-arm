"""The mirror node itself, in this process: a datagram in on its UDP port, a JointState out. On a ROS domain and a
port of the test's own, so a mirror or a dashboard running on this machine neither hears it nor is heard; the jaws
and the home pose from the repo's URDF / SRDF and default settings, never the arm's saved file."""

from __future__ import annotations

import json
import math
import random
import shutil
import socket
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from arm_driver import angles, mirror
from robotic_arm import kinematics, settings


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def ros(monkeypatch, tmp_path):
    """rclpy on a domain of its own, the description share from the repo's files, the arm's default settings."""
    share = tmp_path / "share"
    (share / "urdf").mkdir(parents=True)
    (share / "srdf").mkdir()
    shutil.copy(kinematics.URDF, share / "urdf" / "arm.urdf")
    shutil.copy(kinematics.URDF.with_suffix(".srdf"), share / "srdf" / "arm.srdf")
    monkeypatch.setattr(mirror, "get_package_share_directory", lambda _name: str(share))
    monkeypatch.setattr(mirror.arm_settings, "load", settings.defaults)
    # not 0 (the default every other ROS program here uses), and at most 101: a higher domain's ports can fall in
    # Linux's ephemeral range (ROS's docs on ROS_DOMAIN_ID)
    rclpy.init(domain_id=random.randint(60, 99))
    yield
    rclpy.shutdown()


def test_a_datagram_comes_out_as_joint_states(ros):
    port = free_udp_port()
    node = mirror.MirrorNode(parameter_overrides=[Parameter("port", value=port)])
    listener = rclpy.create_node("listener")
    got: list[JointState] = []
    listener.create_subscription(JointState, "joint_states", got.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(listener)
    joints = {name: {"deg": 0.0, "urdf_deg": 0.0, "t_ns": 1, "homed": True, "referenced": True, "online": True}
              for name in angles.ARM_JOINTS}
    joints["elbow_pitch"] |= {"urdf_deg": 33.0, "t_ns": 1_700_000_000_123_000_000}
    datagram = json.dumps({"v": angles.STREAM_VERSION, "t_ns": 0, "simulated": True, "joints": joints}).encode()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline and not any(
                    m.position[list(m.name).index("elbow_pitch")] != 0.0 for m in got):
                sender.sendto(datagram, ("127.0.0.1", port))
                executor.spin_once(timeout_sec=0.05)
        moved = [m for m in got if m.position[list(m.name).index("elbow_pitch")] != 0.0]
        assert moved, f"no JointState with the datagram's angle among {len(got)}"
        msg = moved[0]
        assert list(msg.name) == [*angles.ARM_JOINTS, "jaw_a", "jaw_b"]
        assert msg.position[list(msg.name).index("elbow_pitch")] == pytest.approx(math.radians(33.0))
        assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (1_700_000_000, 123_000_000)   # the reading's time
    finally:
        executor.shutdown()
        node.destroy_node()
        listener.destroy_node()


def test_a_port_another_program_holds_is_said_plainly(ros):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as taken:
        taken.bind(("127.0.0.1", 0))
        port = taken.getsockname()[1]
        with pytest.raises(SystemExit, match="another program has it"):
            mirror.MirrorNode(parameter_overrides=[Parameter("port", value=port)])
