"""The sim node itself, in this process, with no window: its trajectory action run to the end, cancelled, refused, and
cut short by the sim closing - which must end the move and let the node close (a window closed mid-move once left
it waiting for ever). On a ROS domain of its own; the description share from the repo's files, the homed pose from
the default settings - never the arm's saved file, never the colcon build."""

from __future__ import annotations

import math
import random
import threading
import time
import xml.etree.ElementTree as ET

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_driver import angles, sim
from robotic_arm import kinematics, settings

WAIT_S = 10.0


class Window:
    """Stands in for MuJoCo's viewer: open until `close()`."""

    def __init__(self) -> None:
        self.open = True

    def is_running(self) -> bool:
        return self.open

    def sync(self) -> None:
        pass

    def close(self) -> None:
        self.open = False


def homed_srdf() -> str:
    """The repo's SRDF with the "homed" state arm_description's build adds (here from the default settings)."""
    root = ET.fromstring(kinematics.URDF.with_suffix(".srdf").read_text())
    state = ET.SubElement(root, "group_state", name="homed", group="arm")
    for name, deg in angles.home_urdf_deg(settings.defaults()).items():
        ET.SubElement(state, "joint", name=name, value=repr(math.radians(deg)))
    return ET.tostring(root, encoding="unicode")


@pytest.fixture
def running(monkeypatch, tmp_path):
    """The node on a domain of its own, its physics and its action served in threads, a client beside it; yields
    (node, action client, window) and closes it all however the test ends."""
    share = tmp_path / "share"
    (share / "urdf").mkdir(parents=True)
    (share / "srdf").mkdir()
    (share / "urdf" / "arm.urdf").write_text(kinematics.URDF.read_text())
    (share / "srdf" / "arm.srdf").write_text(homed_srdf())
    for name in ("arm.xml", "meshes", "collision"):        # arm.xml names its meshes relative to itself
        (share / name).symlink_to(kinematics.URDF.parent / name)
    monkeypatch.setattr(sim, "get_package_share_directory", lambda _name: str(share))
    rclpy.init(domain_id=random.randint(60, 99))   # not 0, at most 101 (software/ros/AGENTS.md)
    node = sim.SimNode(parameter_overrides=[Parameter("viewer", value=False)])
    caller = rclpy.create_node("sim_test")
    client = ActionClient(caller, FollowJointTrajectory, sim.ACTION)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(caller)
    window = Window()
    physics = threading.Thread(target=node.run, args=(window,), daemon=True)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    physics.start()
    spinner.start()
    try:
        assert client.wait_for_server(timeout_sec=WAIT_S), "no action server"
        yield node, client, window
    finally:
        window.close()
        physics.join(timeout=WAIT_S)
        assert executor.shutdown(timeout_sec=sim.SHUTDOWN_S), "the action's threads did not end"
        node.destroy_node()
        caller.destroy_node()
        rclpy.try_shutdown()
        spinner.join(timeout=WAIT_S)


def wait(future, timeout: float = WAIT_S):
    deadline = time.monotonic() + timeout
    while not future.done():
        assert time.monotonic() < deadline, f"no answer in {timeout:g} s"
        time.sleep(0.01)
    return future.result()


def turn_base(node: sim.SimNode, by: float, over_s: float) -> FollowJointTrajectory.Goal:
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ["base_yaw"]
    point = JointTrajectoryPoint()
    point.positions = [node.sim.positions()["base_yaw"] + by]
    point.time_from_start = Duration(sec=int(over_s), nanosec=int(over_s % 1 * 1e9))
    goal.trajectory.points = [point]
    return goal


def test_a_short_move_runs_to_its_end(running):
    node, client, _ = running
    goal = turn_base(node, 0.2, 0.5)
    want = goal.trajectory.points[0].positions[0]
    handle = wait(client.send_goal_async(goal))
    assert handle.accepted
    answer = wait(handle.get_result_async())
    assert answer.status == GoalStatus.STATUS_SUCCEEDED, answer.result.error_string
    assert node.sim.positions()["base_yaw"] == pytest.approx(want, abs=sim.GOAL_TOLERANCE_RAD)


def test_a_cancelled_move_stops_where_it_stands(running):
    node, client, _ = running
    handle = wait(client.send_goal_async(turn_base(node, 1.0, 10.0)))
    time.sleep(1.0)
    wait(handle.cancel_goal_async())
    answer = wait(handle.get_result_async())
    assert answer.status == GoalStatus.STATUS_CANCELED
    stopped = node.sim.positions()["base_yaw"]
    time.sleep(0.5)
    assert node.sim.positions()["base_yaw"] == pytest.approx(stopped, abs=0.005)   # held, not turning on


def test_a_trajectory_for_another_joint_is_refused(running):
    node, client, _ = running
    goal = turn_base(node, 0.1, 1.0)
    goal.trajectory.joint_names = ["jaw_a"]
    assert not wait(client.send_goal_async(goal)).accepted


def test_the_sim_closing_mid_move_aborts_it(running):
    """MuJoCo's window closed while the arm moves: the move ends, aborted, and the node can close."""
    node, client, window = running
    handle = wait(client.send_goal_async(turn_base(node, 1.0, 30.0)))
    assert handle.accepted
    time.sleep(0.5)
    window.close()
    answer = wait(handle.get_result_async(), timeout=2.0)
    assert answer.status == GoalStatus.STATUS_ABORTED
    assert "closed" in answer.result.error_string
    assert node.closing.is_set()
