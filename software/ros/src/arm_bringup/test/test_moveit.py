"""MoveIt headless on each hardware its launch switches between (the user's choices, software/ros/plan.md steps 2, 3,
4.1 to 4.3): moveit.launch.py hardware:=mock (ros2_control's mock hardware, the fake arm), hardware:=echo (the arm's
own C++ plugin, arm_hardware's EchoSystem) and hardware:=sim (the arm in MuJoCo, arm_mujoco's MuJoCoSystem), each
launched with no window on a ROS domain of its own, discovery on this machine only; then from here - the arm starts
homed, the table is in the scene, pick_ik finds joints for a pose, a planned move runs to its goal, and the hardware
ros2_control runs is the description's. And a hardware the launch does not have is refused before anything starts.
Needs the colcon build: `pixi run check-all` builds first."""

from __future__ import annotations

import math
import os
import random
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState

ROS = Path(__file__).resolve().parents[3]          # software/ros
INSTALL = ROS / "install"
SHARE = INSTALL / "arm_description" / "share" / "arm_description"
ARM = ["base_yaw", "shoulder_pitch", "elbow_pitch", "forearm_roll", "wrist_pitch", "wrist_roll"]
# the move: from the homed pose, a turn of the base, the elbow and the wrist - inside every saved limit
STEP = {"base_yaw": 0.3, "elbow_pitch": 0.2, "wrist_pitch": -0.2}
UP_S = 120.0
LAUNCH = "ros2 launch arm_bringup moveit.launch.py"
# each hardware: its launch arguments, with no window; how near the homed pose it starts (the sim's under gravity: its
# servos are stiff, not rigid - arm_mujoco/test/test_mujoco_system.cpp)
ARMS = {
    "mock": ("hardware:=mock rviz:=false", 1e-3),
    "echo": ("hardware:=echo rviz:=false", 1e-3),
    "sim": ("hardware:=sim rviz:=false viewer:=false", 3e-3),
}
# the plugin each hardware's ros2_control block names (arm_description's arm.urdf.xacro)
PLUGINS = {
    "mock": "mock_components/GenericSystem",
    "echo": "arm_hardware/EchoSystem",
    "sim": "arm_mujoco/MuJoCoSystem",
}

pytestmark = pytest.mark.skipif(not (INSTALL / "arm_moveit_config").is_dir(),
                                reason="ros/ is not built: `pixi run build` (`pixi run check-all` builds first)")


def homed() -> dict[str, float]:
    for state in ET.parse(SHARE / "srdf" / "arm.srdf").getroot().iter("group_state"):
        if state.get("name") == "homed":
            return {j.get("name", ""): float(j.get("value", "nan")) for j in state.iter("joint")}
    raise AssertionError('the built SRDF has no "homed" state')


class Ros:
    """rclpy in this process on the launch's domain: a node, its executor, waits that spin it."""

    def __init__(self, domain: int) -> None:
        rclpy.init(domain_id=domain)
        self.node = rclpy.create_node("moveit_test")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.joints: dict[str, float] = {}
        self.node.create_subscription(JointState, "joint_states", self._joint_state, 10)

    def _joint_state(self, msg: JointState) -> None:
        self.joints.update(zip(msg.name, msg.position, strict=True))

    def result(self, future, timeout: float):
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        assert future.done(), f"no answer in {timeout:g} s"
        return future.result()

    def until(self, check, timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if check():
                return
            self.executor.spin_once(timeout_sec=0.1)
        raise AssertionError(f"{what}: not within {timeout:g} s")

    def service(self, kind, name: str, request, timeout: float = 30.0):
        client = self.node.create_client(kind, name)
        assert client.wait_for_service(timeout_sec=timeout), f"no {name}"
        return self.result(client.call_async(request), timeout)

    def close(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture(scope="module", params=list(ARMS))
def moveit(request, tmp_path_factory):
    """The arm's launch, headless, in a process group of its own (Ctrl+C reaches it), its output in a file (a full pipe
    would stall it); stopped however the tests end."""
    launch_args, near = ARMS[request.param]
    domain = random.randint(60, 99)   # not 0, at most 101 (software/ros/AGENTS.md)
    log = tmp_path_factory.mktemp(request.param) / "launch.log"
    env = os.environ | {"ROS_DOMAIN_ID": str(domain), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    discovery = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"   # this process's rclpy too
    command = f". '{INSTALL}/setup.bash' && exec {LAUNCH} {launch_args}"
    with log.open("w") as out:
        launch = subprocess.Popen(["bash", "-c", command], env=env, stdout=out, stderr=subprocess.STDOUT,
                                  start_new_session=True)
    ros = Ros(domain)
    try:
        client = ActionClient(ros.node, MoveGroup, "move_action")
        if not client.wait_for_server(timeout_sec=UP_S):
            pytest.fail(f"move_group did not come up in {UP_S:g} s:\n{log.read_text()[-4000:]}")
        ros.until(lambda: all(n in ros.joints for n in ARM), 30.0, "joint states")
        # the arm's trajectory controller, where MoveIt sends a plan: it comes up after move_group, later still on the
        # sim (its plugin loads the arm's meshes first) - a move sent before it is refused
        controller = ActionClient(ros.node, FollowJointTrajectory, "arm_controller/follow_joint_trajectory")
        if not controller.wait_for_server(timeout_sec=UP_S):
            pytest.fail(f"the arm's trajectory controller did not come up in {UP_S:g} s:\n{log.read_text()[-4000:]}")
        yield ros, client, log, near
    finally:
        ros.close()
        if discovery is None:
            os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
        else:
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = discovery
        for sig, wait in ((signal.SIGINT, 30), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
            try:
                os.killpg(launch.pid, sig)
                launch.wait(timeout=wait)
                break
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue


def test_the_arm_starts_homed(moveit):
    ros, _, _, near = moveit
    for name, value in homed().items():
        assert ros.joints[name] == pytest.approx(value, abs=near), name


def test_the_table_is_in_the_planning_scene(moveit):
    ros, _, _, _ = moveit
    request = GetPlanningScene.Request()
    request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES

    def has_table() -> bool:
        scene = ros.service(GetPlanningScene, "get_planning_scene", request).scene
        return any(o.id == "table" for o in scene.world.collision_objects)

    ros.until(has_table, 30.0, "the table in the scene")


def target() -> dict[str, float]:
    start = homed()
    return {name: start[name] + STEP.get(name, 0.0) for name in ARM}


def test_pick_ik_finds_joints_for_a_reachable_pose(moveit):
    ros, _, _, _ = moveit
    goal = target()
    fk = GetPositionFK.Request()
    fk.header.frame_id = "world"
    fk.fk_link_names = ["tool0"]
    fk.robot_state = RobotState()
    fk.robot_state.joint_state.name = ARM
    fk.robot_state.joint_state.position = [goal[n] for n in ARM]
    pose = ros.service(GetPositionFK, "compute_fk", fk).pose_stamped[0]
    ik = GetPositionIK.Request()
    ik.ik_request.group_name = "arm"
    ik.ik_request.ik_link_name = "tool0"
    ik.ik_request.pose_stamped = pose
    ik.ik_request.avoid_collisions = True
    ik.ik_request.timeout.sec = 2
    answer = ros.service(GetPositionIK, "compute_ik", ik)
    assert answer.error_code.val == MoveItErrorCodes.SUCCESS, f"pick_ik: error {answer.error_code.val}"
    fk.robot_state = answer.solution
    reached = ros.service(GetPositionFK, "compute_fk", fk).pose_stamped[0].pose.position
    want = pose.pose.position
    assert math.dist((reached.x, reached.y, reached.z), (want.x, want.y, want.z)) < 0.002   # metres


def test_a_planned_move_runs_to_its_goal(moveit):
    ros, client, log, _ = moveit
    goal = target()
    request = MoveGroup.Goal()
    request.request.group_name = "arm"
    request.request.num_planning_attempts = 3
    request.request.allowed_planning_time = 10.0
    request.request.max_velocity_scaling_factor = 1.0
    request.request.max_acceleration_scaling_factor = 1.0
    constraints = Constraints()
    for name in ARM:
        joint = JointConstraint()
        joint.joint_name = name
        joint.position = goal[name]
        joint.tolerance_above = joint.tolerance_below = 0.005
        joint.weight = 1.0
        constraints.joint_constraints.append(joint)
    request.request.goal_constraints = [constraints]
    request.planning_options.plan_only = False
    handle = ros.result(client.send_goal_async(request), 30.0)
    assert handle.accepted
    result = ros.result(handle.get_result_async(), 90.0).result
    assert result.error_code.val == MoveItErrorCodes.SUCCESS, (
        f"MoveIt: error {result.error_code.val}\n{log.read_text()[-3000:]}")
    ros.until(lambda: all(abs(ros.joints[n] - goal[n]) < 0.02 for n in ARM), 10.0, "the arm at its goal")


def test_the_hardware_running_is_the_descriptions_ros2_control_block(moveit, request):
    """ros2_control runs the block arm.urdf.xacro made for the switch - its plugin, active, each arm joint commanded by
    position (the jaws read only)."""
    hardware = request.node.callspec.params["moveit"]
    ros = moveit[0]
    reply = ros.service(ListHardwareComponents, "controller_manager/list_hardware_components",
                        ListHardwareComponents.Request())
    assert [(c.name, c.plugin_name, c.state.label) for c in reply.component] == [("arm", PLUGINS[hardware], "active")]
    assert sorted(i.name for i in reply.component[0].command_interfaces) == sorted(f"{n}/position" for n in ARM)


def test_a_hardware_the_launch_does_not_have_is_refused():
    """hardware:=real is step 4.5's: until then the launch refuses it, before it starts anything."""
    env = os.environ | {"ROS_DOMAIN_ID": str(random.randint(60, 99)), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    run = subprocess.run(["bash", "-c", f". '{INSTALL}/setup.bash' && exec {LAUNCH} hardware:=real rviz:=false"],
                         check=False, env=env, capture_output=True, text=True, timeout=60, start_new_session=True)
    assert run.returncode != 0
    assert 'provided value "real" is not valid' in run.stdout + run.stderr
