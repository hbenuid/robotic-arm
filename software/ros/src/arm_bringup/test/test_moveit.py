"""MoveIt headless on each hardware its launch switches between (the user's choices, software/ros/plan.md steps 2, 3,
4.1 to 4.5): moveit.launch.py hardware:=mock (ros2_control's mock hardware, the fake arm), hardware:=echo (the arm's
own C++ plugin, arm_hardware's EchoSystem), hardware:=sim (the arm in MuJoCo, arm_mujoco's MuJoCoSystem) and
hardware:=real (the real arm's plugin, arm_hardware's MksServoSystem) on arm_driver's fake CANable - the plugin and its
C++ library as on the arm, robotic_arm's simulated boards behind a pseudo-terminal, homed by a record of the run's own
-, each launched with no window on a ROS domain of its own, discovery on this machine only; then from here - the arm
starts homed, the table is in the scene, pick_ik finds joints for a pose, a planned move runs to its goal, and the
hardware ros2_control runs is the description's. And a hardware the launch does not have is refused before anything
starts. Needs the colcon build: `pixi run check-all` builds first. The stops on the real arm's plugin:
test_stops.py."""

from __future__ import annotations

import math
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest
from conftest import ARM, INSTALL, LAUNCH, SHARE, UP_S, Launch, Ros, domain, report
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

from arm_driver.fake_canable import FakeCanable

# the move: from the homed pose, a turn of the base, the elbow and the wrist - inside every saved limit
STEP = {"base_yaw": 0.3, "elbow_pitch": 0.2, "wrist_pitch": -0.2}
# each hardware: its launch arguments, with no window; how near the homed pose it starts (the sim's under gravity: its
# servos are stiff, not rigid - arm_mujoco/test/test_mujoco_system.cpp; the fake boards' within a count)
ARMS = {
    "mock": ("hardware:=mock rviz:=false", 1e-3),
    "echo": ("hardware:=echo rviz:=false", 1e-3),
    "sim": ("hardware:=sim rviz:=false viewer:=false", 3e-3),
    "real": ("hardware:=real rviz:=false stop_window:=false", 1e-3),   # + the fake CANable's port and record
}
# the plugin each hardware's ros2_control block names (arm_description's arm.urdf.xacro)
PLUGINS = {
    "mock": "mock_components/GenericSystem",
    "echo": "arm_hardware/EchoSystem",
    "sim": "arm_mujoco/MuJoCoSystem",
    "real": "arm_hardware/MksServoSystem",
}

pytestmark = pytest.mark.skipif(not (INSTALL / "arm_moveit_config").is_dir(),
                                reason="ros/ is not built: `pixi run build` (`pixi run check-all` builds first)")


def homed() -> dict[str, float]:
    for state in ET.parse(SHARE / "srdf" / "arm.srdf").getroot().iter("group_state"):
        if state.get("name") == "homed":
            return {j.get("name", ""): float(j.get("value", "nan")) for j in state.iter("joint")}
    raise AssertionError('the built SRDF has no "homed" state')


@pytest.fixture(scope="module", params=list(ARMS))
def moveit(request, tmp_path_factory):
    """The arm's launch, headless, stopped however the tests end (conftest.Launch); for hardware:=real, the fake
    CANable behind it - on the arm's saved settings, as the launch reads them -, which goes after the launch."""
    launch_args, near = ARMS[request.param]
    run = tmp_path_factory.mktemp(request.param)
    fake = None
    if request.param == "real":
        fake = FakeCanable(run / "homing.json")
        launch_args += f" port:={fake.path} homing_record:={run / 'homing.json'}"
    domain_id = domain()
    launch = Launch(launch_args, run / "launch.log", domain_id)
    ros = Ros(domain_id)
    try:
        client = ActionClient(ros.node, MoveGroup, "move_action")
        if not client.wait_for_server(timeout_sec=UP_S):
            pytest.fail(f"move_group did not come up in {UP_S:g} s:\n{launch.tail()}")
        try:
            ros.until(lambda: all(n in ros.joints for n in ARM), 30.0, "joint states")
        except AssertionError as e:
            pytest.fail(f"{e}:\n{launch.tail()}")
        # the arm's trajectory controller, where MoveIt sends a plan: it comes up after move_group, later still on the
        # sim (its plugin loads the arm's meshes first) - a move sent before it is refused
        controller = ActionClient(ros.node, FollowJointTrajectory, "arm_controller/follow_joint_trajectory")
        if not controller.wait_for_server(timeout_sec=UP_S):
            pytest.fail(f"the arm's trajectory controller did not come up in {UP_S:g} s:\n{launch.tail()}")
        yield ros, client, launch.log, near
    finally:
        ros.close()
        launch.close()
        if fake is not None:
            fake.close()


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
        f"MoveIt: error {result.error_code.val}\n{report(log)}")
    ros.until(lambda: all(abs(ros.joints[n] - goal[n]) < 0.02 for n in ARM), 10.0, "the arm at its goal")


def test_the_hardware_running_is_the_descriptions_ros2_control_block(moveit, request):
    """ros2_control runs the block arm.urdf.xacro made for the switch - its plugin, active, each arm joint commanded by
    position (the jaws read only)."""
    hardware = request.node.callspec.params["moveit"]
    ros, _, log, _ = moveit
    reply = ros.service(ListHardwareComponents, "controller_manager/list_hardware_components",
                        ListHardwareComponents.Request())
    running = [(c.name, c.plugin_name, c.state.label) for c in reply.component]
    assert running == [("arm", PLUGINS[hardware], "active")], f"{running}\n{report(log)}"
    assert sorted(i.name for i in reply.component[0].command_interfaces) == sorted(f"{n}/position" for n in ARM)


def test_a_hardware_the_launch_does_not_have_is_refused():
    """An unknown hardware is refused before anything starts."""
    env = os.environ | {"ROS_DOMAIN_ID": str(domain()), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    run = subprocess.run(["bash", "-c", f". '{INSTALL}/setup.bash' && exec {LAUNCH} hardware:=moon rviz:=false"],
                         check=False, env=env, capture_output=True, text=True, timeout=60, start_new_session=True)
    assert run.returncode != 0
    assert 'provided value "moon" is not valid' in run.stdout + run.stderr
