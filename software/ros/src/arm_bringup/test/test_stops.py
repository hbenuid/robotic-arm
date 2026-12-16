"""The stops while ROS drives the real arm (the user's choices, software/ros/plan.md step 4.5), each on its own launch
of moveit.launch.py hardware:=real behind arm_driver's fake CANable, each in the middle of a move of the base:

- the STOP window's request (arm_driver's stop.Stopper, as its button sends it): the arm's hardware switched off, F7
  to every board, the arm halted short of its goal;
- Ctrl+C: the launch ends with F7 to every board, and the encoders' last readings in the homing record - where each
  board stands - so the dashboard started next finds the homing holds;
- a frozen computer (the control node stopped dead, SIGSTOP): the boards' own heartbeat halts every one of them within
  its 250 ms;
- a joint that stops following (its board deaf to moves): the trajectory controller aborts the move once it falls
  behind its path (ros2_controllers.yaml's constraints).

The fake boards are robotic_arm's, in this process: the tests read what each one received and how it moves. Needs the
colcon build: `pixi run check-all` builds first."""

from __future__ import annotations

import os
import signal
import time

import pytest
from builtin_interfaces.msg import Duration
from conftest import ARM, INSTALL, UP_S, Launch, Ros, domain
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_driver import stop
from arm_driver.fake_canable import FakeCanable
from robotic_arm import homing

TURN = 0.5      # rad of base_yaw the move turns
MOVE_S = 4.0    # over this long
BASE = 1        # base_yaw's board

pytestmark = pytest.mark.skipif(not (INSTALL / "arm_hardware").is_dir(),
                                reason="ros/ is not built: `pixi run build` (`pixi run check-all` builds first)")


@pytest.fixture
def driven(tmp_path):
    """The real arm's launch on the fake CANable, headless and with no STOP window, its trajectory controller up."""
    record = tmp_path / "homing.json"
    fake = FakeCanable(record)
    domain_id = domain()
    launch = Launch(f"hardware:=real rviz:=false stop_window:=false port:={fake.path} homing_record:={record}",
                    tmp_path / "launch.log", domain_id)
    ros = Ros(domain_id)
    try:
        controller = ActionClient(ros.node, FollowJointTrajectory, "arm_controller/follow_joint_trajectory")
        if not controller.wait_for_server(timeout_sec=UP_S):
            pytest.fail(f"the arm's trajectory controller did not come up in {UP_S:g} s:\n{launch.tail()}")
        ros.until(lambda: all(n in ros.joints for n in ARM), 30.0, "joint states")
        # its action server is there once it is configured, before it is active: a goal sent between "succeeds" at
        # once and moves nothing

        def active() -> bool:
            reply = ros.service(ListControllers, "controller_manager/list_controllers", ListControllers.Request())
            return any(c.name == "arm_controller" and c.state == "active" for c in reply.controller)

        ros.until(active, 30.0, "arm_controller active")
        yield ros, controller, fake, launch, record
    finally:
        ros.close()
        launch.close()
        fake.close()


def turn_the_base(ros: Ros, controller: ActionClient, turn: float = TURN, seconds: float = MOVE_S):
    """A smooth turn of base_yaw, the rest held: returns the goal's handle once it is accepted."""
    start = dict(ros.joints)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ARM
    steps = 40
    for i in range(1, steps + 1):
        t = seconds * i / steps
        s = t / seconds
        point = JointTrajectoryPoint()
        point.positions = [start[n] + (turn * (3 * s**2 - 2 * s**3) if n == "base_yaw" else 0.0) for n in ARM]
        point.time_from_start = Duration(sec=int(t), nanosec=round((t % 1) * 1e9))
        goal.trajectory.points.append(point)
    handle = ros.result(controller.send_goal_async(goal), 10.0)
    assert handle.accepted
    return handle, start


def stops(fake: FakeCanable) -> dict[int, int]:
    return {can_id: sum(1 for data in fake.boards.sent_to(can_id) if data[0] == 0xF7) for can_id in fake.boards.boards}


def at_rest(fake: FakeCanable) -> bool:
    return all(board.velocity == 0.0 for board in fake.boards.boards.values())


def test_the_stop_windows_request_stops_every_board(driven):
    ros, controller, fake, _, _ = driven
    _, start = turn_the_base(ros, controller)
    ros.spin_for(1.5)   # under way
    before = stops(fake)
    answers: list[tuple[bool, str]] = []
    stopper = stop.Stopper(ros.node, lambda stopped, text: answers.append((stopped, text)))
    ros.until(stopper.client.service_is_ready, 10.0, "the controller manager's service")
    stopper.stop()
    ros.until(lambda: bool(answers), 10.0, "the stop's answer")
    assert answers[0][0], answers[0][1]
    assert {i: n - before[i] for i, n in stops(fake).items()} == dict.fromkeys(fake.boards.boards, 1)
    assert at_rest(fake)
    reply = ros.service(ListHardwareComponents, "controller_manager/list_hardware_components",
                        ListHardwareComponents.Request())
    assert [(c.name, c.state.label) for c in reply.component] == [("arm", "inactive")]
    ros.spin_for(0.5)
    turned = ros.joints["base_yaw"] - start["base_yaw"]
    assert 0.02 < turned < TURN - 0.05   # halted on its way


def test_ctrl_c_stops_every_board_and_keeps_the_homing(driven):
    ros, controller, fake, launch, record = driven
    first = homing.load(record)["base_yaw"].counts
    turn_the_base(ros, controller)
    ros.spin_for(1.5)
    before = stops(fake)
    launch.interrupt()
    assert {i: n - before[i] for i, n in stops(fake).items()} == dict.fromkeys(fake.boards.boards, 1)
    assert at_rest(fake)
    kept = homing.load(record)
    for name, entry in kept.items():   # each board's last reading, where it stands: the homing holds for the next
        board = fake.boards.boards[entry.can_id]
        assert abs(entry.counts - (board.position + board.encoder_offset)) <= homing.MATCH_COUNTS, name
    assert kept["base_yaw"].counts != first   # it turned, and the record knows


def test_a_frozen_computer_trips_every_boards_heartbeat(driven):
    ros, controller, fake, launch, _ = driven
    turn_the_base(ros, controller)
    ros.spin_for(1.5)
    assert not at_rest(fake)   # the base is turning
    control = launch.pid_of("ros2_control_node")
    os.kill(control, signal.SIGSTOP)   # frozen: no frame reaches a board any more
    try:
        time.sleep(0.6)
        boards = fake.boards.boards.values()
        assert all(board.heartbeat_tripped for board in boards)
        assert at_rest(fake)
        where = {board.can_id: board.position for board in boards}
        time.sleep(0.3)
        assert {board.can_id: board.position for board in boards} == where   # and it stays so
    finally:
        os.kill(control, signal.SIGCONT)


def test_a_joint_that_stops_following_aborts_the_move(driven):
    ros, controller, fake, _, _ = driven
    fake.boards.boards[BASE].ignore[0xF5] = 1_000_000   # deaf to every move: it stays where it is
    handle, start = turn_the_base(ros, controller, seconds=2.0)
    result = ros.result(handle.get_result_async(), 20.0).result
    assert result.error_code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, result.error_string
    ros.spin_for(0.3)
    assert abs(ros.joints["base_yaw"] - start["base_yaw"]) < 0.01   # it never left: the plan went on without it
