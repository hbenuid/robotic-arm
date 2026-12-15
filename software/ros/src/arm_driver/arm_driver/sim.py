"""The sim node: the arm in MuJoCo (physics.py) as ROS sees an arm - /joint_states, and the arm group's
FollowJointTrajectory action, arm_controller/follow_joint_trajectory, where MoveIt sends its plans (the fake arm's
controller serves it too) - with MuJoCo's viewer (the user's choices, software/ros/plan.md step 3). The arm starts at
the homed pose, the jaws held fully open. Nothing here reaches the boards. Step 4.3 replaces it with a C++
ros2_control plugin, behind the stock controller like the fake arm's mock hardware.

    pixi run sim                    (arm_bringup's moveit.launch.py hardware:=sim: this node, move_group and RViz)
    ros2 launch arm_bringup moveit.launch.py hardware:=sim viewer:=false rviz:=false    (headless: the test's way)

The physics keeps to the clock beside ROS (it falls behind only past MAX_BEHIND_S - a slow machine, a held window -
and then skips the backlog); viewer:=false runs it with no window. On macOS MuJoCo's viewer needs MuJoCo's own
launcher, `mjpython`, which the launch file puts in front of this node. Closing the viewer ends the node, and the
launch with it; a move still running then is aborted (the physics that would finish it has stopped).
"""

from __future__ import annotations

import contextlib
import signal
import threading
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_driver import angles, physics

ACTION = "arm_controller/follow_joint_trajectory"   # arm_moveit_config's moveit_controllers.yaml
STATE_HZ = 100.0            # /joint_states, as the fake arm's joint state broadcaster
FEEDBACK_S = 0.05           # a running goal's feedback, and how often it is checked
GOAL_TOLERANCE_RAD = 0.01   # a joint this near its last point is there, unless the goal names its own tolerance
GOAL_TIME_S = 1.0           # how long past the trajectory's end it may take to get there, unless the goal says
MAX_BEHIND_S = 0.1          # the physics further behind the clock than this skips the backlog
SHUTDOWN_S = 5.0            # how long closing waits for the action's threads (a running move ends in FEEDBACK_S)


def seconds(duration: Duration) -> float:
    return duration.sec + duration.nanosec * 1e-9


class SimNode(Node):
    def __init__(self, **node_options) -> None:
        super().__init__("arm_sim", **node_options)
        self.viewer_on = bool(self.declare_parameter("viewer", True).value)
        share = Path(get_package_share_directory("arm_description"))
        urdf, srdf = (share / "urdf" / "arm.urdf").read_text(), (share / "srdf" / "arm.srdf").read_text()
        self.sim = physics.Sim(share / "arm.xml", angles.named_pose(srdf, "homed") | angles.open_jaws(urdf, srdf))
        self.lock = threading.Lock()           # the physics, between the stepping loop and the action's threads
        self.running: ServerGoalHandle | None = None
        self.closing = threading.Event()       # the physics has stopped: no move can finish any more
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.server = ActionServer(self, FollowJointTrajectory, ACTION, execute_callback=self.execute,
                                   goal_callback=self.check_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f"the arm in MuJoCo at the homed pose; plans to /{ACTION}")

    # --- the physics, in real time ------------------------------------------------------------------------------
    def run(self, viewer=None) -> None:
        """Step the physics with the clock and publish the joints, STATE_HZ a second, until ROS shuts down or the
        viewer closes; then a running move is aborted."""
        try:
            self._run(viewer)
        finally:
            self.closing.set()
        if viewer is not None and not viewer.is_running():
            self.get_logger().info("MuJoCo's window closed: the sim ends")

    def _run(self, viewer) -> None:
        period = 1.0 / STATE_HZ
        wall0, sim0 = time.monotonic(), self.sim.time
        tick = wall0
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            with self.lock:
                target = sim0 + time.monotonic() - wall0
                if target - self.sim.time > MAX_BEHIND_S:
                    wall0, sim0 = time.monotonic(), self.sim.time
                    target = sim0
                self.sim.step_until(target)
                positions, velocities = self.sim.positions(), self.sim.velocities()
                if viewer is not None:
                    viewer.sync()   # draws the state, and hands the physics a drag made with the mouse
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(positions)
            msg.position = list(positions.values())
            msg.velocity = [velocities[n] for n in positions]
            self.publisher.publish(msg)
            tick += period
            time.sleep(max(0.0, tick - time.monotonic()))

    # --- the action -------------------------------------------------------------------------------------------
    def check_goal(self, goal: FollowJointTrajectory.Goal) -> GoalResponse:
        unknown = set(goal.trajectory.joint_names) - set(angles.ARM_JOINTS)
        if unknown or not goal.trajectory.points:
            self.get_logger().error(f"refused a trajectory: {'joints ' + str(sorted(unknown)) if unknown else 'no points'}"
                                    " - the arm's six joints only")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle: ServerGoalHandle) -> FollowJointTrajectory.Result:
        """Run the goal's trajectory from now (a newer goal takes over from it), then wait for every joint to reach its
        last point: success there, failure when one is not within the goal's time past the end. A cancel stops the arm
        where the trajectory stands; the sim closing aborts the goal."""
        request: FollowJointTrajectory.Goal = handle.request
        names = list(request.trajectory.joint_names)
        points = request.trajectory.points
        result = FollowJointTrajectory.Result()
        with self.lock:
            try:
                trajectory = physics.Trajectory.from_start(
                    self.sim.positions(), names, [seconds(p.time_from_start) for p in points],
                    [list(p.positions) for p in points],
                    [list(p.velocities) for p in points] if all(len(p.velocities) for p in points) else ())
            except ValueError as e:
                result.error_code, result.error_string = FollowJointTrajectory.Result.INVALID_GOAL, str(e)
                handle.abort()
                return result
            if self.running is not None:
                self.get_logger().info("a new trajectory takes over from the running one")
            self.sim.follow(trajectory)
            self.running = handle
        tolerance = dict.fromkeys(names, GOAL_TOLERANCE_RAD)
        tolerance.update({t.name: t.position for t in request.goal_tolerance if t.name in tolerance and t.position > 0})
        allowed = seconds(request.goal_time_tolerance) or GOAL_TIME_S
        last = dict(zip(names, trajectory.positions[-1], strict=True))
        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = names
        while True:
            time.sleep(FEEDBACK_S)
            with self.lock:
                if self.running is not handle:
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    result.error_string = "a newer trajectory took over"
                    handle.abort()
                    return result
                if handle.is_cancel_requested:
                    self.sim.hold({})      # stop where the trajectory stands now
                    self.running = None
                    handle.canceled()
                    return result
                if self.closing.is_set() or not rclpy.ok():
                    self.running = None
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL   # no code fits: the string says
                    result.error_string = "the sim closed before the move ended"
                    # after Ctrl+C ROS's context is gone, and with it anyone to tell: the goal ends all the same
                    with contextlib.suppress(Exception):
                        handle.abort()
                    return result
                elapsed, now = self.sim.elapsed(), self.sim.positions()
            desired, _ = trajectory.at(elapsed)
            feedback.desired.positions = desired
            feedback.actual.positions = [now[n] for n in names]
            feedback.error.positions = [a - d for a, d in zip(feedback.actual.positions, desired, strict=True)]
            handle.publish_feedback(feedback)
            if elapsed < trajectory.duration:
                continue
            off = {n: abs(now[n] - last[n]) for n in names}
            if all(off[n] <= tolerance[n] for n in names):
                with self.lock:
                    if self.running is handle:
                        self.running = None
                handle.succeed()
                return result
            if elapsed > trajectory.duration + allowed:
                worst = max(off, key=lambda n: off[n] / tolerance[n])
                result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                result.error_string = (f"{worst} stopped {off[worst]:.4f} rad from its goal, "
                                       f"{allowed:g} s after the trajectory's end")
                with self.lock:
                    if self.running is handle:
                        self.running = None
                handle.abort()
                return result


def open_viewer(sim: physics.Sim):
    """MuJoCo's viewer on the sim, looking at the arm from its front left."""
    import mujoco.viewer  # only with a window

    try:
        viewer = mujoco.viewer.launch_passive(sim.model, sim.data)
    except RuntimeError as e:   # macOS, outside mjpython
        raise SystemExit(f"MuJoCo's viewer: {e}. `pixi run sim` starts this node under mjpython; "
                         "viewer:=false runs it with no window") from None
    with viewer.lock():
        viewer.cam.lookat[:] = (0.0, 0.0, 0.2)
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.3, 135.0, -20.0
    return viewer


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node, viewer, executor, spinner = None, None, None, None
    try:
        node = SimNode()
        viewer = open_viewer(node.sim) if node.viewer_on else None
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        node.run(viewer)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C reaches a launched node twice - from the terminal and from ros2 launch: the second must not cut the
        # closing short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if viewer is not None:
            viewer.close()
        if executor is not None and not executor.shutdown(timeout_sec=SHUTDOWN_S) and node is not None:
            node.get_logger().warning(f"the action's threads did not end in {SHUTDOWN_S:g} s")
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        if spinner is not None:
            spinner.join(timeout=2.0)


if __name__ == "__main__":
    main()
