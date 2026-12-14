"""The mirror node: the dashboard's live angles as /joint_states, for robot_state_publisher and RViz. It only listens:
the stream is one way, nothing goes back to the dashboard, and nothing here can move, home or zero the arm.

    ros2 run arm_driver mirror                      (`pixi run mirror` launches it with RViz)

It binds 127.0.0.1:`port` (the dashboard's --angles-port, 8766 by default; only one program can listen there) and
publishes a JointState for every datagram, 20 a second while the dashboard runs. With nothing arriving for `stale_s`
it warns and goes on publishing the last pose (angles.py: the user's choices).
"""

from __future__ import annotations

import signal
import socket
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_driver import angles
from robotic_arm import settings as arm_settings

POLL_S = 0.01         # how often the socket is read: well inside the stream's 50 ms
HOLD_PUBLISH_S = 0.1  # the last pose, again, while nothing arrives


class MirrorNode(Node):
    def __init__(self, **node_options) -> None:
        super().__init__("arm_mirror", **node_options)
        port = int(self.declare_parameter("port", angles.STREAM_PORT).value)
        self.stale_s = float(self.declare_parameter("stale_s", 0.5).value)
        share = Path(get_package_share_directory("arm_description"))
        jaws = angles.open_jaws((share / "urdf" / "arm.urdf").read_text(), (share / "srdf" / "arm.srdf").read_text())
        try:
            home = angles.home_urdf_deg(arm_settings.load())
        except arm_settings.SettingsError as e:
            self.get_logger().warning(f"the arm's saved settings did not load ({e}): the home pose is the CAD's zero")
            home = dict.fromkeys(angles.ARM_JOINTS, 0.0)
        self.mirror = angles.Mirror(urdf_deg=home, jaws=jaws)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("127.0.0.1", port))
        except OSError as e:
            self.sock.close()
            raise SystemExit(f"arm_mirror: cannot listen on UDP 127.0.0.1:{port} ({e}) - another program has it "
                             "(only one can listen: EC518's viewer, say)") from None
        self.sock.setblocking(False)
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.started = time.monotonic()
        self.received: float | None = None     # time.monotonic() of the last datagram taken
        self.published = 0.0
        self.silent = False                   # warned that nothing arrives
        self.create_timer(POLL_S, self.tick)
        self.get_logger().info(f"listening on UDP 127.0.0.1:{port} for the dashboard's angles")
        self.get_logger().warning("no angles from the dashboard yet - the arm is drawn at its home pose")

    def tick(self) -> None:
        latest = None
        while True:
            try:
                latest = self.sock.recv(65536)
            except BlockingIOError:
                break
        now = time.monotonic()
        if latest is not None:
            try:
                message = angles.parse(latest)
            except angles.StreamError as e:
                self.get_logger().warning(f"a datagram on the angles port that is not the dashboard's: {e}",
                                          throttle_duration_sec=5.0)
            else:
                warning = self.mirror.take(message)
                if warning:
                    self.get_logger().warning(warning)
                if self.silent:
                    self.get_logger().info("the dashboard's angles arrive again")
                    self.silent = False
                self.received = now
                self.publish(self.mirror.stamp_ns)
                return
        if not self.silent and now - (self.received if self.received is not None else self.started) > self.stale_s:
            if self.received is not None:
                self.get_logger().warning(f"no angles from the dashboard for {self.stale_s:g} s - the last pose holds")
            self.silent = True
        if now - self.published >= HOLD_PUBLISH_S:
            self.publish(None)

    def publish(self, stamp_ns: int | None) -> None:
        """One JointState of the mirror's pose, stamped with the reading's time (now when holding a pose)."""
        msg = JointState()
        if stamp_ns is None:
            msg.header.stamp = self.get_clock().now().to_msg()
        else:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.name, msg.position = self.mirror.positions()
        self.publisher.publish(msg)
        self.published = time.monotonic()

    def destroy_node(self) -> None:
        self.sock.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = MirrorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C reaches a launched node twice - from the terminal and from ros2 launch: the second must not cut the
        # closing short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
