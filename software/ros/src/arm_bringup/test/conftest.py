"""What arm_bringup's launch tests share: the build's paths, rclpy in this process on the launch's domain, and a launch
started headless in a process group of its own - its output in a file (a full pipe would stall it) - and stopped
(SIGINT, then SIGTERM, then SIGKILL to the group) however a test ends (software/ros/AGENTS.md)."""

from __future__ import annotations

import os
import random
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState

ROS = Path(__file__).resolve().parents[3]          # software/ros
INSTALL = ROS / "install"
SHARE = INSTALL / "arm_description" / "share" / "arm_description"
ARM = ["base_yaw", "shoulder_pitch", "elbow_pitch", "forearm_roll", "wrist_pitch", "wrist_roll"]
UP_S = 120.0
LAUNCH = "ros2 launch arm_bringup moveit.launch.py"


def domain() -> int:
    return random.randint(60, 99)   # not 0, at most 101 (software/ros/AGENTS.md)


HARDWARE_LOGGER = "hardware_component"   # the plugin's lines: [controller_manager.hardware_component.system.arm]
WARNINGS_KEPT = 20


def report(log: Path, chars: int = 3000) -> str:
    """What a failing launch test prints: ros2_control's own story - every line of the hardware plugin and every error
    of ros2_control's node and the spawner, then their last warnings - before the log's tail, which is mostly
    move_group's. The plugin says there why it left active (a board silent, a move refused), and a tail alone loses
    it (cad/docs/open_issues.md)."""
    text = log.read_text()
    ours = [(i, line) for i, line in enumerate(text.splitlines())
            if line.startswith(("[ros2_control_node", "[spawner"))]
    kept = {i for i, line in ours if HARDWARE_LOGGER in line or "[ERROR]" in line or "[FATAL]" in line}
    warnings = [i for i, line in ours if "[WARN]" in line and i not in kept]
    kept.update(warnings[-WARNINGS_KEPT:])   # a slow machine's overrun warnings can run to hundreds
    lines = [line for i, line in ours if i in kept]
    return ("ros2_control's lines:\n" + ("\n".join(lines) or "(none)") +
            f"\nthe log's last {chars} characters:\n{text[-chars:]}")


class Ros:
    """rclpy in this process on the launch's domain: a node, its executor, waits that spin it."""

    def __init__(self, domain_id: int) -> None:
        rclpy.init(domain_id=domain_id)
        self.node = rclpy.create_node("launch_test")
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

    def spin_for(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)

    def service(self, kind, name: str, request, timeout: float = 30.0):
        client = self.node.create_client(kind, name)
        assert client.wait_for_service(timeout_sec=timeout), f"no {name}"
        return self.result(client.call_async(request), timeout)

    def close(self) -> None:
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown()


class Launch:
    """`ros2 launch arm_bringup moveit.launch.py <args>` on `domain_id`, discovery on this machine only (this process's
    rclpy too, until close())."""

    def __init__(self, args: str, log: Path, domain_id: int) -> None:
        self.log = log
        self._discovery = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        env = os.environ | {"ROS_DOMAIN_ID": str(domain_id)}
        with log.open("w") as out:
            self.process = subprocess.Popen(["bash", "-c", f". '{INSTALL}/setup.bash' && exec {LAUNCH} {args}"],
                                            env=env, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)

    def tail(self, chars: int = 4000) -> str:
        return report(self.log, chars)

    def interrupt(self, wait: float = 30.0) -> None:
        """Ctrl+C, as a terminal sends it, and wait for the launch to end."""
        os.killpg(self.process.pid, signal.SIGINT)
        self.process.wait(timeout=wait)

    def pid_of(self, executable: str) -> int:
        """The pid of the launch's process running `executable`: found among the launch's descendants, parent to child
        (ROS's launch gives its nodes process groups of their own on Linux, not on macOS). `-ww`: whole lines - Linux's
        ps cuts them at 80 columns into a pipe, short of a node's path in a pixi environment."""
        listing = subprocess.run(["ps", "-A", "-ww", "-o", "pid=,ppid=,command="], check=True, capture_output=True,
                                 text=True).stdout
        children: dict[int, list[tuple[int, str]]] = {}
        for line in listing.splitlines():
            pid, ppid, command = [*line.split(None, 2), ""][:3]
            children.setdefault(int(ppid), []).append((int(pid), command))
        family, found = [self.process.pid], []
        while family:
            for pid, command in children.get(family.pop(), []):
                family.append(pid)
                if command and Path(command.split()[0]).name == executable:
                    found.append(pid)
        assert len(found) == 1, f"{len(found)} {executable} in the launch"
        return found[0]

    def close(self) -> None:
        if self._discovery is None:
            os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
        else:
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = self._discovery
        for sig, wait in ((signal.SIGINT, 30), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
            try:
                os.killpg(self.process.pid, sig)
                self.process.wait(timeout=wait)
                break
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue
