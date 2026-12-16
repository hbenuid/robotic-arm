"""The sim's window (software/ros/plan.md step 4.3): MuJoCo's viewer on the arm and its table, posed from
/joint_states - where the sim's plugin (arm_mujoco's MuJoCoSystem, inside ros2_control) reports the arm, drawn as
MuJoCo draws it. It simulates nothing: the physics runs in the plugin, this node only shows it. Before any joint state
arrives the arm stands at the homed pose, the jaws open. Closing the window ends the node, and the launch with it.

    pixi run sim                    (arm_bringup's moveit.launch.py hardware:=sim: the plugin, MoveIt, RViz and this)
    ros2 run arm_driver viewer      (beside any running arm - the fake one too; on macOS under mjpython)

On macOS MuJoCo's viewer runs only under MuJoCo's own launcher, `mjpython`, which the launch file puts in front of this
node. Its MuJoCo is PyPI's (4.1, the user's one exception to conda first); the plugin's is conda-forge's libmujoco
(3.17): this node only poses the model, so the two need not match.
"""

from __future__ import annotations

import signal
from collections.abc import Mapping
from pathlib import Path

import mujoco
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_driver import angles
from arm_driver.scene import TABLE_GAP_M, TABLE_SIZE_M

FRAME_S = 1 / 60   # the window redrawn at most 60 times a second


def scene(mjcf: Path) -> mujoco.MjSpec:
    """arm.xml on the table - a checked plane where the planning scene's table and the plugin's stand - in daylight."""
    spec = mujoco.MjSpec.from_file(str(mjcf))
    spec.add_texture(name="table", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.82, 0.82, 0.80], rgb2=[0.72, 0.72, 0.70], width=256, height=256)
    spec.add_material(name="table", textures=["", "table"], texrepeat=[8, 8])
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_PLANE, material="table",
                            size=[TABLE_SIZE_M[0] / 2, TABLE_SIZE_M[1] / 2, 0.01], pos=[0, 0, -TABLE_GAP_M])
    spec.worldbody.add_light(name="sun", pos=[0, 0, 2], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    return spec


def pose(model: mujoco.MjModel, data: mujoco.MjData, positions: Mapping[str, float]) -> None:
    """Each named joint at its position (names the model lacks are passed over), each equality's follower where its
    leader puts it (jaw_b where jaw_a does: y - y0 = c0 + c1 dx + ... + c4 dx^4), the bodies placed."""
    for name, value in positions.items():
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint >= 0:
            data.qpos[model.jnt_qposadr[joint]] = value
    for e in range(model.neq):
        if model.eq_type[e] != mujoco.mjtEq.mjEQ_JOINT:
            continue
        y, x = model.jnt_qposadr[model.eq_obj1id[e]], model.jnt_qposadr[model.eq_obj2id[e]]
        dx = data.qpos[x] - model.qpos0[x]
        data.qpos[y] = model.qpos0[y] + sum(c * dx**k for k, c in enumerate(model.eq_data[e][:5]))
    mujoco.mj_forward(model, data)


class ViewerNode(Node):
    """Keeps the newest joint positions from /joint_states; the window's loop poses the model with them."""

    def __init__(self, **node_options) -> None:
        super().__init__("arm_viewer", **node_options)
        share = Path(get_package_share_directory("arm_description"))
        urdf, srdf = (share / "urdf" / "arm.urdf").read_text(), (share / "srdf" / "arm.srdf").read_text()
        self.model = scene(share / "arm.xml").compile()
        self.data = mujoco.MjData(self.model)
        self.positions: dict[str, float] = angles.named_pose(srdf, "homed") | angles.open_jaws(urdf, srdf)
        self.fresh = True   # positions not yet drawn
        self.create_subscription(JointState, "joint_states", self.take, 10)
        self.get_logger().info("MuJoCo's window on the arm, from /joint_states")

    def take(self, msg: JointState) -> None:
        self.positions.update(zip(msg.name, msg.position, strict=False))   # a message may carry no positions
        self.fresh = True

    def draw(self, window) -> None:
        """The model posed at the newest positions, and the window redrawn - only when they changed."""
        if self.fresh:
            with window.lock():
                pose(self.model, self.data, self.positions)
            self.fresh = False
        window.sync()


def open_window(model: mujoco.MjModel, data: mujoco.MjData):
    """MuJoCo's viewer, looking at the arm from its front left."""
    import mujoco.viewer  # only with a window

    try:
        window = mujoco.viewer.launch_passive(model, data)
    except RuntimeError as e:   # macOS, outside mjpython
        raise SystemExit(f"MuJoCo's viewer: {e}. `pixi run sim` starts this node under mjpython") from None
    with window.lock():
        window.cam.lookat[:] = (0.0, 0.0, 0.2)
        window.cam.distance, window.cam.azimuth, window.cam.elevation = 1.3, 135.0, -20.0
    return window


def run(node: ViewerNode, window) -> None:
    """Draw until ROS shuts down or the window closes."""
    while rclpy.ok() and window.is_running():
        rclpy.spin_once(node, timeout_sec=FRAME_S)
        node.draw(window)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node, window = None, None
    try:
        node = ViewerNode()
        window = open_window(node.model, node.data)
        run(node, window)
        if not window.is_running():
            node.get_logger().info("MuJoCo's window closed")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C reaches a launched node twice - from the terminal and from ros2 launch: the second must not cut the
        # closing short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if window is not None:
            window.close()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
