"""MoveIt on the arm, with one switch for the hardware behind it (the user's choice, software/ros/plan.md step 4.1):

    hardware:=mock   ros2_control's mock hardware, from the homed pose: a plan "runs" in software only (the fake arm)
    hardware:=echo   the same, on the arm's own first C++ plugin, arm_hardware's EchoSystem (step 4.2)
    hardware:=sim    the arm in MuJoCo, arm_mujoco's MuJoCoSystem (step 4.3): physics in real time, and
                     MuJoCo's window (arm_driver's viewer) drawing it
    hardware:=real   the real arm, arm_hardware's MksServoSystem (step 4.5), its boards on the CANable at port:=,
                     with the STOP window; homed by the user in the dashboard first (the homing record, homing_record:=
                     - this machine's by default) - today only on the fake CANable (`pixi run drive-fake`)

Either way: robot_state_publisher, move_group with pick_ik and the saved limits, speeds and ramps, the table in the
planning scene, and RViz's MotionPlanning panel - drag the gripper, Plan, Execute. The robot description is
arm_description's arm.urdf.xacro with the switch passed on: its ros2_control block names the hardware's plugin, which
ros2_control's controller manager runs behind the stock joint trajectory controller - every hardware the same way. No
real arm, no dashboard: the mock, echo and sim reach no board. Closing RViz - or MuJoCo's window, or the STOP window -
ends it all.

hardware:=real, as it starts: arm_driver's real_arm.py turns the arm's saved settings and the homing record into each
joint's numbers for the plugin (refusing an arm the record does not cover), and when ros2_control's node has ended,
puts the encoders' last readings the plugin wrote back into the record - so the dashboard started next keeps the homing.

    pixi run moveit-fake  |  pixi run moveit-echo  |  pixi run sim  |  pixi run drive-fake    (build first)
    ros2 launch arm_bringup moveit.launch.py hardware:=sim rviz:=false viewer:=false       (headless: the test's way)
"""

from __future__ import annotations

import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

HARDWARE = ("mock", "echo", "sim", "real")


def share(package: str) -> Path:
    return Path(get_package_share_directory(package))


def moveit_config(mappings: dict):   # MoveItConfigsBuilder's own type: launch substitutions or text
    """MoveIt's parameters, the robot description among them: the xacro, made with `mappings` (the hardware, and the
    real arm's port and files)."""
    description = share("arm_description")
    return (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description(file_path=str(description / "urdf" / "arm.urdf.xacro"), mappings=mappings)
        .robot_description_semantic(file_path=str(description / "srdf" / "arm.srdf"))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def real_arm(context: LaunchContext) -> dict[str, str]:
    """hardware:=real's xacro mappings: each joint's numbers from the saved settings and the homing record
    (arm_driver's real_arm.py; it refuses an arm the record does not cover), in a folder of this run's."""
    from arm_driver.real_arm import joint_numbers, write_numbers
    from robotic_arm import homing, settings

    port = LaunchConfiguration("port").perform(context)
    if not port:
        raise RuntimeError("hardware:=real needs port:=, the CAN adapter's (`pixi run drive-fake` gives its fake's)")
    record = Path(LaunchConfiguration("homing_record").perform(context) or homing.default_path())
    run = Path(tempfile.mkdtemp(prefix="arm-real-"))
    write_numbers(run / "joint_params.yaml", joint_numbers(settings.load(), homing.load(record)))
    return {"hardware": "real", "port": port, "joint_params_file": str(run / "joint_params.yaml"),
            "last_counts_file": str(run / "last_counts.txt"), "homing_record": str(record)}


def write_back(record: Path, last_counts: Path):
    """After ros2_control's node: the plugin's last readings into the homing record."""
    def run(_context: LaunchContext) -> list[LogInfo]:
        from arm_driver.real_arm import write_back as put

        written = put(record, last_counts)
        return [LogInfo(msg=f"the homing record ({record}): the last readings of {', '.join(written)}" if written else
                        f"the homing record ({record}) left as it was: the plugin wrote no last readings")]
    return run


def the_arm(mappings: dict[str, str]) -> list:
    """What answers MoveIt's arm_controller/follow_joint_trajectory and publishes /joint_states: ros2_control, running
    the hardware the description's block names - and on the sim, MuJoCo's window; on the real arm, the STOP window,
    and the last readings back into the homing record once ros2_control's node has ended."""
    hardware = mappings["hardware"]
    controllers = str(share("arm_moveit_config") / "config" / "ros2_controllers.yaml")
    control = Node(package="controller_manager", executable="ros2_control_node", parameters=[controllers],
                   remappings=[("~/robot_description", "/robot_description")], output="screen")
    arm: list = [
        control,
        # each controller's own parameters (arm_controller's joints) reach it through the spawner's --param-file
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "arm_controller", "--controller-manager", "/controller_manager",
                        "--param-file", controllers]),
    ]
    if hardware == "sim":
        # macOS draws MuJoCo's viewer only under MuJoCo's own launcher
        arm.append(Node(package="arm_driver", executable="viewer", output="screen",
                        prefix="mjpython" if sys.platform == "darwin" else None,
                        condition=IfCondition(LaunchConfiguration("viewer")),
                        on_exit=Shutdown(reason="MuJoCo's window closed")))
    if hardware == "real":
        arm.append(Node(package="arm_driver", executable="stop_window", output="screen",
                        condition=IfCondition(LaunchConfiguration("stop_window")),
                        on_exit=Shutdown(reason="the STOP window closed")))
        arm.append(RegisterEventHandler(OnProcessExit(
            target_action=control,
            on_exit=[OpaqueFunction(function=write_back(Path(mappings["homing_record"]),
                                                        Path(mappings["last_counts_file"])))])))
    return arm


def nodes(context: LaunchContext) -> list[Node]:
    hardware = LaunchConfiguration("hardware").perform(context)
    mappings = real_arm(context) if hardware == "real" else {"hardware": hardware}
    moveit = moveit_config({k: v for k, v in mappings.items() if k != "homing_record"})
    return [
        # the SRDF's virtual joint: the arm's base_link fixed in the world frame MoveIt plans in
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[moveit.robot_description]),
        *the_arm(mappings),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit.to_dict(), {"publish_robot_description_semantic": True}]),
        Node(package="arm_driver", executable="scene", output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", str(share("arm_moveit_config") / "config" / "moveit.rviz")],
             parameters=[moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.planning_pipelines, moveit.joint_limits],
             condition=IfCondition(LaunchConfiguration("rviz")),
             on_exit=Shutdown(reason="RViz closed")),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("hardware", default_value="mock", choices=list(HARDWARE),
                              description="what MoveIt drives: mock (ros2_control's mock hardware), echo (the arm's"
                                          " own plugin doing the same), sim (MuJoCo) or real (the arm's boards)"),
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz (false: no window)"),
        DeclareLaunchArgument("viewer", default_value="true",
                              description="hardware:=sim only: open MuJoCo's viewer (false: no window)"),
        DeclareLaunchArgument("port", default_value="",
                              description="hardware:=real only: the CAN adapter's serial port"),
        DeclareLaunchArgument("homing_record", default_value="",
                              description="hardware:=real only: the homing record (default: this machine's, the "
                                          "dashboard's)"),
        DeclareLaunchArgument("stop_window", default_value="true",
                              description="hardware:=real only: the STOP window (false: none - tests only)"),
        OpaqueFunction(function=nodes),
    ])
