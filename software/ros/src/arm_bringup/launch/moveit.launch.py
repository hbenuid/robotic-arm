"""MoveIt on the arm, with one switch for the hardware behind it (the user's choice, software/ros/plan.md step 4.1):

    hardware:=mock   ros2_control's mock hardware, from the homed pose: a plan "runs" in software only (the fake arm)
    hardware:=echo   the same, on the arm's own first C++ plugin, arm_hardware's EchoSystem (step 4.2)
    hardware:=sim    the arm in MuJoCo, arm_mujoco's MuJoCoSystem (step 4.3): physics in real time, and
                     MuJoCo's window (arm_driver's viewer) drawing it

Either way: robot_state_publisher, move_group with pick_ik and the saved limits, speeds and ramps, the table in the
planning scene, and RViz's MotionPlanning panel - drag the gripper, Plan, Execute. The robot description is
arm_description's arm.urdf.xacro with the switch passed on: its ros2_control block names the hardware's plugin, which
ros2_control's controller manager runs behind the stock joint trajectory controller - every hardware the same way. No
real arm, no dashboard: nothing here reaches the boards. Closing RViz - or, on the sim, MuJoCo's window - ends it all.

    pixi run moveit-fake  |  pixi run moveit-echo  |  pixi run sim                           (build first)
    ros2 launch arm_bringup moveit.launch.py hardware:=sim rviz:=false viewer:=false       (headless: the test's way)
"""

from __future__ import annotations

import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

HARDWARE = ("mock", "echo", "sim")   # the real arm's plugin joins in step 4.5


def share(package: str) -> Path:
    return Path(get_package_share_directory(package))


def moveit_config(hardware: str):
    """MoveIt's parameters, the robot description among them: the xacro, made for `hardware`."""
    description = share("arm_description")
    return (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description(file_path=str(description / "urdf" / "arm.urdf.xacro"), mappings={"hardware": hardware})
        .robot_description_semantic(file_path=str(description / "srdf" / "arm.srdf"))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def the_arm(hardware: str) -> list[Node]:
    """What answers MoveIt's arm_controller/follow_joint_trajectory and publishes /joint_states: ros2_control, running
    the hardware the description's block names - and on the sim, MuJoCo's window."""
    controllers = str(share("arm_moveit_config") / "config" / "ros2_controllers.yaml")
    arm = [
        Node(package="controller_manager", executable="ros2_control_node", parameters=[controllers],
             remappings=[("~/robot_description", "/robot_description")]),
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
    return arm


def nodes(context: LaunchContext) -> list[Node]:
    hardware = LaunchConfiguration("hardware").perform(context)
    moveit = moveit_config(hardware)
    return [
        # the SRDF's virtual joint: the arm's base_link fixed in the world frame MoveIt plans in
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[moveit.robot_description]),
        *the_arm(hardware),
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
                                          " own plugin doing the same) or sim (MuJoCo)"),
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz (false: no window)"),
        DeclareLaunchArgument("viewer", default_value="true",
                              description="hardware:=sim only: open MuJoCo's viewer (false: no window)"),
        OpaqueFunction(function=nodes),
    ])
