"""MoveIt on the fake arm: ros2_control's mock hardware (from the homed pose), its joint trajectory controller,
move_group with pick_ik and the saved limits, speeds and ramps, the table in the planning scene, and RViz's
MotionPlanning panel - drag the gripper, Plan, Execute. No real arm, no dashboard: nothing here reaches the boards.

    pixi run moveit-fake                                         (builds first)
    ros2 launch arm_moveit_config moveit_fake.launch.py rviz:=false    (headless: the test's way)
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("arm_moveit_config"))
    description = Path(get_package_share_directory("arm_description"))
    controllers = str(share / "config" / "ros2_controllers.yaml")
    moveit = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description()                                        # urdf/arm_fake.urdf (.setup_assistant)
        .robot_description_semantic(file_path=str(description / "srdf" / "arm.srdf"))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz (false: no window)"),
        # the SRDF's virtual joint: the arm's base_link fixed in the world frame MoveIt plans in
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[moveit.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers],
             remappings=[("~/robot_description", "/robot_description")]),
        # each controller's own parameters (arm_controller's joints) reach it through the spawner's --param-file
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "arm_controller", "--controller-manager", "/controller_manager",
                        "--param-file", controllers]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit.to_dict(), {"publish_robot_description_semantic": True}]),
        Node(package="arm_driver", executable="scene", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "config" / "moveit.rviz")],
             parameters=[moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.planning_pipelines, moveit.joint_limits],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
