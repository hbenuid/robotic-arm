"""MoveIt on the MuJoCo sim: arm_driver's sim node (the arm's physics from cad/robot/arm.xml, from the homed pose, in
MuJoCo's viewer), move_group with pick_ik and the saved limits, speeds and ramps, the table in the planning scene, and
RViz's MotionPlanning panel - drag the gripper, Plan, Execute, and the arm moves in both windows. No real arm, no
dashboard: nothing here reaches the boards. Closing MuJoCo's viewer ends it all.

    pixi run sim                                                  (builds first)
    ros2 launch arm_moveit_config moveit_sim.launch.py viewer:=false rviz:=false    (headless: the test's way)
"""

from __future__ import annotations

import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("arm_moveit_config"))
    description = Path(get_package_share_directory("arm_description"))
    moveit = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description(file_path=str(description / "urdf" / "arm.urdf"))   # no mock hardware: the sim is the arm
        .robot_description_semantic(file_path=str(description / "srdf" / "arm.srdf"))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    viewer = LaunchConfiguration("viewer")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz (false: no window)"),
        DeclareLaunchArgument("viewer", default_value="true", description="open MuJoCo's viewer (false: no window)"),
        # the SRDF's virtual joint: the arm's base_link fixed in the world frame MoveIt plans in
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[moveit.robot_description]),
        # macOS draws MuJoCo's viewer only under MuJoCo's own launcher; the node runs there with no window too
        Node(package="arm_driver", executable="sim", output="screen",
             prefix="mjpython" if sys.platform == "darwin" else None,
             parameters=[{"viewer": ParameterValue(viewer, value_type=bool)}],
             on_exit=Shutdown(reason="the sim ended")),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit.to_dict(), {"publish_robot_description_semantic": True}]),
        Node(package="arm_driver", executable="scene", output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "config" / "moveit.rviz")],
             parameters=[moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.planning_pipelines, moveit.joint_limits],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
