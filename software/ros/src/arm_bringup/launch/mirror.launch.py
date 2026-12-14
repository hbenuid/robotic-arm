"""RViz on the dashboard's live angles: robot_state_publisher on arm_description's URDF, the mirror node (the
dashboard's angle stream as /joint_states) and RViz. Start the dashboard too (`pixi run dashboard`); nothing here can
move the arm.

    pixi run mirror                                         (builds first)
    ros2 launch arm_bringup mirror.launch.py rviz:=false    (no window: robot_state_publisher and the mirror only)
    ros2 launch arm_bringup mirror.launch.py port:=8770     (a dashboard started with --angles-port 8770)
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    urdf = Path(get_package_share_directory("arm_description")) / "urdf" / "arm.urdf"
    view = Path(get_package_share_directory("arm_bringup")) / "rviz" / "arm.rviz"
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz (false: no window)"),
        DeclareLaunchArgument("port", default_value="8766", description="the dashboard's --angles-port"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf.read_text()}]),
        Node(package="arm_driver", executable="mirror", output="screen",
             parameters=[{"port": ParameterValue(LaunchConfiguration("port"), value_type=int)}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(view)],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
