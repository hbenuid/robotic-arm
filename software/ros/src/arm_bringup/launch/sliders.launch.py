"""RViz with a slider per joint (joint_state_publisher_gui), no dashboard and no arm: to look at arm_description's
model on its own. The sliders are the URDF's joints in the URDF's angles (radians; metres for the jaws), each bounded
by the arm's saved limits where saved (arm_description/scripts/make_urdf.py), the CAD's elsewhere.

    pixi run sliders                                        (builds first)
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    urdf = Path(get_package_share_directory("arm_description")) / "urdf" / "arm.urdf"
    view = Path(get_package_share_directory("arm_bringup")) / "rviz" / "arm.rviz"
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf.read_text()}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(view)]),
    ])
