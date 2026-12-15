"""MoveIt's planning scene around the arm: the table it stands on (the user's choice, software/ros/plan.md step 2:
the table plane at the base's bottom face; other objects later). A one-shot node: it waits for move_group's
/apply_planning_scene, adds the scene and exits.

    ros2 run arm_driver scene                   (arm_bringup's moveit.launch.py starts it)
"""

from __future__ import annotations

import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

TABLE_ID = "table"
TABLE_SIZE_M = (2.0, 2.0, 0.02)   # a 2 m square slab, 2 cm thick, centred under the base_yaw axis
TABLE_GAP_M = 0.001               # its top this far under base_link's bottom face: the base never counts as touching it
WAIT_S = 60.0                     # for move_group to come up


def table() -> CollisionObject:
    """The table, in base_link's frame (its origin on the base's bottom face, Z up)."""
    obj = CollisionObject()
    obj.header.frame_id = "base_link"
    obj.id = TABLE_ID
    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = list(TABLE_SIZE_M)
    pose = Pose()
    pose.position.z = -TABLE_GAP_M - TABLE_SIZE_M[2] / 2
    pose.orientation.w = 1.0
    obj.primitives = [box]
    obj.primitive_poses = [pose]
    obj.operation = CollisionObject.ADD
    return obj


def scene() -> PlanningScene:
    """The scene to add, as a diff on move_group's own."""
    diff = PlanningScene()
    diff.is_diff = True
    diff.world.collision_objects = [table()]
    return diff


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = rclpy.create_node("arm_scene")
    try:
        client = node.create_client(ApplyPlanningScene, "apply_planning_scene")
        if not client.wait_for_service(timeout_sec=WAIT_S):
            node.get_logger().error(f"no move_group (/apply_planning_scene) after {WAIT_S:g} s: the table is not added")
            sys.exit(1)
        request = ApplyPlanningScene.Request()
        request.scene = scene()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=WAIT_S)
        result = future.result()
        if result is None or not result.success:
            node.get_logger().error("move_group refused the scene: the table is not added")
            sys.exit(1)
        node.get_logger().info("the table is in the planning scene")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
