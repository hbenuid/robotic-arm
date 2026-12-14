"""scene.py: the table MoveIt plans around - in base_link's frame, its top just under the base's bottom face."""

from __future__ import annotations

import pytest
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

from arm_driver import scene


def test_the_table_top_sits_just_under_the_base():
    table = scene.table()
    assert table.header.frame_id == "base_link"
    assert table.operation == CollisionObject.ADD
    (box,), (pose,) = table.primitives, table.primitive_poses
    assert box.type == SolidPrimitive.BOX
    top = pose.position.z + box.dimensions[2] / 2
    assert top == pytest.approx(-scene.TABLE_GAP_M)
    assert 0 < scene.TABLE_GAP_M <= 0.002                 # the table plane at the base's bottom face, all but touching
    assert (pose.position.x, pose.position.y) == (0.0, 0.0)


def test_the_scene_is_a_diff_holding_the_table():
    diff = scene.scene()
    assert diff.is_diff
    assert [o.id for o in diff.world.collision_objects] == [scene.TABLE_ID]
