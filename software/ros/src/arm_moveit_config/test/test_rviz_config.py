"""moveit.rviz, the MoveIt view the fake arm and the sim open: its planning panel starts its Velocity / Accel. Scaling
boxes at 1 (the user's choice), so a plan from RViz runs at each joint's saved normal speed and ramp - not at MoveIt's
default tenth of them. A config saved from RViz with other values fails here. Plain YAML, no ROS."""

from __future__ import annotations

from pathlib import Path

import yaml

RVIZ = Path(__file__).resolve().parents[1] / "config" / "moveit.rviz"


def planning_panel() -> dict:
    displays = yaml.safe_load(RVIZ.read_text())["Visualization Manager"]["Displays"]
    return next(d for d in displays if d["Class"] == "moveit_rviz_plugin/MotionPlanning")


def test_the_planning_panel_starts_at_the_saved_speeds_and_ramps():
    panel = planning_panel()
    assert panel["Velocity_Scaling_Factor"] == 1
    assert panel["Acceleration_Scaling_Factor"] == 1
