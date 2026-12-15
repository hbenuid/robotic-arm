"""make_initial_positions.py: where ros2_control's hardware starts each joint - every arm joint at the ROS SRDF's
"homed" pose, the jaws at its "open" one. On the repo's own cad/robot/arm.srdf made ROS's; the settings are the test's."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import yaml

from robotic_arm import config, kinematics, settings

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


def load(script: str):
    spec = importlib.util.spec_from_file_location(script, SCRIPTS / f"{script}.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


make_srdf = load("make_srdf")
make_initial_positions = load("make_initial_positions")
SAVED = settings.defaults().with_joint("elbow_pitch", urdf_offset_deg=89.41, urdf_direction=-1)
SRDF = make_srdf.ros_srdf(kinematics.URDF.with_suffix(".srdf").read_text(), SAVED)


def test_the_arm_starts_homed_and_the_jaws_open():
    starts = make_initial_positions.initial_positions(SRDF)
    assert list(starts) == [j.name for j in config.JOINTS] + ["jaw_a"]     # jaw_b follows jaw_a: not listed
    assert math.isclose(starts["elbow_pitch"], math.radians(89.41), abs_tol=1e-6)
    assert starts["base_yaw"] == 0.0
    assert starts["jaw_a"] == make_initial_positions.group_state(SRDF, "open")["jaw_a"]


def test_the_file_reads_back_as_the_same_pose():
    starts = make_initial_positions.initial_positions(SRDF)
    read = yaml.safe_load(make_initial_positions.yaml_text(starts))
    assert list(read) == list(starts)
    assert all(math.isclose(read[n], starts[n], abs_tol=1e-6) for n in starts)
