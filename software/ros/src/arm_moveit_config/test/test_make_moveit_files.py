"""make_moveit_files.py: MoveIt's joint limits from the saved speeds and ramps. The settings are the test's."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import pytest
import yaml

from robotic_arm import config, settings

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "make_moveit_files.py"


def load():
    spec = importlib.util.spec_from_file_location(SCRIPT.stem, SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


make_moveit_files = load()
SAVED = (settings.defaults()
         .with_joint("elbow_pitch", speed_dps=12.0, acc=1)
         .with_joint("base_yaw", speed_dps=20.0, acc=0))


def test_joint_limits_are_each_joints_saved_speed_and_ramp():
    limits = yaml.safe_load(make_moveit_files.joint_limits_yaml(SAVED))["joint_limits"]
    assert list(limits) == [j.name for j in config.JOINTS]
    elbow = next(j for j in config.JOINTS if j.name == "elbow_pitch")
    assert limits["elbow_pitch"]["max_velocity"] == pytest.approx(math.radians(12.0), abs=1e-6)
    assert limits["elbow_pitch"]["max_acceleration"] == pytest.approx(
        math.radians(settings.ramp_dps2(elbow, 1)), abs=1e-6)
    assert limits["base_yaw"]["has_acceleration_limits"] is False     # acc 0: no ramp, MoveIt's default
    assert all(v["has_velocity_limits"] for v in limits.values())
