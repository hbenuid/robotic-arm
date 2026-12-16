"""The real arm's plugin's numbers, against robotic_arm's own Joint (the dashboard's driver): the straight line from a
URDF angle to board counts lands where Joint.deg_to_counts does, for every joint, its mapping and a homing off the
encoder's zero; the top speed is never past the saved one; an arm the homing record does not cover is refused; the
plugin's last readings go back into the record. On the default settings and records of the test's own, never the
arm's saved file or this machine's record."""

from __future__ import annotations

import math

import pytest
import yaml

from arm_driver import real_arm
from robotic_arm import config, homing, settings
from robotic_arm.joint import Joint


def record(**changes: homing.Homed) -> dict[str, homing.Homed]:
    """Every joint homed - its switch 300 counts off the encoder's zero (centre homing) - and resting at 1234."""
    out = {j.name: homing.Homed(j.can_id or 0, j.sign, 300, 1234, "test", "2026-12-15T00:00:00+00:00")
           for j in config.JOINTS}
    out.update(changes)
    return out


def mapped() -> settings.ArmSettings:
    """The default settings with a URDF mapping and a home angle on every joint, so each term of the line counts."""
    arm = settings.defaults()
    for i, joint in enumerate(config.JOINTS):
        arm = arm.with_joint(joint.name, urdf_offset_deg=10.0 * (i + 1), urdf_direction=-1 if i % 2 else 1,
                             home_deg=5.0 * i, max_speed_dps=40.0 + i)
    return arm


@pytest.mark.parametrize("joint", config.JOINTS, ids=lambda j: j.name)
def test_the_line_lands_where_robotic_arms_joint_does(joint):
    arm, homed = mapped(), record()
    numbers = real_arm.joint_numbers(arm, homed)[joint.name]
    saved, entry = arm.joint(joint.name), homed[joint.name]
    reference = Joint(joint, settings=saved)
    reference.zero_deg = entry.zero_deg(saved.home(), reference.counts_per_deg)   # as Arm.check_homing sets it
    for urdf_rad in (-1.2, -0.3, 0.0, 0.4, 2.0):
        joint_deg = saved.urdf_dir() * (math.degrees(urdf_rad) - saved.urdf_offset())
        assert saved.to_urdf(joint_deg) == pytest.approx(math.degrees(urdf_rad))   # the mapping turned round
        line = numbers["counts_at_zero"] + numbers["counts_per_rad"] * urdf_rad
        assert round(line) == pytest.approx(reference.deg_to_counts(joint_deg), abs=1), urdf_rad
    assert numbers["can_id"] == joint.can_id
    assert numbers["expect_counts"] == 1234
    assert numbers["acc"] == saved.acc


@pytest.mark.parametrize("joint", config.JOINTS, ids=lambda j: j.name)
def test_the_top_speed_is_never_past_the_saved_one(joint):
    arm = mapped()
    numbers = real_arm.joint_numbers(arm, record())[joint.name]
    reference = Joint(joint, settings=arm.joint(joint.name))
    assert 1 <= numbers["max_rpm"] <= reference.dps_to_rpm(arm.joint(joint.name).max_speed_dps)
    assert numbers["max_rpm"] + 1 > reference.dps_to_rpm(arm.joint(joint.name).max_speed_dps)


def test_an_arm_the_record_does_not_cover_is_refused_naming_each_joint():
    first, second, third = (j for j in config.JOINTS[:3])
    homed = record()
    del homed[first.name]
    homed[second.name] = homing.Homed(99, second.sign, 0, 0, "test", "now")
    homed[third.name] = homing.Homed(third.can_id or 0, -third.sign, 0, 0, "test", "now")
    with pytest.raises(real_arm.NotHomed) as refused:
        real_arm.joint_numbers(settings.defaults(), homed)
    message = str(refused.value)
    assert "home it in the dashboard" in message
    assert f"{first.name}: not homed" in message
    assert f"{second.name}: homed on board 99" in message
    assert f"{third.name}: homed with sign" in message


def test_the_numbers_file_reads_back(tmp_path):
    numbers = real_arm.joint_numbers(mapped(), record())
    real_arm.write_numbers(tmp_path / "n.yaml", numbers)
    assert yaml.safe_load((tmp_path / "n.yaml").read_text()) == numbers


def test_the_last_readings_go_back_into_the_record(tmp_path):
    path = tmp_path / "homing.json"
    homing.save(record(), path)
    (tmp_path / "last.txt").write_text("base_yaw -5786\nwrist_roll 77\n")
    assert real_arm.write_back(path, tmp_path / "last.txt") == ["base_yaw", "wrist_roll"]
    after = homing.load(path)
    assert after["base_yaw"].counts == -5786
    assert after["wrist_roll"].counts == 77
    assert after["elbow_pitch"] == record()["elbow_pitch"]   # the rest as they were
    assert after["base_yaw"].switch_counts == 300            # the homing itself untouched


def test_no_last_readings_leave_the_record_as_it_was(tmp_path):
    """A plugin that ended without writing them (a crash): the next check fails if the arm moved since."""
    path = tmp_path / "homing.json"
    homing.save(record(), path)
    before = path.read_text()
    assert real_arm.write_back(path, tmp_path / "none.txt") == []
    assert path.read_text() == before
