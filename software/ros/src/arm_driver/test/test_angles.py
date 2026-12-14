"""angles.py: the dashboard's angle stream as joint positions - plain Python, no ROS."""

from __future__ import annotations

import json
import math

import pytest

from arm_driver import angles
from robotic_arm import kinematics, settings
from robotic_arm.dashboard import share

SRDF = kinematics.URDF.with_suffix(".srdf")


def joint(urdf_deg, *, homed=True, referenced=True, online=True, t_ns=1_000):
    return {"deg": urdf_deg, "urdf_deg": urdf_deg, "t_ns": t_ns, "homed": homed, "referenced": referenced,
            "online": online}


def message(**joints):
    full = {name: joint(0.0) for name in angles.ARM_JOINTS} | joints
    return {"v": share.VERSION, "t_ns": 5_000, "simulated": True, "joints": full}


def mirror():
    return angles.Mirror(urdf_deg=dict.fromkeys(angles.ARM_JOINTS, 0.0), jaws={"jaw_a": 0.01, "jaw_b": -0.01})


def test_the_stream_is_the_dashboards():
    assert angles.STREAM_VERSION == share.VERSION
    assert angles.STREAM_PORT == share.DEFAULT_PORT


def test_parse_takes_a_datagram_and_refuses_anything_else():
    assert angles.parse(json.dumps(message()).encode())["joints"].keys() == set(angles.ARM_JOINTS)
    for bad in (b"not json", b"[1, 2]", json.dumps({"v": 1}).encode(),
                json.dumps(message() | {"v": share.VERSION + 1}).encode()):
        with pytest.raises(angles.StreamError):
            angles.parse(bad)


def test_the_home_pose_is_every_joints_saved_offset():
    saved = settings.defaults().with_joint("shoulder_pitch", urdf_offset_deg=-134.4, urdf_direction=-1)
    home = angles.home_urdf_deg(saved)
    assert home["shoulder_pitch"] == -134.4
    assert all(home[n] == 0.0 for n in angles.ARM_JOINTS if n != "shoulder_pitch")


def test_the_jaws_open_as_the_srdf_says_and_the_mimic_follows():
    jaws = angles.open_jaws(kinematics.URDF.read_text(), SRDF.read_text())
    model = kinematics.load()
    mimic = model.joint("jaw_b").mimic
    assert mimic is not None
    leader, multiplier, offset = mimic
    assert leader == "jaw_a"
    assert jaws["jaw_b"] == pytest.approx(multiplier * jaws["jaw_a"] + offset)
    assert jaws["jaw_a"] == pytest.approx(model.joint("jaw_a").upper)   # fully open: the jaw's travel's end


def test_a_read_homed_arm_is_drawn_as_it_stands_without_a_warning():
    m = mirror()
    assert m.take(message(base_yaw=joint(12.5, t_ns=7_000), wrist_roll=joint(-30.0, t_ns=9_000))) is None
    names, values = m.positions()
    assert names == [*angles.ARM_JOINTS, "jaw_a", "jaw_b"]
    assert values[names.index("base_yaw")] == pytest.approx(math.radians(12.5))
    assert values[names.index("wrist_roll")] == pytest.approx(math.radians(-30.0))
    assert values[-2:] == [0.01, -0.01]
    assert m.stamp_ns == 9_000   # the newest reading's time


def test_a_doubtful_joint_is_drawn_anyway_and_named_once():
    m = mirror()
    warning = m.take(message(elbow_pitch=joint(40.0, homed=False), wrist_pitch=joint(5.0, online=False)))
    assert warning is not None and "elbow_pitch: not homed" in warning and "wrist_pitch: offline" in warning
    assert m.urdf_deg["elbow_pitch"] == 40.0   # drawn anyway
    assert m.take(message(elbow_pitch=joint(41.0, homed=False), wrist_pitch=joint(6.0, online=False))) is None
    back = m.take(message())
    assert back is not None and back.startswith("every joint is homed")


def test_a_joint_with_no_reading_or_off_the_page_keeps_its_last_angle():
    m = mirror()
    m.take(message(forearm_roll=joint(25.0)))
    gone = message(forearm_roll=joint(None))
    del gone["joints"]["base_yaw"]
    m.urdf_deg["base_yaw"] = 3.0
    warning = m.take(gone)
    assert m.urdf_deg["forearm_roll"] == 25.0 and m.urdf_deg["base_yaw"] == 3.0
    assert warning is not None and "forearm_roll: no reading" in warning
    assert "base_yaw: not on the dashboard's page" in warning


def test_no_reference_says_the_angle_counts_from_the_encoders_zero():
    assert angles.doubts(joint(1.0, homed=False, referenced=False)) == [
        "not homed, no reference: its angle counts from the encoder's zero"]
