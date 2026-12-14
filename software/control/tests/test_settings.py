"""robotic_arm.settings: the arm's saved settings - the repo's file, its checks, writing it back."""

from __future__ import annotations

import ast
import json
import math
import pathlib

import pytest

from robotic_arm import config, settings
from robotic_arm.settings import (
    ArmSettings,
    BoardSettings,
    JointSettings,
    SettingsError,
)

ELBOW = next(j for j in config.JOINTS if j.name == "elbow_pitch")   # 22.5:1, the CAD's limits -47..144, home -41


def test_the_repos_file_holds_every_joint_and_the_arm_can_take_it():
    arm = settings.load()                                # raises on anything check() refuses
    assert list(arm.joints) == [j.name for j in config.JOINTS]
    for j in config.JOINTS:
        lo, hi = arm.joint(j.name).limits_deg()
        assert lo < hi                                   # as check() holds them; open sides are -inf / inf
    assert settings.DEFAULT_PATH.read_text() == settings.to_json(arm)   # written by to_json: a change is one line


def test_settings_imports_only_the_standard_library_and_config():
    """Like config.py: light enough for any program that reads the arm's numbers."""
    tree = ast.parse(pathlib.Path(settings.__file__).read_text())
    modules = {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    modules |= {n.module or "." for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
    assert modules <= {"__future__", "collections.abc", "dataclasses", "json", "math", "os", "pathlib", "typing",
                       "robotic_arm.config"}


def test_a_side_not_set_is_open_and_a_saved_one_may_lie_past_the_cads():
    assert JointSettings().limits_deg() == (-math.inf, math.inf)
    assert JointSettings(max_deg=100.0).limits_deg() == (-math.inf, 100.0)
    wide = settings.defaults().with_joint("elbow_pitch", min_deg=-200.0, max_deg=300.0)   # the CAD's: -47 .. 144
    assert wide.joint("elbow_pitch").limits_deg() == (-200.0, 300.0)


def test_no_home_angle_is_set_until_one_is_saved_and_it_is_written_only_once_set(tmp_path):
    base = settings.defaults()
    assert base.joint("elbow_pitch").home() == 0.0                 # none saved: the switch is 0 (not the CAD's -41)
    assert '"home_deg"' not in settings.to_json(base)              # none saved: no line (the repo's file stays as it is)
    homed = base.with_joint("elbow_pitch", home_deg=12.5)
    assert homed.joint("elbow_pitch").home() == 12.5
    assert '"home_deg": 12.5,' in settings.to_json(homed)
    path = tmp_path / "arm_settings.json"
    settings.save(homed, path)
    assert settings.load(path) == homed
    with pytest.raises(SettingsError, match="home_deg"):
        base.with_joint("elbow_pitch", home_deg=float("inf"))


def test_a_urdf_offset_is_0_until_one_is_saved_and_it_is_written_only_once_set(tmp_path):
    base = settings.defaults()
    assert base.joint("elbow_pitch").urdf_offset() == 0.0           # none saved: the arm's 0 is the CAD's
    assert '"urdf_offset_deg"' not in settings.to_json(base)
    offset = base.with_joint("elbow_pitch", urdf_offset_deg=89.41)
    assert offset.joint("elbow_pitch").urdf_offset() == 89.41
    assert '"urdf_offset_deg": 89.41,' in settings.to_json(offset)
    path = tmp_path / "arm_settings.json"
    settings.save(offset, path)
    assert settings.load(path) == offset
    with pytest.raises(SettingsError, match="urdf_offset_deg"):
        base.with_joint("elbow_pitch", urdf_offset_deg=float("nan"))


def test_a_urdf_direction_is_plus_1_until_one_is_saved_and_only_1_or_minus_1(tmp_path):
    base = settings.defaults()
    assert base.joint("elbow_pitch").urdf_dir() == 1 and '"urdf_direction"' not in settings.to_json(base)
    flipped = base.with_joint("elbow_pitch", urdf_offset_deg=89.41, urdf_direction=-1)
    assert flipped.joint("elbow_pitch").to_urdf(20.0) == pytest.approx(69.41)
    assert '"urdf_direction": -1,' in settings.to_json(flipped)
    path = tmp_path / "arm_settings.json"
    settings.save(flipped, path)
    assert settings.load(path) == flipped
    for bad in (0, 2, 1.0, True):
        with pytest.raises(SettingsError, match="urdf_direction"):
            base.with_joint("elbow_pitch", urdf_direction=bad)


def test_writing_and_reading_back_gives_the_same_settings(tmp_path):
    arm = settings.defaults().with_joint("elbow_pitch", min_deg=-40.0, max_deg=120.5, max_speed_dps=30.0,
                                         speed_dps=12.5, acc=7, smoothing={"kind": "scurve", "ease_s": 1.0},
                                         board=BoardSettings(5, 1600, 4, 16))
    path = tmp_path / "arm_settings.json"
    settings.save(arm, path)
    assert settings.load(path) == arm
    assert sorted(p.name for p in tmp_path.iterdir()) == ["arm_settings.json"]   # the temporary file replaced it
    text = path.read_text()
    assert '"max_deg": 120.5,' in text and '"board": {"work_mode": 5, "current_ma": 1600' in text


@pytest.mark.parametrize(("changes", "message"), [
    ({"max_deg": float("nan")}, "is not an angle"),
    ({"min_deg": "low"}, "is not an angle"),
    ({"min_deg": 10.0, "max_deg": 5.0}, "below max_deg"),
    ({"max_speed_dps": 300.0}, "1000 RPM"),               # past 1000 RPM through 22.5:1, 266.7 deg/s
    ({"max_speed_dps": 0.0}, "max_speed_dps"),
    ({"speed_dps": 60.0}, "at most max_speed_dps"),       # over the default 50
    ({"acc": 256}, "acc"),
    ({"acc": True}, "acc"),
    ({"smoothing": {"wobble": 1}}, "no field 'wobble'"),
    ({"smoothing": {"ease_s": "slow"}}, "smoothing.ease_s"),
    ({"board": BoardSettings(current_ma=5000)}, "board.current_ma"),
    ({"board": BoardSettings(work_mode=6)}, "board.work_mode"),
])
def test_a_value_the_arm_cannot_take_is_refused(changes, message):
    with pytest.raises(SettingsError, match=message):
        settings.defaults().with_joint("elbow_pitch", **changes)


def test_a_preset_lies_inside_the_joints_limits_and_is_written_only_once_set(tmp_path):
    base = settings.defaults()
    assert '"preset_deg"' not in settings.to_json(base)   # none set: no line for it (the repo's file stays as it is)
    preset = base.with_joint("elbow_pitch", preset_deg=30.0)
    assert '"preset_deg": 30.0,' in settings.to_json(preset)
    path = tmp_path / "arm_settings.json"
    settings.save(preset, path)
    assert settings.load(path) == preset
    assert base.with_joint("elbow_pitch", preset_deg=150.0)   # past the CAD's 144: no limit saved, so open
    with pytest.raises(SettingsError, match="preset_deg"):
        base.with_joint("elbow_pitch", max_deg=144.0, preset_deg=150.0)   # past the saved 144
    with pytest.raises(SettingsError, match="move or clear the preset"):
        preset.with_joint("elbow_pitch", max_deg=20.0)   # a limit that leaves the preset outside


def test_every_joint_must_be_there_and_no_other():
    joints = dict(settings.defaults().joints)
    del joints["wrist_roll"]
    with pytest.raises(SettingsError, match="missing"):
        settings.check(ArmSettings(joints))
    with pytest.raises(SettingsError, match="unknown"):
        settings.check(ArmSettings({**settings.defaults().joints, "gripper": JointSettings()}))


def test_a_broken_file_says_what_is_wrong_and_nothing_is_guessed(tmp_path):
    path = tmp_path / "arm_settings.json"
    with pytest.raises(SettingsError, match="no settings file"):
        settings.load(path)
    path.write_text("{not json")
    with pytest.raises(SettingsError, match="unreadable"):
        settings.load(path)
    good = json.loads(settings.to_json(settings.defaults()))
    for broken, message in [
        ({**good, "extra": 1}, "unknown entries"),
        ({"joints": {**good["joints"], "elbow_pitch": {**good["joints"]["elbow_pitch"], "acc": None}}}, "acc"),
        ({"joints": {**good["joints"], "elbow_pitch": {"min_deg": None}}}, "missing"),
        ({"joints": {**good["joints"], "elbow_pitch": {**good["joints"]["elbow_pitch"], "board": {}}}}, "board"),
    ]:
        path.write_text(json.dumps(broken))
        with pytest.raises(SettingsError, match=message):
            settings.load(path)
    path.write_text(json.dumps(good).replace("50.0", "50"))   # a whole number where a float goes: taken as one
    assert settings.load(path).joint("elbow_pitch").max_speed_dps == 50.0


def test_the_board_ranges_are_the_dashboards_setting_ranges():
    from robotic_arm.dashboard.bench import BOARD_CODES, SETTINGS

    for name, code in BOARD_CODES.items():
        assert settings.BOARD_RANGES[name] == SETTINGS[code][2:4]


def test_ramp_dps2_is_the_board_ramp_the_fake_boards_run_through_the_joints_gearing():
    from robotic_arm import fake

    for joint in config.JOINTS:
        assert settings.ramp_dps2(joint, 0) == math.inf                           # acc 0: no ramp
        for acc in (1, 100, 255):
            motor_dps2 = fake._accel(acc) * 360.0 / config.ENCODER_COUNTS_PER_REV   # the fake's counts/s^2, in degrees
            assert settings.ramp_dps2(joint, acc) == pytest.approx(motor_dps2 * joint.gear_ratio)
    # the slowest ramp on the elbow (22.5:1): 1 RPM every 255 x 50 us at the motor, about 21 deg/s^2 at the joint
    assert settings.ramp_dps2(ELBOW, 1) == pytest.approx(6.0 / 22.5 / (255 * 50e-6))
