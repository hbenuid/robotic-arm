"""robotic_arm.joint: degrees <-> counts, and the limit checks - pure arithmetic, no bus."""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from robotic_arm.config import ENCODER_COUNTS_PER_REV, JOINTS
from robotic_arm.joint import Joint, JointLimits, LimitError
from robotic_arm.settings import JointSettings

ELBOW = next(j for j in JOINTS if j.name == "elbow_pitch")   # 22.5:1 (the CAD's limits -47..144, home -41: unused)


def test_a_motor_turn_is_gear_ratio_of_a_joint_turn():
    for config in JOINTS:
        joint = Joint(config)
        one_motor_turn = joint.zero_deg + 360.0 * config.gear_ratio
        assert joint.deg_to_counts(one_motor_turn) == config.sign * ENCODER_COUNTS_PER_REV   # sign: base_yaw's -1
        assert joint.counts_to_deg(config.sign * ENCODER_COUNTS_PER_REV) == pytest.approx(one_motor_turn)


def test_the_elbows_numbers():
    joint = Joint(ELBOW)
    assert joint.counts_per_deg == pytest.approx(1024.0)   # 16384 / 360 * 22.5
    assert joint.deg_to_counts(0.0) == 0                   # no home angle saved: the switch (the encoder's zero
    assert joint.deg_to_counts(1.0) == 1024                #   after homing) is 0 - not the CAD's -41
    assert joint.rpm_to_dps(60) == pytest.approx(16.0)     # a motor turn a second is 16 deg/s at 22.5:1
    assert joint.dps_to_rpm(16.0) == pytest.approx(60.0)


def test_sign_and_zero_shift_the_conversion():
    joint = Joint(replace(ELBOW, sign=-1), zero_deg=10.0)
    assert joint.deg_to_counts(11.0) == -1024
    assert joint.counts_to_deg(-1024) == pytest.approx(11.0)


def test_without_saved_settings_only_the_callers_limits_bound_a_move():
    joint = Joint(ELBOW)
    assert joint.limits() == JointLimits()                   # config.JOINTS' limits are the CAD's: they cap nothing
    narrowed = joint.limits(JointLimits(min_deg=-100.0, max_deg=90.0, max_speed_dps=20.0, max_acc=10))
    assert narrowed == JointLimits(-100.0, 90.0, 20.0, 10)
    assert joint.check_move(150.0, 10.0, 2)[0] == 150 * 1024   # past the CAD's 144


def test_check_move_returns_the_boards_counts_and_rpm():
    assert Joint(ELBOW).check_move(1.0, 16.0, 2) == (1024, 60)


@pytest.mark.parametrize(("deg", "speed", "acc", "caller"), [
    (91.0, 10.0, 2, JointLimits(max_deg=90.0)),      # past the caller's
    (math.nan, 10.0, 2, None),
    (0.0, 30.0, 2, JointLimits(max_speed_dps=20.0)),
    (0.0, 10.0, 11, JointLimits(max_acc=10)),
    (0.0, 10.0, 0, JointLimits(max_acc=10)),         # acc 0 is no ramp: steeper than any cap
    (0.0, 1000.0, 2, None),                          # 3750 RPM: past the board's 3000
])
def test_check_move_refuses_a_broken_limit(deg, speed, acc, caller):
    with pytest.raises(LimitError):
        Joint(ELBOW).check_move(deg, speed, acc, caller)


@pytest.mark.parametrize(("speed", "acc"), [(0.0, 2), (-5.0, 2), (10.0, 256), (10.0, -1)])
def test_check_move_refuses_what_is_no_move(speed, acc):
    with pytest.raises(ValueError):
        Joint(ELBOW).check_move(0.0, speed, acc)


def test_acc_0_passes_when_no_cap_is_set():
    assert Joint(ELBOW).check_move(41.0, 10.0, 0)[0] == 41 * 1024


SAVED = JointSettings(min_deg=-40.0, max_deg=100.0, max_speed_dps=20.0, speed_dps=8.0, acc=5)


def test_the_saved_settings_are_the_limits_and_the_caller_narrows_them():
    joint = Joint(ELBOW, settings=SAVED)
    assert joint.limits() == JointLimits(-40.0, 100.0, 20.0)
    assert joint.limits(JointLimits(min_deg=-100.0, max_deg=50.0, max_speed_dps=50.0)) == JointLimits(-40.0, 50.0, 20.0)
    with pytest.raises(LimitError):
        joint.check_move(110.0, 10.0, 2)                 # past the saved 100
    with pytest.raises(LimitError):
        joint.check_move(110.0, 10.0, 2, JointLimits(max_deg=130.0))   # a caller cannot widen them
    with pytest.raises(LimitError):
        joint.check_move(0.0, 25.0, 2)                   # past the saved top speed
    assert Joint(ELBOW, settings=JointSettings()).limits() == JointLimits(max_speed_dps=50.0)   # unset: open
    wide = Joint(ELBOW, settings=JointSettings(min_deg=-200.0, max_deg=300.0))   # past the CAD's -47 / 144: the arm's
    assert wide.limits() == JointLimits(-200.0, 300.0, 50.0)
    assert wide.check_move(250.0, 10.0, 2)[0] == 250 * 1024


def test_a_saved_home_angle_is_the_encoders_zero_after_homing():
    assert Joint(ELBOW, settings=JointSettings(home_deg=10.0)).zero_deg == 10.0   # the saved one
    assert Joint(ELBOW, settings=JointSettings()).zero_deg == 0.0                 # none saved: 0, not the CAD's -41
    assert Joint(ELBOW).zero_deg == 0.0
    assert Joint(ELBOW, zero_deg=5.0, settings=JointSettings(home_deg=10.0)).zero_deg == 5.0   # a caller's own


def test_a_move_given_no_speed_or_ramp_takes_the_saved_ones():
    joint = Joint(ELBOW, settings=SAVED)
    assert joint.move_params() == (8.0, 5)
    assert joint.move_params(caller=JointLimits(max_speed_dps=4.0, max_acc=3)) == (4.0, 3)   # held to the caller's caps
    assert joint.move_params(12.0, 9) == (12.0, 9)       # given: as given (check_move judges them)
    assert joint.check_move(1.0) == (1024, 30)           # 8 deg/s at 22.5:1 = 30 RPM
    with pytest.raises(ValueError, match="no speed given"):
        Joint(ELBOW).check_move(-40.0)                   # no saved settings: a move names its speed
    assert Joint(ELBOW).move_params(10.0) == (10.0, 2)   # config.DEFAULT_ACC
