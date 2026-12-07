"""robotic_arm.arm on the fake boards: send to every board first, then collect."""

from __future__ import annotations

import time
from dataclasses import replace

import pytest
from can import CanOperationError
from conftest import REPLY_S

from robotic_arm import homing, settings
from robotic_arm.arm import ESTOP_TIMEOUT_S, Arm, HomingError
from robotic_arm.config import JOINTS
from robotic_arm.joint import JointLimits, LimitError
from robotic_arm.motor_driver import Cmd


def record_homing(fake, path, switch: dict[str, int] | None = None, **changes) -> dict[str, homing.Homed]:
    """A homing record as the dashboard writes it after the user homed every joint: each board where it reads now,
    `switch` the switch's place on a joint's encoder (0: the board's own homing). `changes` per joint name: a
    replacement Homed's fields (a dict), or None to leave the joint out."""
    record = {}
    for j in JOINTS:
        assert j.can_id is not None   # every joint of the table has a board
        board = fake.boards[j.can_id]
        entry = homing.Homed(j.can_id, j.sign, (switch or {}).get(j.name, 0), board.position + board.encoder_offset,
                             "centre homed", "2026-12-06T21:00:00")
        change = changes.get(j.name, {})
        if change is None:
            continue
        record[j.name] = replace(entry, **change)
    homing.save(record, path)
    return record


def homed(arm: Arm, fake) -> Arm:
    """`arm`, the user's homing recorded for it and checked: moves may go out."""
    record_homing(fake, arm.homing_path)
    arm.check_homing()
    return arm


@pytest.fixture
def arm(can, fake, tmp_path):
    # not the repo's settings: its values change as the arm is tuned; not this machine's homing record
    return homed(Arm(can, settings=settings.defaults(), homing_path=tmp_path / "homing.json"), fake)


def test_every_joint_of_the_table_is_mapped(arm):
    assert [j.name for j in arm.mapped] == [j.name for j in JOINTS]


def test_emergency_stop_sends_every_stop_before_waiting(arm, fake):
    fake.boards[1].respond = False   # one silent board ...
    start = time.monotonic()
    confirmed = arm.emergency_stop()
    elapsed = time.monotonic() - start
    assert confirmed == {"base_yaw": False} | {j.name: True for j in JOINTS[1:]}
    assert elapsed < ESTOP_TIMEOUT_S + 0.2   # ... costs one wait in all, not one per board
    stops = [(f.can_id, f.data) for f in fake.received[-6:]]
    assert stops == [(i, bytes([0xF7, (i + 0xF7) & 0xFF])) for i in range(1, 7)]   # back to back, every board


def test_a_failed_send_does_not_keep_the_stop_from_the_others(arm, fake, monkeypatch):
    def refuse(_data: bytes) -> None:
        raise CanOperationError("transmit buffer full")

    monkeypatch.setattr(arm.joints["shoulder_pitch"].motor, "send", refuse)
    confirmed = arm.emergency_stop()
    assert confirmed["shoulder_pitch"] is False
    assert all(confirmed[j.name] for j in JOINTS if j.name != "shoulder_pitch")
    assert fake.sent_to(6)[-1][0] == 0xF7


def test_the_priority_stop_is_v1_0_9s_form(arm, fake):
    arm.emergency_stop(priority=True)
    assert {fake.sent_to(i)[-1][:2] for i in range(1, 7)} == {b"\xf7\x01"}


def test_an_arm_checks_its_moves_against_the_repos_saved_settings_by_default(can, fake, monkeypatch, tmp_path):
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults().with_joint("elbow_pitch", max_deg=10.0), path)
    monkeypatch.setattr(settings, "DEFAULT_PATH", path)
    arm = homed(Arm(can, homing_path=tmp_path / "homing.json"), fake)
    assert arm.joints["elbow_pitch"].limits().max_deg == 10.0
    with pytest.raises(LimitError):
        arm.move_joints({"elbow_pitch": 20.0}, 10.0, 2)
    path.write_text("{}")
    with pytest.raises(settings.SettingsError):
        Arm(can)                                         # a broken file: no arm without its limits


def test_move_joints_given_no_speed_or_ramp_takes_each_joints_saved_ones(can, fake, tmp_path):
    saved = settings.defaults().with_joint("elbow_pitch", speed_dps=16.0, acc=9)
    arm = homed(Arm(can, settings=saved, homing_path=tmp_path / "homing.json"), fake)
    arm.request_all(bytes([Cmd.ENABLE, 1]))
    assert arm.move_joints({"elbow_pitch": -40.0}) == {"elbow_pitch": True}
    sent = fake.sent_to(3)[-1]
    assert sent[1:3] == (60).to_bytes(2, "big") and sent[3] == 9   # 16 deg/s at 22.5:1 = 60 RPM, acc 9


def test_an_unmapped_joint_is_skipped_and_refused(can, fake, tmp_path):
    joints = [replace(j, can_id=None) if j.name == "wrist_roll" else j for j in JOINTS]
    arm = Arm(can, joints, settings=settings.defaults(), homing_path=tmp_path / "homing.json")
    assert "wrist_roll" not in arm.emergency_stop()
    assert not fake.sent_to(6)
    with pytest.raises(ValueError):
        arm.read_positions(["wrist_roll"])
    record_homing(fake, arm.homing_path)
    with pytest.raises(HomingError, match="wrist_roll: no board for it here"):   # all six, or no moves
        arm.check_homing()


def test_two_joints_cannot_share_a_can_id(can):
    with pytest.raises(ValueError):
        Arm(can, [replace(j, can_id=1) for j in JOINTS[:2]], settings=settings.defaults())


def test_collect_returns_each_reply_with_its_timestamp(arm, fake):
    fake.boards[3].respond = False
    start = time.time()
    sent = arm.send_all(bytes([Cmd.READ_STATUS]))
    replies = arm.collect(Cmd.READ_STATUS, sent, timeout=0.2)
    assert set(replies) == set(sent) - {"elbow_pitch"}
    assert all(r.status == 1 and start <= r.timestamp <= time.time() for r in replies.values())


def test_read_positions_turns_counts_into_joint_angles(arm, fake):
    fake.boards[3].position = 1024 * 10   # the elbow: 10 deg past its home
    fake.boards[1].position = 16384       # base_yaw: a motor turn, 60 deg of the joint at 6:1
    samples = arm.read_positions(timeout=REPLY_S)
    assert samples["elbow_pitch"].deg == pytest.approx(10.0)   # no home angle saved: home is 0
    assert samples["elbow_pitch"].counts == 10240
    assert samples["base_yaw"].deg == pytest.approx(-60.0)   # its sign -1: + is its motor's CW (config.py sign)


def test_move_joints_checks_every_target_before_sending_any(can, fake, tmp_path):
    arm = homed(Arm(can, settings=settings.defaults().with_joint("elbow_pitch", max_deg=144.0),
                    homing_path=tmp_path / "homing.json"), fake)
    arm.request_all(bytes([Cmd.ENABLE, 1]))
    sent_before = len(fake.received)
    with pytest.raises(LimitError):
        arm.move_joints({"base_yaw": 0.0, "elbow_pitch": 150.0}, 10.0, 2)   # the elbow's saved limit is 144
    with pytest.raises(LimitError):
        arm.move_joints({"base_yaw": 0.0}, 10.0, 2, limits={"base_yaw": JointLimits(max_deg=-100.0)})
    time.sleep(0.05)
    assert len(fake.received) == sent_before   # nothing went out


def test_move_joints_moves_each_board_to_its_counts(arm, fake):
    arm.request_all(bytes([Cmd.ENABLE, 1]))
    accepted = arm.move_joints({"elbow_pitch": 1.0, "wrist_pitch": 10.0}, {"elbow_pitch": 16.0, "wrist_pitch": 30.0}, 2)
    assert accepted == {"elbow_pitch": True, "wrist_pitch": True}
    sign = {j.name: j.sign for j in JOINTS}            # which way each board counts: the table's, as it is measured
    assert fake.boards[3].position == sign["elbow_pitch"] * 1024
    assert fake.boards[5].position == sign["wrist_pitch"] * round(10 * 16384 / 360 * 4.5)
    assert fake.sent_to(3)[-1][1:3] == (60).to_bytes(2, "big")   # 16 deg/s at 22.5:1 = 60 RPM


# --- homing is the user's (homing.py, Arm.check_homing) -------------------------------------------------------------

@pytest.fixture
def unhomed(can, fake, tmp_path):
    return Arm(can, settings=settings.defaults(), homing_path=tmp_path / "homing.json")


def test_nothing_moves_until_the_users_homing_is_checked(unhomed, fake):
    sent_before = len(fake.received)
    with pytest.raises(HomingError, match="not homed"):
        unhomed.move_joints({"elbow_pitch": 1.0}, 10.0, 2)
    for code in (Cmd.MOVE_TO_AXIS, Cmd.MOVE_RELATIVE_AXIS, Cmd.SPEED, 0xFD, 0xFE):
        with pytest.raises(HomingError):
            unhomed.send_all(bytes([code, 0, 0, 0]))
    time.sleep(0.05)
    assert len(fake.received) == sent_before   # nothing went out
    assert unhomed.read_positions(timeout=REPLY_S)   # reading and stopping need no homing
    assert all(unhomed.emergency_stop().values())


def test_homing_zeroing_calibrating_and_restarting_are_the_users_only(arm, fake):
    sent_before = len(fake.received)
    for code in (Cmd.GO_HOME, Cmd.SET_ZERO, Cmd.SET_HOME_PARAMS, 0x9A, Cmd.CALIBRATE, Cmd.RESTART,
                 Cmd.RESTORE_DEFAULTS):
        with pytest.raises(HomingError, match="the user's"):
            arm.request_all(bytes([code]))
    time.sleep(0.05)
    assert len(fake.received) == sent_before


def test_the_check_names_every_joint_whose_homing_does_not_hold(unhomed, fake):
    with pytest.raises(HomingError, match="not homed"):
        unhomed.check_homing()                                # no record: the user never homed
    record_homing(fake, unhomed.homing_path, wrist_roll=None, base_yaw={"sign": 1})
    fake.boards[3].position += 2000                           # the elbow moved since the record
    with pytest.raises(HomingError) as e:
        unhomed.check_homing()
    text = str(e.value)
    assert "wrist_roll: not homed" in text and "base_yaw: homed with sign +1" in text
    assert "elbow_pitch: its encoder reads" in text and "shoulder_pitch" not in text
    assert not unhomed.homed
    unhomed.homing_path.write_text("{not json")
    with pytest.raises(HomingError, match="not a homing record"):
        unhomed.check_homing()


def test_a_power_cut_since_the_record_fails_the_check(unhomed, fake):
    record_homing(fake, unhomed.homing_path)
    for board in fake.boards.values():
        board.encoder_offset = 9000   # after power-on 0x31 reads the encoder's own angle (fake.py)
    with pytest.raises(HomingError, match="lost power"):
        unhomed.check_homing()


def test_a_held_homing_lets_moves_out_and_angles_count_from_it(can, fake, tmp_path):
    saved = settings.defaults().with_joint("elbow_pitch", home_deg=5.0)
    arm = Arm(can, settings=saved, homing_path=tmp_path / "homing.json")
    fake.boards[3].position = 4096                            # centre homing left the switch's middle here
    record_homing(fake, arm.homing_path, switch={"elbow_pitch": 4096})
    arm.check_homing()
    assert arm.homed
    assert arm.read_positions(["elbow_pitch"], REPLY_S)["elbow_pitch"].deg == pytest.approx(5.0)   # the home angle
    arm.request_all(bytes([Cmd.ENABLE, 1]))
    assert arm.move_joints({"elbow_pitch": 6.0}, 10.0, 2) == {"elbow_pitch": True}
    assert fake.boards[3].position == 4096 + 1024             # 1 deg past the home angle, at 1024 counts a degree


def test_leaving_the_arm_writes_the_encoders_last_readings_back(arm, fake):
    arm.request_all(bytes([Cmd.ENABLE, 1]))
    with arm:
        arm.move_joints({"elbow_pitch": 2.0}, 10.0, 2)
    record = homing.load(arm.homing_path)
    assert record["elbow_pitch"].counts == fake.boards[3].position == 2048
    assert record["base_yaw"].counts == 0 and record["elbow_pitch"].switch_counts == 0   # only the readings change


def test_an_arm_that_never_passed_the_check_writes_nothing(unhomed):
    with unhomed:
        pass
    assert not unhomed.homing_path.exists()
