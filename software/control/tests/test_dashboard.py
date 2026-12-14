"""The dashboard on simulated boards (fake.FakeBoard(simulate=True)): its checks, its safety rules, its tests, its
HTTP server. Nothing here reaches hardware."""

from __future__ import annotations

import http.client
import json
import subprocess
import threading
import time
from collections.abc import Callable, Generator, Iterator
from contextlib import contextmanager
from dataclasses import replace
from typing import Any

import can
import pytest

from robotic_arm import config, homing, settings
from robotic_arm.can_interface import CANInterface
from robotic_arm.dashboard import bench as bench_module
from robotic_arm.dashboard import bus as bus_module
from robotic_arm.dashboard import routines, server
from robotic_arm.dashboard import saved as saved_module
from robotic_arm.dashboard.bench import Bench, Refused
from robotic_arm.dashboard.bus import describe
from robotic_arm.dashboard.rig import Rig
from robotic_arm.dashboard.saved import ArmSettingsFile, HomingFile, SavedJoints
from robotic_arm.dashboard.shaping import Profile
from robotic_arm.fake import FakeBoard, FakeBoards
from robotic_arm.motor_driver import INT24_MAX, Cmd, MotorDriver
from robotic_arm.settings import BoardSettings

ELBOW = 3


@pytest.fixture(autouse=True)
def board_settles_at_once(monkeypatch: pytest.MonkeyPatch) -> None:
    """A board that came on is read for its settings at once (no BOARD_SETTLE_S): the tests that time it set theirs."""
    monkeypatch.setattr(bench_module, "BOARD_SETTLE_S", 0.0)


def wait_until(pred: Callable[[], object], timeout: float = 3.0) -> None:
    deadline = time.monotonic() + timeout
    while not pred():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        time.sleep(0.01)


def known[T](value: T | None) -> T:
    """`value`, failing the test where it is None (a read the board did not answer)."""
    assert value is not None
    return value


def zeroed(b: Bench) -> bool:
    """The board's automatic Set zero, when it came on, is done: moves may go out."""
    return not b._zero_pending and not b._zeroing


@pytest.fixture
def sim(channel: str) -> Iterator[FakeBoards]:
    with server.fake_boards(channel) as boards:
        yield boards


@pytest.fixture
def bench(channel: str, sim: FakeBoards) -> Iterator[Bench]:
    can = CANInterface(channel, "virtual", bitrate=None)
    b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
    wait_until(lambda: b.readout.counts is not None and zeroed(b))
    yield b
    b.close()
    can.close()


def frames(sim: FakeBoards, code: int, can_id: int = ELBOW) -> list[bytes]:
    return [f for f in sim.sent_to(can_id) if f[0] == code]


def run(bench: Bench, kind: str, answers: list[str] | None = None, timeout: float = 15.0, **params) -> routines.Routine:
    r = routines.start(bench, kind, params)
    answers = list(answers or [])
    deadline = time.monotonic() + timeout
    while r.active:
        bench.touch()                                    # the page's pings: past 2 s of silence the bench stops it
        if r.question is not None and answers:
            r.answer(answers.pop(0))
        assert time.monotonic() < deadline, f"{kind} still {r.status}: {r.progress}"
        time.sleep(0.02)
    return r


def bench_mode(bench: Bench, rpm: float = 600) -> None:
    bench.set_mode("bench")
    bench.set_speed_limits(bench_rpm=rpm)
    bench.enable(True)


# --- the simulated boards -------------------------------------------------------------------------------------------


def test_a_simulated_move_takes_time_and_answers_twice(channel):
    with FakeBoards(channel, [FakeBoard(1, simulate=True)]) as fake, CANInterface(channel, "virtual", bitrate=None) as can:
        motor = MotorDriver(can, 1)
        assert motor.enable(True)
        assert motor.move_to_axis(0x4000, 600, 200)    # one motor turn at 600 RPM: about 0.1 s plus the ramps
        assert 0 <= fake.boards[1].position < 0x4000
        done = motor.wait_reply(Cmd.MOVE_TO_AXIS, 2.0)
        assert done is not None and done.status == 2
        assert motor.read_encoder() == 0x4000
        assert motor.move_to_axis(100 * 0x4000, 300, 100)
        time.sleep(0.2)
        assert known(motor.read_speed()) > 0
        assert motor.move_to_axis(0, 0, 0)               # 11.4.2: speed 0, acc 0 stops at once
        assert motor.wait_stopped(1.0)
        assert 0x4000 < known(motor.read_encoder()) < 100 * 0x4000


def test_the_switch_zone_reads_on_in1_and_homing_zeroes_at_its_edge(channel):
    with FakeBoards(channel, [FakeBoard(1, simulate=True, switch_zone=(-1000, -500), io=1)]), \
            CANInterface(channel, "virtual", bitrate=None) as can:
        motor = MotorDriver(can, 1)
        motor.enable(True)
        assert known(motor.read_io()) & 1 == 1
        motor.move_to_axis(-700, 600, 0)
        motor.wait_reply(Cmd.MOVE_TO_AXIS, 2.0)
        time.sleep(0.02)
        assert known(motor.read_io()) & 1 == 0                  # inside: low, as a KY-003 pulls it
        assert motor.go_home() == 1
        assert motor.read_encoder() == 0                 # the zone's edge is the new zero ...
        motor.move_to_axis(-100, 600, 0)
        motor.wait_reply(Cmd.MOVE_TO_AXIS, 2.0)
        time.sleep(0.02)
        assert known(motor.read_io()) & 1 == 0                  # ... and the zone did not move with it


# --- checks before sending --------------------------------------------------------------------------------------------


def test_joint_mode_checks_every_move_before_sending(bench, sim):
    bench.check(150, 5, 2)                               # no reference, no limit set: open (from the encoder's zero)
    bench.set_reference(0.0)                             # a reference: the arm's saved limits (here: none, open)
    bench.check(150, 5, 2)                               # config.JOINTS' 144 is the CAD's: it caps nothing
    bench.set_limit("max", 144.0)
    bench.enable(True)
    with pytest.raises(Refused, match="outside the limits"):
        bench.move_to(150, 5, 2)                         # the arm's saved 144
    with pytest.raises(Refused, match="cap"):
        bench.move_to(5, 61, 2)                          # past the 60 deg/s cap
    bench.set_speed_limits(joint_speed=10)
    with pytest.raises(Refused, match="cap"):
        bench.move_to(5, 11, 2)
    with pytest.raises(Refused, match="gearing"):
        bench.set_speed_limits(joint_speed=801)          # past the motor's 3000 RPM through the elbow's 22.5:1
    bench.set_limit("max", 10.0)
    with pytest.raises(Refused, match="outside the limits"):
        bench.move_to(15, 5, 2)                          # past your own max
    assert frames(sim, Cmd.MOVE_TO_AXIS) == []
    bench.move_to(2, 10, 2)
    sent = frames(sim, Cmd.MOVE_TO_AXIS)[-1]
    assert int.from_bytes(sent[1:3], "big") == 37        # 10 deg/s is 37.5 RPM: rounded DOWN, never past the cap
    assert int.from_bytes(sent[4:7], "big", signed=True) == round(2 * bench.joint().counts_per_deg)


def test_limits_off_means_free_movement(bench, sim):
    bench.set_reference(0.0)                             # the arm's saved limits apply
    bench.set_limit("max", 144.0)
    with pytest.raises(Refused, match="outside the limits"):
        bench.check(150, 5, 2)
    bench.set_limits_on(False)
    assert bench.check(150, 5, 2)[0] == round(150 * bench.joint().counts_per_deg)
    assert bench.window() == (None, None)
    with pytest.raises(Refused, match="cap"):
        bench.check(150, 61, 2)                          # the speed cap stays
    bench.set_limits_on(True)
    with pytest.raises(Refused, match="outside the limits"):
        bench.check(150, 5, 2)


def test_with_a_reference_the_limits_are_the_arms_saved_ones_written_at_once(channel, sim, tmp_path):
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults(), path)
    with bench_on(channel, joint_speed=60.0, arm_settings=ArmSettingsFile.open(path)) as b:
        wait_until(lambda: b.readout.counts is not None and zeroed(b))
        assert "for this run" in b.set_limit("max", 30.0)   # no reference: this run's own, not saved
        assert settings.load(path).joint("elbow_pitch").max_deg is None
        b.set_reference(0.0)                             # the saved ones apply: nothing saved, open
        view = b.limit_view()
        assert view["arm"] and not view["min_set"] and not view["max_set"]
        assert (view["min"], view["max"]) == (None, None)   # the run's 30 is gone; the CAD's -47 / 144 cap nothing
        assert any("they replace this run's" in n["text"] for n in b.notices)
        assert b.set_limit("min", here=True) == "min saved: 0.00°"   # where the joint is, in the file at once
        assert b.set_limit("max", 100.123) == "max saved: 100.12°"
        saved = settings.load(path).joint("elbow_pitch")
        assert (saved.min_deg, saved.max_deg) == (0.0, 100.12)
        with pytest.raises(Refused, match="saved max"):
            b.check(110, 5, 2)
        assert b.set_limit("min", -50.0) == "min saved: -50.00°"   # past the CAD's -47: the arm's own, from the arm
        with pytest.raises(Refused, match="below the max"):
            b.set_limit("min", 100.5)
        assert b.set_limit("max", None) == "max cleared: open (no limit that side)"   # ×
        assert settings.load(path).joint("elbow_pitch").max_deg is None
        b.check(150, 5, 2)                               # open that side
        with pytest.raises(Refused, match=r"outside the limits \(-50.00 .. open\)"):
            b.check(-60, 5, 2)
        b.set_mode("bench")
        with pytest.raises(Refused, match="joint mode"):
            b.set_limit("max", 90.0)                     # they are the joint's degrees
        assert b.limit_view()["arm"]                     # ... and still apply, in motor degrees
        b.set_mode("joint")
        b.clear_reference()                              # no reference: the saved limits pause
        assert not b.limit_view()["arm"]
        b.check(150, 5, 2)
        assert any("saved limits pause" in n["text"] for n in b.notices)


def test_limits_set_here_follow_the_position_not_the_units(bench, sim):
    bench_mode(bench)
    seq = bench.move_to(90, 600, 250)
    bench.wait_motion_end(seq, 2.0, threading.Event())
    wait_until(lambda: bench.readout.counts == 0x1000)
    bench.set_limit("max", here=True)                    # 90 deg of the motor
    bench.set_limit("min", -45.0)
    assert bench.limit_view() == {"on": True, "min": -45.0, "max": 90.0, "arm": False, "min_set": True,
                                  "max_set": True, "preset": None, "home": 0.0, "home_set": False}
    with pytest.raises(Refused, match="outside the limits"):
        bench.check(100, 60, 2)
    with pytest.raises(Refused, match="at the max limit"):
        bench.jog(1, 60, 2)                              # at the max: no jog further that way
    with pytest.raises(Refused, match="below"):
        bench.set_limit("min", 120.0)                    # min above max
    bench.set_mode("joint")                              # the same physical limits in joint units (sign -1 flips them)
    bench.set_sign(-1)
    view = bench.limit_view()
    cpd = bench.joint().counts_per_deg
    assert view["min"] == pytest.approx(-0x1000 / cpd) and view["max"] == pytest.approx(0x800 / cpd)   # sign -1
    bench.set_zero()                                     # the encoder's zero moves: the limits move with it
    assert bench.limits.count_hi == 0 and bench.limits.count_lo == round(-45 / 360 * 0x4000) - 0x1000
    bench.homed()                                        # homing moves the zero by an unknown amount: cleared,
    assert bench.limits.count_lo is None and bench.limits.count_hi is None   # and the arm's saved limits apply
    assert bench.limit_view()["arm"]


def test_bench_mode_speed_cap(bench, sim):
    bench.set_mode("bench")
    bench.enable(True)
    with pytest.raises(Refused, match="cap"):
        bench.move_to(90, 100, 2)                        # the 60 RPM default
    with pytest.raises(Refused):
        bench.set_speed_limits(bench_rpm=1001)           # the manual's 1000 RPM ceiling
    bench.set_speed_limits(bench_rpm=1000)
    assert bench.speed_cap() == 1000
    bench.set_speed_limits(bench_rpm=600)
    seq = bench.move_to(90, 600, 250)
    assert bench.wait_motion_end(seq, 2.0, threading.Event()) == 2
    assert bench.fresh_counts() == round(90 / 360 * 0x4000)


def test_the_page_raises_the_joint_speed_limit_past_its_start_to_the_motors_ceiling(bench):
    assert bench.speed_cap() == 60                       # the start (--max-joint-speed)
    assert bench.joint_speed_ceiling() == pytest.approx(266.667, abs=1e-3)   # 1000 RPM through the elbow's 22.5:1
    bench.set_speed_limits(joint_speed=200)
    assert bench.speed_cap() == 200
    bench.set_speed_limits(joint_speed=266.6)
    with pytest.raises(Refused, match="0..266.6 deg/s"):
        bench.set_speed_limits(joint_speed=267)
    bench.select("wrist_roll", ELBOW)                    # another gearing: back to the start, not the elbow's 266
    assert bench.joint_speed_ceiling() == pytest.approx(3000)   # 1000 RPM through the wrist roll's 2:1
    assert bench.speed_cap() == 60
    bench.set_speed_limits(joint_speed=2000)
    bench.select("wrist_roll", ELBOW)                    # the same joint: kept
    assert bench.speed_cap() == 2000


@contextmanager
def bench_on(channel: str, joint: str = "elbow_pitch", **kwargs: Any) -> Generator[Bench]:
    """A bench on its own bus, closed after: one dashboard run."""
    can = CANInterface(channel, "virtual", bitrate=None)
    b = Bench(can, joint=joint, **kwargs)
    try:
        yield b
    finally:
        b.close()
        can.close()


def test_each_joint_starts_at_its_saved_speed_limit_speed_and_smoothing(channel):
    arm = ArmSettingsFile(settings.defaults()
                          .with_joint("elbow_pitch", max_speed_dps=200.0, speed_dps=12.0, acc=100,
                                      smoothing={"kind": "scurve", "ease_s": 1.0})
                          .with_joint("wrist_roll", max_speed_dps=2000.0, speed_dps=30.0, acc=200))
    with bench_on(channel, arm_settings=arm) as b:
        assert (b.speed_cap(), b.move_speed()) == (200, 12)
        assert (b.profile.kind, b.profile.ease_s, b.profile.acc) == ("scurve", 1.0, 100)
        assert b.unsaved() == []
        b.select("wrist_roll", ELBOW)                    # another joint: its own, nothing carried over
        assert (b.speed_cap(), b.move_speed(), b.profile) == (2000, 30, Profile(acc=200))
        b.set_mode("bench")
        assert (b.speed_cap(), b.move_speed()) == (60, bench_module.DEFAULT_SPEED["bench"])   # bench: this machine's
    with bench_on(channel, "wrist_roll", joint_speed=60.0, arm_settings=arm) as given:
        assert given.speed_cap() == 60                   # --max-joint-speed: every joint's start, whatever is saved
        assert given.unsaved() == ["max_speed_dps"]
    assert server.parse_args([]).max_joint_speed is None
    with bench_on(channel) as plain:                     # a Bench given no file: settings.defaults()
        assert (plain.speed_cap(), plain.move_speed()) == (bench_module.DEFAULT_JOINT_SPEED, 5.0)


def test_trial_values_are_marked_and_save_writes_them_with_the_board_settings(channel, sim, tmp_path):
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults(), path)
    with bench_on(channel, arm_settings=ArmSettingsFile.open(path)) as b:
        wait_until(lambda: b.board_now is not None)      # read off the board when it came on
        assert b.board_now == {"work_mode": 5, "current_ma": 1600, "microsteps": 16, "holding_current": 4}
        b.set_speed_limits(joint_speed=80)
        b.set_move_speed(20)
        b.set_profile(kind="scurve", acc=9)
        assert b.unsaved() == ["max_speed_dps", "speed_dps", "acc", "smoothing"]
        assert b.card()["unsaved"]
        assert settings.load(path).joint("elbow_pitch").max_speed_dps == 50   # nothing written yet
        text = b.save_arm_settings()
        assert text.startswith("Saved: speed limit 80 °/s, speed 20 °/s, board ramp 9, S-curve smoothstep 0.6 s")
        assert "board 5 SR_vFOC, 1600 mA, 16 microsteps, holding 50 %" in text
        saved = settings.load(path).joint("elbow_pitch")
        assert (saved.max_speed_dps, saved.speed_dps, saved.acc, saved.smoothing["kind"]) == (80, 20, 9, "scurve")
        assert saved.board == BoardSettings(work_mode=5, current_ma=1600, holding_current=4, microsteps=16)
        assert b.unsaved() == [] and not b.card()["unsaved"]
        assert settings.load(path).joint("wrist_roll") == settings.JointSettings()   # the other joints untouched
        b.set_mode("bench")
        b.set_move_speed(90)                             # bench mode's Speed: not the arm's
        assert b.unsaved() == []
    with bench_on(channel, arm_settings=ArmSettingsFile(settings.load(path))) as again:   # the next run starts there
        assert (again.speed_cap(), again.move_speed(), again.profile.kind) == (80, 20, "scurve")


def test_the_boards_own_settings_are_compared_with_the_saved_and_written_only_on_request(channel, sim):
    arm = ArmSettingsFile(settings.defaults().with_joint("elbow_pitch", board=BoardSettings(current_ma=2000)))
    with bench_on(channel, arm_settings=arm) as b:
        wait_until(lambda: b.board_now is not None)
        assert b.board_diff() == [{"field": "current_ma", "name": "working current", "board": 1600, "saved": 2000}]
        assert b.card()["board_differs"]
        assert any("differ from the arm's saved ones: working current 1600 mA (saved 2000 mA)" in n["text"]
                   for n in b.notices)
        assert frames(sim, 0x83) == []                   # told, not written
        assert b.write_saved_board() == "Wrote the saved board settings: working current 2000 mA"
        assert frames(sim, 0x83)[-1][1:3] == (2000).to_bytes(2, "big")
        assert b.board_diff() == [] and b.write_saved_board() == "the board has the saved settings already"
        b.write_setting(0x84, 32)                        # a setting the saved ones do not record: no difference
        assert b.board_now is not None and b.board_now["microsteps"] == 32 and b.board_diff() == []


def test_a_board_that_came_on_is_read_for_its_settings_only_once_it_settles(channel, monkeypatch):
    monkeypatch.setattr(bench_module, "BOARD_SETTLE_S", 1.5)
    booting = {0x82: b"\x05", 0x83: (160).to_bytes(2, "big"), 0x84: b"\x10", 0x9B: b"\x04"}   # as the arm's read
    board = FakeBoard(ELBOW, params=dict(booting))       # just after power-on: 160 mA, its own 1600 seconds later
    arm = ArmSettingsFile(settings.defaults().with_joint("elbow_pitch", board=BoardSettings(current_ma=1600)))
    with FakeBoards(channel, [board]) as sim, bench_on(channel, arm_settings=arm) as b:
        for came_on in ("first seen", "back from a power cut"):
            reads = len(frames(sim, Cmd.READ_PARAM))
            wait_until(lambda: b._online and b.readout.counts is not None)
            since = known(b._came_on_at)
            assert b.board_now is None, came_on
            assert len(frames(sim, Cmd.READ_PARAM)) == reads, came_on   # not read yet
            text = b.save_arm_settings()                 # Save keeps the saved ones: nothing read, nothing written
            assert "board settings not read (the board just came on: they are read 1.5 s after)" in text, came_on
            assert arm.joint("elbow_pitch").board == BoardSettings(current_ma=1600)
            assert len(frames(sim, Cmd.READ_PARAM)) == reads
            with pytest.raises(Refused, match="just came on"):
                b.write_saved_board()
            assert known(b.read_settings()["83"])["value"] == 160   # the Settings panel shows the board's answer ...
            assert b.board_now is None and not b.card()["board_differs"]   # ... and flags nothing
            board.params[0x83] = (1600).to_bytes(2, "big")   # settled
            wait_until(lambda: b.board_now is not None)
            assert time.monotonic() - since >= 1.5
            assert known(b.board_now)["current_ma"] == 1600 and b.board_diff() == []
            assert not any("differ from the arm's saved ones" in n["text"] for n in b.notices)
            board.respond = False                        # a power cut: back, it reads 160 mA again
            wait_until(lambda: not b._online, 2.5)
            board.params = dict(booting)
            board.respond = True


def test_bench_mode_values_stay_this_machines_and_an_older_files_joint_values_are_left_out(channel, tmp_path):
    path = tmp_path / "dashboard.json"
    path.write_text(json.dumps({"speed_limits": {"elbow_pitch": {"joint_speed": 200, "bench_rpm": 300},
                                                 "wrist_roll": {"bench_rpm": "fast"}},
                                "move_settings": {"elbow_pitch": {"speed": {"joint": 12, "bench": 40},
                                                                  "profile": {"acc": 100}}}}))
    with bench_on(channel, saved=SavedJoints(path)) as b:
        assert b.speed_cap() == bench_module.DEFAULT_JOINT_SPEED   # the file's joint values are the arm's now
        b.set_mode("bench")
        assert (b.speed_cap(), b.move_speed()) == (300, 40)
        b.set_speed_limits(bench_rpm=500)
        b.set_move_speed(250)
        b.set_mode("joint")
        b.set_speed_limits(joint_speed=100)              # joint mode's: a trial value, not this machine's
    assert json.loads(path.read_text()) == {"speed_limits": {"elbow_pitch": {"bench_rpm": 500.0}},
                                            "move_settings": {"elbow_pitch": {"speed": {"bench": 250.0}}}}
    path.write_text("{not json")
    broken = SavedJoints(path)
    assert broken.bench_rpm("elbow_pitch") is None and "unreadable" in (broken.problem or "")
    broken.put_bench_rpm("elbow_pitch", 90)              # the page's next change writes the file afresh
    assert SavedJoints(path).bench_rpm("elbow_pitch") == 90
    assert sorted(p.name for p in tmp_path.iterdir()) == ["dashboard.json"]   # the temporary file replaced it


def test_a_value_the_files_cannot_take_holds_for_the_run_and_says_so(channel, sim, tmp_path):
    (tmp_path / "blocker").write_text("")                # a file where the folder should be
    arm = ArmSettingsFile(settings.defaults(), tmp_path / "blocker" / "arm_settings.json")
    with bench_on(channel, saved=SavedJoints(tmp_path / "blocker" / "dashboard.json"), arm_settings=arm) as b:
        wait_until(lambda: b.readout.counts is not None and zeroed(b))
        b.set_mode("bench")
        b.set_speed_limits(bench_rpm=100)
        assert b.speed_cap() == 100
        assert any("Bench speed limit set, but not saved" in n["text"] for n in b.notices)
        b.set_mode("joint")
        b.set_reference(0.0)
        assert "this run only: not written" in b.set_limit("max", 50.0)
        assert b.limit_view()["max"] == pytest.approx(50.0, abs=0.01)   # it holds for this run
        assert "this run only: not written" in b.save_arm_settings()


def test_a_saved_smoothing_the_dashboard_cannot_take_keeps_the_default_and_says_so(channel):
    arm = ArmSettingsFile(settings.defaults().with_joint("elbow_pitch", smoothing={"curve": "jerky", "ease_s": 2.0}))
    with bench_on(channel, arm_settings=arm) as b:
        assert b.profile == Profile(ease_s=2.0)          # the one good value kept, the curve the default
        assert "curve" in (b.smoothing_problem or "")
        assert b.unsaved() == ["smoothing"]              # what the page holds is not what is saved: Save mends it


def test_a_simulated_run_reads_the_arms_settings_and_writes_nothing(monkeypatch, tmp_path):
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults().with_joint("elbow_pitch", max_deg=100.0), path)
    monkeypatch.setattr(settings, "DEFAULT_PATH", path)
    fake = ArmSettingsFile.open(write=False)
    assert fake.joint("elbow_pitch").max_deg == 100.0 and fake.path is None
    fake.update("elbow_pitch", max_deg=90.0)
    assert settings.load(path).joint("elbow_pitch").max_deg == 100.0
    path.write_text("{}")
    with pytest.raises(SystemExit, match="cannot be used"):   # no dashboard without the arm's limits
        server.main(["--fake", "--no-browser", "--no-scan", "--port", "0"])


def test_the_page_says_when_the_saved_file_is_not_committed(tmp_path, monkeypatch):
    def git(*args: str) -> None:
        subprocess.run(["git", "-c", "user.name=test", "-c", "user.email=test@example.invalid", "-c",
                        "commit.gpgsign=false", "-c", "core.hooksPath=/dev/null", *args],
                       cwd=tmp_path, check=True, capture_output=True)

    git("init", "-q")
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults(), path)
    git("add", "arm_settings.json")
    git("commit", "-qm", "settings")
    monkeypatch.setattr(saved_module, "GIT_CHECK_S", 0.05)
    arm = ArmSettingsFile.open(path)
    wait_until(lambda: arm.uncommitted() is False)
    arm.update("elbow_pitch", max_deg=100.0)
    wait_until(lambda: arm.uncommitted() is True)        # saved, not committed yet
    git("commit", "-qam", "limit")
    wait_until(lambda: arm.uncommitted() is False)       # committed by hand: the page's line goes
    assert ArmSettingsFile(settings.defaults()).uncommitted() is None   # a file not written: not known


def test_the_saved_limits_live_in_this_machines_settings_folder(monkeypatch, tmp_path):
    monkeypatch.setattr(homing.sys, "platform", "linux")
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    assert saved_module.default_path() == tmp_path / "robotic-arm" / "dashboard.json"
    assert saved_module.default_path(fake=True) == tmp_path / "robotic-arm" / "dashboard-fake.json"
    assert homing.default_path() == tmp_path / "robotic-arm" / "homing.json"   # the homing record beside it
    assert homing.default_path(fake=True) == tmp_path / "robotic-arm" / "homing-fake.json"
    monkeypatch.setattr(homing.sys, "platform", "win32")
    monkeypatch.setenv("APPDATA", str(tmp_path / "roaming"))
    assert saved_module.default_path() == tmp_path / "roaming" / "robotic-arm" / "dashboard.json"


def test_a_constant_speed_run_is_bench_modes_only_and_stops_at_a_limit(bench, sim):
    with pytest.raises(Refused, match="bench mode"):
        bench.run(False, 30, 2)
    bench_mode(bench)
    bench.set_limit("min", -90.0)
    bench.set_limit("max", 90.0)
    bench.run(False, 300, 200)                           # CCW: the fake counts up
    wait_until(lambda: bench.motion is None and bench.readout.status == 1, 3.0)
    stops = [f for f in frames(sim, Cmd.SPEED) if f[1] & 0x0F == 0 and f[2] == 0]
    assert len(stops) == 1                               # the limit's ramped F6 stop, sent once
    assert sum("reached a limit" in n["text"] for n in bench.notices) == 1
    # crossing 90 deg while ramping up at acc 200 (~100 RPM there), the same ramp down coasts as far again (~180 deg),
    # plus up to a poll or two before the tick sees it
    assert 90 < bench.readout.counts * 360 / 0x4000 < 260


def test_the_raw_box_refuses_what_moves(bench, sim):
    for text in ("F5 00 10 02 00 00 10", "f6 01 00 02", "91", "80 00"):
        with pytest.raises(Refused, match="moves the motor"):
            bench.raw(text)
    assert not any(f[0] in (0xF5, 0xF6, 0x91, 0x80) for f in sim.sent_to(ELBOW))
    assert bench.raw("40")["reply"].startswith("40 ")


def test_a_factory_reset_goes_only_through_its_button(bench, sim):
    for text in ("3F", "3f 00"):
        with pytest.raises(Refused, match="factory reset"):
            bench.raw(text)
    assert not any(f[0] == 0x3F for f in sim.sent_to(ELBOW))
    assert bench.write_setting(0x3F) == "restore factory defaults: status 1"   # the Danger section's button
    assert [f[:-1] for f in sim.sent_to(ELBOW) if f[0] == 0x3F] == [b"\x3f"]     # once, no data (check byte off)


# --- the safety rules ----------------------------------------------------------------------------------------------------


def test_a_jog_stops_when_its_keepalives_stop(bench, sim):
    bench_mode(bench, 300)                               # no limits set: the jog's target is its lead ahead
    bench.jog(1, 300, 200)
    time.sleep(0.15)
    assert bench.jog(1, 300, 200) == "jogging"           # a keep-alive, then none
    wait_until(lambda: any(f[1:3] == b"\x00\x00" for f in frames(sim, Cmd.MOVE_TO_AXIS)), 1.5)
    wait_until(lambda: bench.readout.status == 1 and bench.readout.speed_rpm == 0, 3.0)
    assert 0 < bench.readout.counts < 10 * 0x4000        # stopped well short of its 10-turn lead


def test_a_long_jog_moves_its_target_on(bench, sim, monkeypatch):
    from robotic_arm.dashboard import bench as bench_module

    monkeypatch.setattr(bench_module, "JOG_LEAD_S", 0.2)   # a short lead: the keep-alives must move it on
    bench_mode(bench, 300)
    lead = 300 * 0x4000 / 60 * 0.2                         # acc 255: braking is short, the lead sets the target
    end = time.monotonic() + 0.9
    bench.jog(1, 300, 255)
    while time.monotonic() < end:
        time.sleep(0.1)
        bench.jog(1, 300, 255)
    assert bench.readout.counts > 1.5 * lead              # well past the first target
    targets = [int.from_bytes(f[4:7], "big", signed=True) for f in frames(sim, Cmd.MOVE_TO_AXIS) if f[1:3] != b"\x00\x00"]
    assert len(targets) >= 3 and targets == sorted(targets)
    bench.jog_release()
    wait_until(lambda: bench.readout.status == 1 and bench.readout.speed_rpm == 0, 3.0)


def test_the_page_going_silent_halts_motion(bench, sim):
    bench_mode(bench, 60)
    bench.move_to(300, 60, 2)
    time.sleep(0.2)
    bench._last_page = time.monotonic() - 10
    wait_until(lambda: frames(sim, Cmd.EMERGENCY_STOP), 1.0)
    wait_until(lambda: bench.readout.status == 1, 1.0)
    assert bench.readout.counts < round(300 / 360 * 0x4000)
    assert any("silent" in n["text"] for n in bench.notices)


def test_stop_sends_f7_ahead_of_the_position_stop(bench, sim):
    assert bench.halt() is True
    codes = [f[0] for f in sim.sent_to(ELBOW)]
    i = len(codes) - 1 - codes[::-1].index(Cmd.EMERGENCY_STOP)
    assert Cmd.MOVE_TO_AXIS in codes[i + 1:]             # F7 went out first, then the F5 stop


def test_a_board_back_from_silence_loses_the_reference(bench, sim):
    bench.set_reference(10.0)
    sim.boards[ELBOW].respond = False
    wait_until(lambda: not bench._online, 2.5)
    assert bench.zero_deg is not None
    sim.boards[ELBOW].respond = True
    wait_until(lambda: bench._online, 2.0)
    wait_until(lambda: bench.zero_deg is None, 1.0)


def recorded(path, counts: int, switch: int = 4096, **changes) -> HomingFile:
    """The elbow homed by the user (centre homing: the switch's middle `switch` counts from the encoder's zero), its
    encoder left at `counts` - as the dashboard or another program wrote the record before it closed."""
    sign = next(j.sign for j in config.JOINTS if j.name == "elbow_pitch")
    entry = homing.Homed(ELBOW, sign, switch, counts, "centre homed", "2026-12-06 21:00:00")
    homing.save({"elbow_pitch": replace(entry, **changes)}, path)
    return HomingFile(path)


def test_a_recorded_homing_that_holds_is_kept_instead_of_zeroing(channel, tmp_path):
    board = FakeBoard(ELBOW, simulate=True, position=5000)   # stayed powered: where the last program left it
    record = recorded(tmp_path / "homing.json", counts=5000)
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0, homing_file=record)
        try:
            wait_until(lambda: not b._first_on and zeroed(b))
            assert frames(sim, Cmd.SET_ZERO) == []                      # not zeroed: the homing is kept
            assert b.card()["homed"] and "kept" in b.reference
            assert b.zero_deg == pytest.approx(-b.sign * 4096 / b.joint().counts_per_deg)   # home angle 0 at 4096
            decided, entry = b.homing_entry()
            assert decided and entry is not None and entry.switch_counts == 4096 and entry.counts == 5000
        finally:
            b.close()


def test_a_recorded_homing_that_does_not_hold_is_zeroed_as_before(channel, tmp_path):
    board = FakeBoard(ELBOW, simulate=True, position=5000, encoder_offset=9000)   # power cut: its own angle again
    record = recorded(tmp_path / "homing.json", counts=5000)
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0, homing_file=record)
        try:
            wait_until(lambda: zeroed(b) and b.readout.counts == 0)
            assert len(frames(sim, Cmd.SET_ZERO)) == 1 and b.zero_deg is None
            assert b.homing_entry() == (True, None)                     # the record drops it
            assert any("no longer holds" in n["text"] for n in b.notices)
        finally:
            b.close()


def test_the_rig_records_the_users_homing_and_drops_it_when_lost(channel, sim, tmp_path):
    path = tmp_path / "homing.json"
    homing.save({"base_yaw": homing.Homed(1, -1, 0, 7, "homed", "2026-12-06 20:00:00")}, path)   # not on the page
    can = CANInterface(channel, "virtual", bitrate=None)
    r = Rig(can, joint_speed=60.0, homing_file=HomingFile(path))
    try:
        r.add_motor("elbow_pitch", ELBOW)
        b = r.bench()
        wait_until(lambda: b.readout.counts is not None and zeroed(b))
        r.sync_homing()
        assert set(homing.load(path)) == {"base_yaw"}                  # the elbow is not homed: nothing for it
        b.homed()                                                        # the board's own homing succeeded
        r.sync_homing()
        saved_now = homing.load(path)
        assert saved_now["elbow_pitch"].switch_counts == 0 and saved_now["elbow_pitch"].how == "homed"
        assert saved_now["base_yaw"].counts == 7                        # a joint not on the page keeps its entry
        sim.boards[ELBOW].position = 500
        wait_until(lambda: b.readout.counts == 500)
        b.set_zero()                            # Set zero keeps a homing: the switch's place follows the zero
        r.sync_homing()
        assert homing.load(path)["elbow_pitch"].switch_counts == -500
        b.set_sign(-b.sign)                     # the encoder counts the other way: the homing is gone
        r.sync_homing()
        assert set(homing.load(path)) == {"base_yaw"}
    finally:
        r.close()
        can.close()


def test_closing_the_rig_writes_the_encoders_last_readings(channel, sim, tmp_path):
    path = tmp_path / "homing.json"
    can = CANInterface(channel, "virtual", bitrate=None)
    r = Rig(can, joint_speed=60.0, homing_file=HomingFile(path))
    try:
        r.add_motor("elbow_pitch", ELBOW)
        b = r.bench()
        wait_until(lambda: b.readout.counts is not None and zeroed(b))
        b.homed()
        r.sync_homing()
        sim.boards[ELBOW].position = 10                                 # moved a little: under the write threshold
        wait_until(lambda: b.readout.counts == 10)
        r.sync_homing()
        assert homing.load(path)["elbow_pitch"].counts == 0             # not written for so little ...
    finally:
        r.close()
        can.close()
    assert homing.load(path)["elbow_pitch"].counts == 10                # ... until the dashboard closed


def test_a_board_that_comes_on_gets_its_zero_set_so_moves_land(channel):
    # after power-on 0x31 reads the encoder's own angle while F5 counts from the power-on spot (V1.0.9, 1551 counts)
    board = FakeBoard(ELBOW, simulate=True, encoder_offset=1551)
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: zeroed(b) and b.readout.counts == 0)
            assert board.encoder_offset == 0 and len(frames(sim, Cmd.SET_ZERO)) == 1
            b.enable(True)
            seq = b.move_to(1.0, 5, 2)
            assert b.wait_motion_end(seq, 3.0, threading.Event()) is not None
            wait_until(lambda: b.readout.counts is not None
                       and abs(b.readout.counts - round(b.joint().counts_per_deg)) <= 2)   # not 1551 off
        finally:
            b.close()


def test_no_move_before_a_board_that_came_on_is_zeroed(channel):
    board = FakeBoard(ELBOW, status=3)                   # not stopped yet: the zero waits
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: b._online and b.readout.status == 3)
            with pytest.raises(Refused, match="just came on"):
                b.move_to(1.0, 5, 2)
            assert frames(sim, Cmd.SET_ZERO) == [] and frames(sim, Cmd.MOVE_TO_AXIS) == []
            board.status = 1
            wait_until(lambda: zeroed(b))
            assert len(frames(sim, Cmd.SET_ZERO)) == 1
            board.respond = False                        # a power cut: back, it reads its own angle again
            wait_until(lambda: not b._online, 2.5)
            assert b.worker.skipped_reads(ELBOW) == []   # silent: its reads are not taken as unsupported
            board.encoder_offset = 700
            board.respond = True
            wait_until(lambda: zeroed(b) and len(frames(sim, Cmd.SET_ZERO)) == 2 and b.readout.counts == 0, 2.0)
            assert board.encoder_offset == 0
        finally:
            b.close()


def test_a_board_that_misses_the_first_set_zeros_gets_it_again(channel):
    board = FakeBoard(ELBOW, encoder_offset=1551, ignore={Cmd.SET_ZERO: 2})   # just powered: deaf to the first two
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: zeroed(b) and b.readout.counts == 0, 5.0)
            assert len(frames(sim, Cmd.SET_ZERO)) == 3 and board.encoder_offset == 0
            assert [n["text"] for n in b.notices][-1] == "Zero set: the board just came on (try 3)"
        finally:
            b.close()


def test_a_late_set_zero_reply_counts(channel):
    # the arm's shoulder board, just powered, answered its 0x92 1.4-1.8 s late
    board = FakeBoard(ELBOW, encoder_offset=1551, delay={Cmd.SET_ZERO: 0.4})
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: zeroed(b) and b.readout.counts == 0, 5.0)
            assert len(frames(sim, Cmd.SET_ZERO)) == 1 and board.encoder_offset == 0
            assert [n["text"] for n in b.notices][-1] == "Zero set: the board just came on (it answered late)"
        finally:
            b.close()


def test_a_set_zero_answered_after_the_tries_ended_counts(channel, monkeypatch):
    monkeypatch.setattr(bench_module, "ZERO_WINDOW_S", 0.5)
    board = FakeBoard(ELBOW, encoder_offset=1551, delay={Cmd.SET_ZERO: 1.5})
    with FakeBoards(channel, [board]), CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: b._zero_failed and not b._zeroing, 3.0)
            wait_until(lambda: not b._zero_failed, 3.0)  # the late status 1
            assert [n["text"] for n in b.notices][-1] == "Zero set: the board answered a Set zero late"
            b.touch()
            b.enable(True)
            b.move_to(1.0, 5, 2)
        finally:
            b.close()


def test_moves_wait_for_set_zero_when_every_automatic_one_failed(channel, monkeypatch):
    monkeypatch.setattr(bench_module, "ZERO_WINDOW_S", 1.5)
    board = FakeBoard(ELBOW, encoder_offset=1551, ignore={Cmd.SET_ZERO: 99})
    with FakeBoards(channel, [board]) as sim, CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: b._zero_failed and not b._zeroing, 5.0)
            assert len(frames(sim, Cmd.SET_ZERO)) >= 2
            assert "could not be set in 1.5 s" in [n["text"] for n in b.notices][-1]
            b.enable(True)
            with pytest.raises(Refused, match="could not be set: press Set zero"):
                b.move_to(1.0, 5, 2)
            board.ignore.clear()
            b.set_zero()                                 # the user's Set zero: moves may go out
            b.touch()                                    # the page's ping: the tries took longer than PAGE_TIMEOUT_S
            b.move_to(1.0, 5, 2)
        finally:
            b.close()


def test_cancelling_a_test_stops_the_motor(bench, sim):
    bench_mode(bench, 60)
    r = routines.start(bench, "repeat", {"a": 0, "b": 300, "cycles": 3, "speed": 60, "acc": 2, "dwell": 0})
    wait_until(lambda: bench.readout.speed_rpm, 2.0)
    r.cancel.set()
    wait_until(lambda: not r.active, 2.0)
    assert r.status == "cancelled"
    wait_until(lambda: any(f[1:3] == b"\x00\x00" for f in frames(sim, Cmd.MOVE_TO_AXIS)), 1.0)
    wait_until(lambda: bench.readout.status == 1, 3.0)


# --- shaped (S-curve) moves ---------------------------------------------------------------------------------------------


def speeds_sent(sim: FakeBoards, after: int = 0) -> list[int]:
    """The RPMs of the F5 frames the elbow board got (from frame number `after` on), stops left out."""
    return [int.from_bytes(f[1:3], "big") for f in frames(sim, Cmd.MOVE_TO_AXIS)[after:] if f[1:3] != b"\x00\x00"]


def test_an_s_curve_move_eases_in_and_lands_on_its_target(bench, sim):
    bench_mode(bench)
    bench.set_profile(kind="scurve", curve="smoothstep", ease_s=0.3, rate_hz=100, follow_acc=250)
    seq = bench.move_to(720, 600, 2)                     # two motor turns
    assert bench.wait_motion_end(seq, 5.0, threading.Event()) is not None
    assert bench.fresh_counts() == 2 * 0x4000            # on the target exactly
    speeds = speeds_sent(sim)
    assert len(speeds) >= 10 and max(speeds) <= 600
    rising = speeds[: speeds.index(max(speeds)) + 1]
    assert rising == sorted(rising) and len(set(rising)) >= 5   # many small steps up, not one jump
    assert any(s[8] for s in bench.samples)              # the commanded speed was recorded for the graph


def test_an_s_curve_jog_eases_out_after_release(bench, sim):
    bench_mode(bench, 300)
    bench.set_profile(kind="scurve", curve="sine", ease_s=0.3, rate_hz=100, follow_acc=250)
    bench.jog(1, 300, 2)
    for _ in range(6):
        time.sleep(0.1)
        bench.jog(1, 300, 2)                             # keep-alives
    before = len(frames(sim, Cmd.MOVE_TO_AXIS))
    bench.jog_release()
    wait_until(lambda: bench.readout.status == 1 and bench.readout.speed_rpm == 0, 3.0)
    after = speeds_sent(sim, before)
    assert len(after) >= 5 and after == sorted(after, reverse=True)   # eased down in steps
    assert frames(sim, Cmd.MOVE_TO_AXIS)[-1][1:4] == b"\x00\x00\x00"  # then, at its floor speed, the immediate stop


def at_counts(bench: Bench, sim: FakeBoards, counts: int) -> None:
    """Put the simulated elbow at `counts` of its F5 coordinate and wait for the bench to read it."""
    sim.boards[ELBOW].position = counts
    wait_until(lambda: bench.readout.counts == counts and not bench._stale("counts", 0.1))


def test_the_end_of_the_boards_position_range_says_so_not_a_limit(bench, sim):
    bench_mode(bench, 600)
    bench.set_limits_on(False)
    at_counts(bench, sim, INT24_MAX + 8)                 # where the wrist roll stood, 512 motor turns out
    with pytest.raises(Refused, match="position range.*Set zero here.*or Run"):
        bench.jog(1, 60, 2)
    with pytest.raises(Refused, match="position range.*Set zero nearer"):
        bench.move_by(90, 60, 2)
    bench.jog(-1, 60, 2)                                 # back the other way: fine
    bench.jog_release()
    wait_until(lambda: bench.readout.status == 1, 2.0)
    at_counts(bench, sim, INT24_MAX - 10000)
    bench.set_limits_on(True)
    bench.set_limit("max", here=True)                    # your own limit short of the end: its message, as before
    with pytest.raises(Refused, match="at the max limit"):
        bench.jog(1, 60, 2)


def test_an_s_curve_jog_into_the_end_of_the_position_range_is_stopped_with_its_reason(bench, sim):
    bench_mode(bench, 600)
    bench.set_limits_on(False)
    bench.set_profile(kind="scurve", ease_s=0.2, follow_acc=250)
    at_counts(bench, sim, INT24_MAX - 3000)
    bench.jog(1, 60, 2)                                  # 60 RPM: 16384 counts/s, so the end in about 0.3 s
    deadline = time.monotonic() + 5.0
    with pytest.raises(Refused, match="position range"):
        while time.monotonic() < deadline:
            time.sleep(0.05)
            bench.jog(1, 60, 2)                          # keep-alives, until one is refused
    wait_until(lambda: bench.readout.status == 1, 3.0)
    assert INT24_MAX - bench_module.RANGE_END_COUNTS <= known(bench.readout.counts) <= INT24_MAX + 400
    assert bench._jog is None


def test_an_s_curve_jog_stops_on_a_board_that_runs_on_after_a_ramped_stop(bench, sim):
    sim.boards[ELBOW].ramped_stop_ignored = True         # as the arm's V1.0.6 elbow did, at 7 RPM
    bench_mode(bench, 300)
    bench.set_profile(kind="scurve", curve="sine", ease_s=0.3, rate_hz=100, follow_acc=250)
    bench.jog(1, 300, 2)
    for _ in range(4):
        time.sleep(0.1)
        bench.jog(1, 300, 2)
    bench.jog_release()
    wait_until(lambda: bench.readout.status == 1 and bench.readout.speed_rpm == 0, 2.0)
    assert not frames(sim, Cmd.EMERGENCY_STOP)           # the shaper's own immediate stop did it, no STOP needed


@pytest.mark.parametrize("ignored", [False, True])
def test_a_ramped_stop_that_does_not_take_gets_stops_frames(bench, sim, ignored):
    sim.boards[ELBOW].ramped_stop_ignored = ignored
    bench_mode(bench, 300)
    bench.jog(1, 300, 250)                               # the board's own ramp: a jog let go stops ramped
    for _ in range(4):
        time.sleep(0.1)
        bench.jog(1, 300, 250)
    bench.jog_release()
    t0 = time.monotonic()
    wait_until(lambda: bench.readout.status == 1 and bench.readout.speed_rpm == 0, 3.0)
    ran_on = any("ran on after a ramped stop" in n["text"] for n in bench.notices)
    assert ran_on == ignored and bool(frames(sim, Cmd.EMERGENCY_STOP)) == ignored
    if ignored:                                          # stopped within the ramp (~0.1 s here) + STOP_CHECK_S
        assert time.monotonic() - t0 < bench_module.STOP_CHECK_S + 0.5


def test_a_shaped_move_ends_when_the_board_settles_short(bench, sim):
    sim.boards[ELBOW].settle_short = 36                  # as the base's V1.0.9 board did, inside its arrival window
    bench_mode(bench)
    bench.set_profile(kind="scurve", ease_s=0.3, rate_hz=100)
    seq = bench.move_to(360, 600, 2)
    assert bench.wait_motion_end(seq, 5.0, threading.Event()) is not None
    assert bench.fresh_counts() == 0x4000 - 36
    r = run(bench, "repeat", a=0, b=90, cycles=1, speed=600, acc=250, dwell=0)
    assert r.status == "done", r.error                   # the test that timed out on the base


def test_microsteps_scale_every_speed_sent(bench, sim):
    sim.boards[ELBOW].params[0x84] = bytes([128])
    bench.microsteps, bench.board_now, bench._board_asked = None, None, 0.0
    wait_until(lambda: bench.microsteps == 128)          # read from the board by itself
    assert bench.speed_factor == 0.125                   # 9.1: at 128 a speed value of 1200 runs 150 RPM
    bench.set_reference(0.0)
    assert bench.check(5, 10, 2)[1] == 300               # 10 deg/s at the elbow: 37.5 RPM = 300 eighths, exactly
    bench_mode(bench)
    seq = bench.move_to(90, 60, 250)
    assert int.from_bytes(frames(sim, Cmd.MOVE_TO_AXIS)[-1][1:3], "big") == 480   # 60 RPM in eighths
    bench.wait_motion_end(seq, 3.0, threading.Event())
    assert bench.fresh_counts() == 0x1000
    bench.write_setting(0x84, 16)
    assert bench.speed_factor == 1.0 and bench.speed_to_rpm(60) == 60


def test_stop_leaves_no_shaped_speed_behind(bench, sim):
    bench_mode(bench, 300)
    bench.set_profile(kind="scurve", ease_s=1.0, rate_hz=100)
    bench.move_to(20 * 360, 300, 2)
    time.sleep(0.3)
    assert bench.halt() is True
    time.sleep(0.3)
    sent = sim.sent_to(ELBOW)
    last_stop = max(i for i, f in enumerate(sent) if f[0] == Cmd.EMERGENCY_STOP)
    assert not any(f[0] == Cmd.MOVE_TO_AXIS and f[1:3] != b"\x00\x00" for f in sent[last_stop:])
    assert bench._shaper is None and bench.readout.cmd_rpm is None


def test_a_stop_purges_the_moves_still_queued(channel):
    from robotic_arm.dashboard.bench import MOTION_CODES
    from robotic_arm.dashboard.bus import BusWorker

    with CANInterface(channel, "virtual", bitrate=None) as can:
        worker = BusWorker(can)                          # not started: the queue stays as built
        worker.send(1, bytes([Cmd.MOVE_TO_AXIS, 0, 60, 2, 0, 16, 0]))
        worker.send(1, bytes([Cmd.READ_ENCODER]))
        worker.send(2, bytes([Cmd.MOVE_TO_AXIS, 0, 60, 2, 0, 16, 0]))
        worker.send(1, bytes([Cmd.SPEED, 0, 30, 2]))
        assert worker.purge(1, MOTION_CODES) == 2
        assert [(i, d[0]) for i, d, _, _ in worker._out] == [(1, Cmd.READ_ENCODER), (2, Cmd.MOVE_TO_AXIS)]


def test_profile_pid_and_sampling_settings(bench, sim):
    for bad in ({"kind": "jerky"}, {"curve": "cubic"}, {"ease_s": 0}, {"rate_hz": 500}, {"follow_acc": 0}, {"acc": -1}):
        with pytest.raises(Refused):
            bench.set_profile(**bad)
    bench.set_profile(kind="scurve", curve="quintic", ease_s=1.2)
    assert (bench.profile.kind, bench.profile.curve, bench.profile.ease_s) == ("scurve", "quintic", 1.2)
    bench.write_pid("vfoc", kp=220, ki=100)
    assert sim.boards[ELBOW].params[0x96] == bytes([0, 0, 220, 0, 100])   # 5.3.1: 96 00 Kp Ki
    bench.write_pid("close", kd=250, kv=300)
    assert sim.boards[ELBOW].params[0x97] == bytes([1, 0, 250, 1, 44])     # 5.3.4: 97 01 Kd Kv
    with pytest.raises(Refused, match="together"):
        bench.write_pid("vfoc", kp=200)
    with pytest.raises(Refused, match="0..1024"):
        bench.write_pid("vfoc", kd=2000, kv=1)
    bench.set_poll_period(5)
    assert bench._poll_profile[2] == 0.005
    with pytest.raises(Refused):
        bench.set_poll_period(7)


# --- settings, scan ---------------------------------------------------------------------------------------------------


def test_settings_are_range_checked_and_the_can_id_followed(bench, sim):
    assert "1200" in bench.write_setting(0x83, 1200)
    assert sim.boards[ELBOW].params[0x83] == (1200).to_bytes(2, "big")
    with pytest.raises(Refused):
        bench.write_setting(0x83, 5000)
    with pytest.raises(Refused):
        bench.write_setting(0x8A, 1)                     # the bitrate is not one the page writes
    bench.write_setting(0x8B, 7)
    assert bench.can_id == 7 and bench.worker.poll_ids == [7]


@pytest.mark.parametrize("reply", ["old", "new", "none"])
def test_a_new_can_id_is_followed_whichever_id_replies(bench, sim, reply):
    board = sim.boards[ELBOW]
    board.can_id_reply = reply
    message = bench.write_setting(0x8B, 7)
    assert message.startswith("CAN id set to 7") and ("no reply" in message) == (reply == "none")
    assert sim.boards.get(7) is board and ELBOW not in sim.boards
    assert bench.can_id == 7 and bench.worker.poll_ids == [7]
    seen = bench.readout.updated.get("status", 0)
    wait_until(lambda: bench.readout.updated.get("status", 0) > seen)   # polled on the new id
    assert bench.card()["online"]


def test_a_can_id_another_board_answers_on_is_refused(bench, sim):
    with pytest.raises(Refused, match="answers on CAN id 2 already"):
        bench.write_setting(0x8B, 2)
    assert frames(sim, 0x8B) == [] and sim.boards[ELBOW].can_id == ELBOW
    assert bench.can_id == ELBOW and bench.worker.poll_ids == [ELBOW]


def test_a_can_id_change_nothing_answers_is_refused(bench, sim):
    sim.boards[ELBOW].respond = False
    with pytest.raises(Refused, match="nothing answers on 7, and board 3 sent no reply"):
        bench.write_setting(0x8B, 7)
    assert bench.can_id == ELBOW and bench.worker.poll_ids == [ELBOW]   # still polling the old id


@pytest.mark.parametrize("gap", [True, False])
def test_frames_to_one_board_go_apart_so_none_is_lost(channel, monkeypatch, gap):
    if not gap:
        monkeypatch.setattr(bus_module, "TX_GAP_S", 0.0)   # the fake does lose back-to-back frames
    board = FakeBoard(ELBOW, drop_within_s=0.0005)
    with FakeBoards(channel, [board]), CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: b._online)
            missed = b.worker.counts["missed"]
            time.sleep(1.0)
            assert (b.worker.counts["missed"] == missed) == gap
        finally:
            b.close()


def test_a_read_the_board_lacks_is_skipped_but_not_a_silent_boards(channel):
    board = FakeBoard(ELBOW, ignore={Cmd.READ_POWER: 10**6})   # 0x38 is V1.0.9's: the arm's V1.0.6 boards lack it
    with FakeBoards(channel, [board]), CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: b.worker.skipped_reads(ELBOW) == [Cmd.READ_POWER], 5.0)
            board.respond = False                        # switched off
            wait_until(lambda: not b._online, 2.5)
            time.sleep(0.3)
            assert b.worker.skipped_reads(ELBOW) == [Cmd.READ_POWER]
        finally:
            b.close()


def test_the_scan_finds_every_board(bench):
    found = bench.scan(1, 10)
    assert [f["can_id"] for f in found] == [1, 2, 3, 4, 5, 6]
    assert found[0]["firmware"] == "1.0.9"


def test_a_v1_0_6_board_reads_as_1_0_6(channel):
    board = FakeBoard(ELBOW, firmware=b"\x01\x00\x06", bootloader=None)   # 0x40 sends no boot version (the arm's)
    with FakeBoards(channel, [board]), CANInterface(channel, "virtual", bitrate=None) as can:
        b = Bench(can, joint="elbow_pitch", joint_speed=60.0)
        try:
            wait_until(lambda: b.readout.version is not None)
            assert b.readout.version == "1.0.6 (S42D_CAN)"
            assert b.scan(ELBOW, ELBOW)[0]["firmware"] == "1.0.6"
            r = run(b, "firmware")
            assert r.status == "done", r.error
            assert "firmware 1.0.6" in r.summary[0] and ["0x40 bootloader", "not sent (V1.0.9 sends it)"] in r.rows
        finally:
            b.close()


# --- the tests (routines) ---------------------------------------------------------------------------------------------


def test_repeat_moves(bench):
    bench_mode(bench)
    r = run(bench, "repeat", a=0, b=90, cycles=2, speed=600, acc=250, dwell=0)
    assert r.status == "done", r.error
    assert [row[1] for row in r.rows] == ["B", "A", "B", "A"]
    assert all(abs(row[4]) < 0.05 for row in r.rows)
    assert any(line.startswith("at A") for line in r.summary)


def test_the_direction_check_measures_the_sign(bench):
    bench.enable(True)
    r = run(bench, "direction", ["Yes, go", "Negative: toward its home switch"], amount=1, speed=20)
    assert r.status == "done", r.error
    assert bench.sign == -1
    assert any("sign -1" in f for f in bench.findings)
    assert any('JointConfig("elbow_pitch", 0x03, 1 / 22.5, -1' in line for line in r.summary)


def test_homing_references_joint_mode_and_the_switch_zone_finds_home(bench):
    bench.enable(True)
    r = run(bench, "home", rpm=30, direction=0, trigger=0, end_limit=0, hm_mode=0)
    assert r.status == "done", r.error
    assert bench.zero_deg == 0.0                         # no home angle saved: the switch's edge is 0 (not the CAD's)
    r = run(bench, "switch", a=5, b=-6, speed=20, acc=250)
    assert r.status == "done", r.error
    on = [row[2] for row in r.rows if row[1].startswith("on")]
    assert on and abs(on[0]) < 0.5
    assert any("the home angle is 0" in line for line in r.summary)


def test_centre_homing_puts_home_deg_at_the_middle_of_the_switch(bench, sim):
    bench.enable(True)
    move_with_the_page_on(bench, -50, 30)                # inside the fake's zone (-41 .. -61): off it first
    wait_until(lambda: not bench._moving())              # the end reply can come before the status poll reads stopped
    bench.set_reference(-50.0)                           # a reference: the saved limits apply, and a saved min of
    bench.arm.update("elbow_pitch", min_deg=-20.0)       # -20 leaves the switch outside them - homing clears the
    lo, hi = sim.boards[ELBOW].switch_zone               # reference while it runs; the encoder's zero is the shaft's
    r = run(bench, "centre", toward=-1, trigger=0, search_speed=30, speed=10, acc=250, timeout=30)
    assert r.status == "done", r.error
    middle = (lo + hi) / 2 - sim.boards[ELBOW].origin    # -51 deg of the joint from the shaft's zero, in the counts
    #                                                      of homing's own Set zero (it starts with one)
    assert bench.to_value(round(middle)) == pytest.approx(0.0, abs=0.05)   # the home angle (none saved: 0)
    here = bench.to_value(known(bench.fresh_counts()))   # read now: the last poll can predate the move's end
    assert here == pytest.approx(0.0, abs=0.1)                               # and the joint sits there
    on1, off1, on2, off2 = (row[2] for row in r.rows[:4])
    assert (on1, off1, on2, off2) == pytest.approx((10, -10, -10, 10), abs=0.3)   # the zone's ends, no hysteresis
    assert bench.reference.startswith("centre homed")
    assert any("Reference cleared (centre homing sets it again)" in n["text"] for n in bench.notices)
    assert bench.limit_view()["arm"] and bench.limit_view()["min"] == pytest.approx(-20.0, abs=0.01)   # back on
    assert any("centre homing" in f for f in bench.findings)
    card = bench.card()                                  # what the Homing tab shows of it
    assert card["homed"] and card["test"]["kind"] == "centre" and card["test"]["status"] == "done"


def test_a_move_that_lands_off_its_target_holds_moves_until_set_zero(bench, sim):
    bench.enable(True)
    sim.boards[ELBOW].encoder_offset = 2048              # 0x31 reads 2 deg (of the joint) past where F5 lands
    move_with_the_page_on(bench, 5, 30)
    wait_until(lambda: bench.off_target is not None)
    assert bench.off_target == pytest.approx(2.0) and bench.card()["off_target"] == pytest.approx(2.0)
    assert any("from its target" in n["text"] for n in bench.notices)
    with pytest.raises(Refused, match="press Set zero"):
        bench.move_to(0, 30, 250)
    with pytest.raises(Refused, match="press Set zero"):
        bench.jog(1, 30, 250)
    bench.set_zero()                                     # 0x92: the coordinate and the reading on one count again
    assert bench.off_target is None
    move_with_the_page_on(bench, 3, 30)
    time.sleep(0.3)
    assert bench.off_target is None and bench.value_now() == pytest.approx(3.0, abs=0.05)


def test_a_stopped_move_is_not_off_target_and_a_tests_next_leg_catches_one(bench, sim):
    bench.enable(True)
    bench.touch()
    bench.move_to(40, 10, 250)                           # stopped half way: short of its target on purpose
    time.sleep(0.4)
    bench.stop()
    wait_until(lambda: bench.motion is None and bench.readout.status == 1)
    time.sleep(0.3)
    assert bench.off_target is None
    sim.boards[ELBOW].encoder_offset = -3072             # 3 deg the other way
    r = run(bench, "repeat", a=0, b=10, cycles=1, speed=30, acc=250, dwell=0)
    assert r.status == "failed" and "press Set zero" in (r.error or "")
    assert bench.off_target == pytest.approx(-3.0)


def test_a_landing_that_springs_back_onto_its_target_is_not_off_target(bench, sim):
    bench.enable(True)
    board = sim.boards[ELBOW]
    board.overshoot = 2048                               # 2 deg past as the board says it arrived (wrist_roll's bounce)
    move_with_the_page_on(bench, 5, 30)
    wait_until(lambda: bench.twin_view()["target_deg"] is None)   # judged: back inside OFF_TARGET_DEG
    wait_until(lambda: bench.value_now() == pytest.approx(5.0, abs=0.05))   # and then on it
    assert bench.off_target is None
    r = run(bench, "repeat", a=0, b=10, cycles=1, speed=30, acc=250, dwell=0)   # each next leg judges the last
    assert r.status == "done", r.error
    assert bench.off_target is None
    assert bench.check_landing() is None                 # a test's last move: judged the same way


def test_a_drift_under_a_bounce_is_judged_where_the_shaft_comes_to_rest(bench, sim):
    bench.enable(True)
    board = sim.boards[ELBOW]
    board.overshoot, board.encoder_offset = 2048, 3072   # a 2 deg bounce on a 3 deg drift
    started = time.monotonic()
    move_with_the_page_on(bench, 5, 30)
    wait_until(lambda: bench.off_target is not None)
    assert bench.off_target == pytest.approx(3.0, abs=0.05)   # the drift alone, not 5
    assert time.monotonic() - started < 3.0 + bench_module.LAND_WAIT_S


def ramped_stops(sim: FakeBoards) -> int:
    """The F5 stops (speed 0) sent to the elbow's board so far."""
    return sum(1 for f in frames(sim, Cmd.MOVE_TO_AXIS) if f[1:3] == b"\x00\x00")


def test_a_drifted_board_that_never_says_it_came_to_rest_is_stopped_and_judged(bench, sim):
    bench.enable(True)
    board = sim.boards[ELBOW]
    move_with_the_page_on(bench, 3, 30)                  # a board that says so: no stop of its own
    time.sleep(0.8)
    assert ramped_stops(sim) == 0 and bench.off_target is None
    board.encoder_offset, board.stuck_off_target = 2048, True   # 2 deg, and at rest it reads 3 with no 2 (wrist_pitch)
    move_with_the_page_on(bench, 8, 30)                  # ends: at rest though the board reads it slowing down
    # the stop that put its status back: the bench ends the move as it queues the stop (_settle_stuck), so the stop
    # crosses the bus to the board a moment after the move is over
    wait_until(lambda: ramped_stops(sim) >= 1)
    wait_until(lambda: bench.off_target is not None)
    assert ramped_stops(sim) == 1                        # one stop, no more
    assert bench.off_target == pytest.approx(2.0)
    assert not board.stuck and board.status == 1
    with pytest.raises(Refused, match="press Set zero"):
        bench.move_to(0, 30, 250)


HOME: dict[str, Any] = {"toward": -1, "trigger": 0, "search_speed": 30, "speed": 10, "acc": 250}


def test_centre_homing_waits_for_set_zero_off_target_and_starts_with_one(bench, sim):
    bench.enable(True)
    board = sim.boards[ELBOW]
    board.encoder_offset = 2048
    move_with_the_page_on(bench, 5, 30)
    wait_until(lambda: bench.off_target is not None)
    zeros = len(frames(sim, Cmd.SET_ZERO))
    r = run(bench, "centre", **HOME)
    assert r.status == "failed" and "press Set zero (it does not move the motor), then home again" in (r.error or "")
    assert len(frames(sim, Cmd.SET_ZERO)) == zeros       # the user's to press (the user's choice)
    bench.set_zero()
    board.encoder_offset, board.stuck_off_target = 3072, True   # drifted again, unseen: no move since
    r = run(bench, "centre", timeout=30, **HOME)
    assert r.status == "done", r.error                   # its own Set zero put the coordinate back first
    assert len(frames(sim, Cmd.SET_ZERO)) == zeros + 2 and board.encoder_offset == 0
    assert bench.off_target is None
    assert bench.to_value(known(bench.fresh_counts())) == pytest.approx(0.0, abs=0.1)   # the middle: home, 0


def test_centre_homing_on_a_joint_whose_legs_spring_back_finishes(bench, sim):
    bench.enable(True)
    sim.boards[ELBOW].overshoot = 1618                   # 1.58 deg of the joint past each leg's end (wrist_roll's)
    r = run(bench, "centre", timeout=30, **HOME)
    assert r.status == "done", r.error
    assert bench.off_target is None
    wait_until(lambda: bench.to_value(known(bench.fresh_counts())) == pytest.approx(0.0, abs=0.1))   # the middle


def test_a_drift_during_centre_homing_stops_it_saying_press_set_zero(bench, sim):
    bench.enable(True)
    board = sim.boards[ELBOW]
    r = routines.start(bench, "centre", HOME)
    wait_until(lambda: bench.motion == "move")           # its first leg, after its own Set zero
    board.encoder_offset, board.stuck_off_target = 2048, True   # a stall's drift, say
    deadline = time.monotonic() + 15
    while r.active:
        bench.touch()
        assert time.monotonic() < deadline, r.progress
        time.sleep(0.02)
    assert r.status == "failed"
    assert "come to rest" in (r.error or "") and "press Set zero (it does not move the motor), then home again" in (
        r.error or "")
    assert abs(known(bench.off_target)) == pytest.approx(2.0, abs=0.1)
    assert not board.stuck and bench.motion is None


def test_cancel_stops_one_joints_homing_at_once_and_brings_its_reference_back(bench, sim):
    bench.enable(True)
    bench.set_reference(0.0)                             # homing clears it while it runs; a Cancel brings it back
    zero = bench.zero_deg
    with pytest.raises(Refused, match="not homing"):
        bench.cancel_homing()
    r = routines.start(bench, "centre", {"toward": 1, "search_speed": 30, "speed": 10, "acc": 250})   # the wrong way:
    wait_until(lambda: bench._moving() and bench.motion == "move")                                   # the zone is at -
    assert bench.zero_deg is None
    stops = len(frames(sim, Cmd.EMERGENCY_STOP))
    assert bench.cancel_homing() == "homing cancelled: stopped"
    assert len(frames(sim, Cmd.EMERGENCY_STOP)) == stops + 1   # STOP's F7, to this board
    wait_until(lambda: not r.active)
    assert r.status == "cancelled" and bench.motion is None
    assert bench.zero_deg == zero and bench.limit_view()["arm"]   # the zero never moved: the reference holds again
    assert any(n["text"].startswith("Reference back") for n in bench.notices)


def test_a_cancel_stops_only_its_own_joint(rig, sim):
    wrist = rig.add_motor("wrist_pitch", 5)
    for key in ("m1", wrist):
        wait_until(lambda key=key: rig.bench(key).readout.counts is not None and zeroed(rig.bench(key)))
        rig.bench(key).enable(True)
    elbow, other = rig.bench("m1"), rig.bench(wrist)
    for b in (elbow, other):                             # both turn away from their switches, at search speed
        routines.start(b, "centre", {"toward": 1, "search_speed": 20, "speed": 10, "acc": 250})
    wait_until(lambda: elbow._moving() and other._moving())
    elbow.cancel_homing()
    wait_until(lambda: elbow.routine is not None and not elbow.routine.active)
    assert other.routine is not None and other.routine.active and other.motion == "move"   # still homing
    assert frames(sim, Cmd.EMERGENCY_STOP, can_id=5) == []
    rig.halt_all()


def test_a_reference_comes_back_only_while_the_encoders_zero_has_not_moved(bench):
    bench.set_reference(5.0)
    kept = bench.reference_snapshot()
    bench.clear_reference()
    bench.set_zero()                                     # the zero moves: the old reference would be off
    assert not bench.restore_reference(kept, "test") and bench.zero_deg is None
    assert not bench.restore_reference((None, "not set", bench.reference_snapshot()[2]), "test")   # none to bring back
    bench.set_reference(5.0)
    kept = bench.reference_snapshot()
    bench.clear_reference()
    assert bench.restore_reference(kept, "test") and bench.zero_deg == kept[0]


def test_the_preset_saves_at_once_and_a_homing_asked_to_ends_there(channel, sim, tmp_path):
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults().with_joint("elbow_pitch", speed_dps=30.0), path)
    with bench_on(channel, joint_speed=60.0, arm_settings=ArmSettingsFile.open(path)) as b:
        wait_until(lambda: b.readout.counts is not None and zeroed(b))
        with pytest.raises(Refused, match="home the joint"):
            b.set_preset(10.0)                           # the joint's angle: it needs a reference
        b.enable(True)
        home: dict[str, Any] = {"toward": -1, "trigger": 0, "search_speed": 30, "speed": 10, "acc": 250}
        r = run(b, "centre", then_preset=True, **home)
        assert r.status == "done", r.error
        assert "No preset saved: it stays at home." in r.summary
        assert b.set_preset(20.0) == "preset saved: 20.00°"   # on the switch's + side: homing goes toward -
        assert settings.load(path).joint("elbow_pitch").preset_deg == 20.0   # in the file at once
        assert b.limit_view()["preset"] == pytest.approx(20.0)
        b.set_limit("max", 100.0)
        with pytest.raises(Refused, match="inside them"):
            b.set_preset(150.0)                          # past the saved max
        with pytest.raises(Refused, match="move or clear the preset"):
            b.set_limit("max", 15.0)                     # a limit that leaves the preset outside
        r = run(b, "centre", then_preset=True, **home)   # the preset's 20 lies outside the switch: homing clears
        assert r.status == "done", r.error               # the reference while it runs, sets it, then goes there
        assert "Then to its preset: 20°." in r.summary
        assert b.value_now() == pytest.approx(20.0, abs=0.1)
        r = run(b, "centre", **home)                     # the switch off (the page's then go to preset)
        assert r.status == "done" and not any("preset" in line for line in r.summary)
        assert b.value_now() == pytest.approx(0.0, abs=0.1)   # at home (none saved: the switch is 0)
        assert b.set_preset(None) == "preset cleared: homing ends at home"
        assert settings.load(path).joint("elbow_pitch").preset_deg is None


def test_the_home_angle_saves_at_once_and_renames_every_angle(channel, sim, tmp_path):
    path = tmp_path / "arm_settings.json"
    settings.save(settings.defaults(), path)

    def saved() -> tuple[float | None, ...]:
        s = settings.load(path).joint("elbow_pitch")
        return s.home_deg, s.min_deg, s.max_deg, s.preset_deg

    with bench_on(channel, joint_speed=60.0, arm_settings=ArmSettingsFile.open(path)) as b:
        def now() -> float:   # read now: the last poll can predate a homing's last move's end
            return b.to_value(known(b.fresh_counts()))

        wait_until(lambda: b.readout.counts is not None and zeroed(b))
        assert "no home angle" in b.set_reference(0.0)   # not homed: this run's reference, nothing saved
        assert saved() == (None, None, None, None)
        b.enable(True)
        home: dict[str, Any] = {"toward": -1, "trigger": 0, "search_speed": 30, "speed": 10, "acc": 250}
        r = run(b, "centre", **home)
        assert r.status == "done", r.error
        assert any("no home angle saved: the switch is 0" in line for line in r.summary)
        assert now() == pytest.approx(0.0, abs=0.1)      # at the switch's middle: 0, not the CAD's -41
        b.set_limit("min", -60.0)
        b.set_limit("max", 100.0)
        b.set_preset(-20.0)
        text = b.set_home(9.0)                           # typed (the Limits box): +9
        assert text == ("home angle saved: 9° - the saved min, max, preset moved with it (+9.00°), in the same place "
                        "on the arm")
        assert saved() == (9.0, -51.0, 109.0, -11.0)     # in the file at once, the limits and preset in their place
        assert now() == pytest.approx(9.0, abs=0.1)      # nothing moved: the joint's angle is renamed
        view = b.limit_view()
        assert (view["home"], view["home_set"]) == (9.0, True)
        assert (view["min"], view["max"], view["preset"]) == pytest.approx((-51.0, 109.0, -11.0), abs=0.01)
        wait_until(lambda: not b._moving())              # the homing's end can come before the status poll reads stopped
        assert b.set_reference(25.0).startswith("elbow_pitch is at 25° now: home angle saved: ")   # Setup's Joint is at
        h, lo, hi, preset = saved()                      # the joint sits at the switch's middle: home ~25, +16 for all
        assert (h, lo, hi, preset) == pytest.approx((25.0, -35.0, 125.0, 5.0), abs=0.1)
        assert now() == pytest.approx(25.0, abs=0.01)
        move_with_the_page_on(b, 60, 30)                 # off the switch, then home again: the saved angle
        r = run(b, "centre", **home)
        assert r.status == "done", r.error
        assert any("the saved home angle" in line for line in r.summary)
        assert now() == pytest.approx(h, abs=0.1)
        r = run(b, "home", rpm=30, direction=0, trigger=0, end_limit=0, hm_mode=0)   # the board's edge homing too
        assert r.status == "done", r.error
        assert b.zero_deg == h
        assert b.set_home(None).startswith("home angle cleared: the switch is 0°")   # ×
        assert saved() == pytest.approx((None, -60.0, 100.0, -20.0), abs=0.1)
        assert '"home_deg"' not in path.read_text()      # none saved: no line
        b.set_mode("bench")
        with pytest.raises(Refused, match="joint mode"):
            b.set_home(5.0)


def test_centre_homing_that_finds_no_switch_stops_and_says_so(bench, sim):
    bench.enable(True)
    r = run(bench, "centre", toward=1, search_speed=500, speed=10, acc=250, max_search=20)   # the zone lies toward -;
    #                                                                     500 deg/s is held to the joint's 60
    assert r.status == "failed" and "did not turn on within 20.0 deg" in (r.error or "")
    assert bench.motion is None and bench.reference == "not set"
    bench_mode(bench)
    r = run(bench, "centre")
    assert r.status == "failed" and "joint mode" in (r.error or "")


def test_the_home_switch_is_read_at_its_own_pace(bench):
    plan = bench.worker._plans[ELBOW]
    assert plan.mid == bench_module.IO_POLL and plan.mid_s == bench_module.IO_S and Cmd.READ_IO not in plan.slow
    bench.set_background(True)                           # a Rig's inactive motor: slower, still on its own
    assert plan.mid == bench_module.IO_POLL and plan.mid_s == bench_module.BACKGROUND_IO_S
    with bench.poll_profile((Cmd.READ_ENCODER,), (Cmd.READ_STATUS,), 0.005):
        assert plan.mid == ()                            # a test's profile names every read it wants
    assert plan.mid == bench_module.IO_POLL


def move_with_the_page_on(bench: Bench, value: float, speed: float, timeout: float = 8.0) -> None:
    """A move to `value`, pinging as the page does (past 2 s of silence the bench stops it) until it ends."""
    bench.move_to(value, speed, 250)
    deadline = time.monotonic() + timeout
    while bench.motion is not None:
        bench.touch()
        assert time.monotonic() < deadline, f"the move to {value} still running"
        time.sleep(0.02)


def test_the_home_switchs_changes_are_counted_with_the_joints_angle_at_each(bench):
    bench.set_reference(0.0)                             # the fake's zone: home_deg (-41) on down 20 deg,
    bench.set_limits_on(False)                           # past the hard -47
    bench.enable(True)
    wait_until(lambda: bench.card()["switch_on"] is False)
    assert bench.card()["switch_changes"] == 0 and bench.card()["switch_on_at"] is None
    move_with_the_page_on(bench, -50, 20)
    wait_until(lambda: bench.card()["switch_on"] is True)
    on_at = known(bench.card()["switch_on_at"])
    assert on_at == pytest.approx(-41, abs=1.5)          # half a read's travel: 20 deg/s, read every 0.1 s
    move_with_the_page_on(bench, -30, 20)
    wait_until(lambda: bench.card()["switch_on"] is False)
    card = bench.card()
    assert known(card["switch_off_at"]) == pytest.approx(-41, abs=1.5) and card["switch_changes"] == 2
    bench.set_zero()                                     # the encoder's zero moves: the angles stay on the joint
    assert bench.card()["switch_on_at"] == pytest.approx(on_at)
    bench.clear_switch_log()
    card = bench.card()
    assert (card["switch_changes"], card["switch_on_at"], card["switch_off_at"]) == (0, None, None)
    move_with_the_page_on(bench, -50, 20)
    wait_until(lambda: bench.card()["switch_on"] is True)
    bench.homed()                                        # the zero moved by an unknown amount: the angles go
    card = bench.card()
    assert (card["switch_changes"], card["switch_on_at"]) == (1, None)


def test_a_switch_change_with_no_reading_either_side_has_no_angle():
    s = bench_module.SwitchLog()
    s.read(1, 0.0, 100)                                  # the first read: no change seen
    s.read(0, 0.1, 300)
    assert (s.changes, s.on_counts) == (1, 200)          # halfway between the two reads
    s.read(1, 0.2 + bench_module.SWITCH_GAP_S, 500)      # a test polled other reads meanwhile: where is unknown
    assert (s.changes, s.off_counts) == (2, None)
    s.read(0, 1.5, None)                                 # no fresh encoder reading
    assert (s.changes, s.on_counts) == (3, None)
    s.read(1, 1.6, 900)
    s.shift(100)                                         # 0x92 at count 100
    assert s.off_counts is None and s.read_counts == 800


def test_a_board_back_from_silence_forgets_its_switch_angles(bench, sim):
    bench.switch.on_counts = 123
    sim.boards[ELBOW].respond = False
    wait_until(lambda: not bench._online, 2.5)
    sim.boards[ELBOW].respond = True
    wait_until(lambda: bench._online, 2.0)
    assert bench.switch.on_counts is None


def test_a_step_is_measured(bench):
    bench_mode(bench)
    r = run(bench, "step", step=90, speed=600, acc=250, duration=0.6)
    assert r.status == "done", r.error
    assert len(r.rows) > 20
    assert any(line.startswith("rise 10-90 %") and "n/a" not in line for line in r.summary)


def test_a_speed_sweep(bench):
    bench_mode(bench)
    r = run(bench, "sweep", a=0, b=360, speeds="300 600", acc=250)
    assert r.status == "done", r.error
    assert [row[0] for row in r.rows] == [300, 600]
    assert all(row[2] is not None for row in r.rows)     # the simulated 0x38 current


def test_the_firmware_check(bench):
    r = run(bench, "firmware")
    assert r.status == "done", r.error
    assert "1.0.9" in r.summary[0]


def test_the_firmware_check_warns_of_a_pulse_mode_only(bench):
    bench.write_setting(0x82, 4)                         # SR_CLOSE, as on base_yaw and shoulder_pitch: a bus mode
    r = run(bench, "firmware")
    assert r.status == "done", r.error
    assert not any("Work mode" in s for s in r.summary)
    bench.write_setting(0x82, 2)                         # CR_vFOC, the factory's: a pulse mode
    r = run(bench, "firmware")
    assert any(s.startswith("Work mode CR_vFOC: a pulse mode") for s in r.summary), r.summary


def test_calibration_is_refused_in_joint_mode(bench):
    r = run(bench, "calibrate")
    assert r.status == "failed" and "bench mode" in known(r.error)


# --- the HTTP server ------------------------------------------------------------------------------------------------------


class _Port:
    def __init__(self, device: str, description: str = "", manufacturer: str | None = None) -> None:
        self.device, self.description, self.manufacturer = device, description, manufacturer


@pytest.mark.parametrize(("ports", "expected"), [
    ([_Port("/dev/cu.only")], "/dev/cu.only"),
    ([_Port("/dev/cu.Bluetooth", "Bluetooth"), _Port("/dev/cu.usbmodem1", "CANable2 b158aa7")], "/dev/cu.usbmodem1"),
    ([_Port("/dev/ttyACM0", "USB", "canable.io"), _Port("/dev/ttyS0", "serial")], "/dev/ttyACM0"),
    ([_Port("/dev/a", "x"), _Port("/dev/b", "y")], "/dev/a"),                      # neither says CANable: the first
])
def test_the_dashboard_finds_the_canable(monkeypatch, ports, expected):
    monkeypatch.setattr(server.list_ports, "comports", lambda: ports)
    assert server.find_can_port() == expected


def test_no_serial_port_ends_the_run(monkeypatch):
    monkeypatch.setattr(server.list_ports, "comports", list)
    with pytest.raises(SystemExit, match="No serial ports"):
        server.find_can_port()


@pytest.fixture
def rig(channel: str, sim: FakeBoards) -> Iterator[Rig]:
    can = CANInterface(channel, "virtual", bitrate=None)
    r = Rig(can, joint_speed=60.0)
    r.add_motor("elbow_pitch", ELBOW)
    wait_until(lambda: r.bench().readout.counts is not None and zeroed(r.bench()))
    yield r
    r.close()
    can.close()


def bench_mode_all(r: Rig, rpm: float = 600) -> None:
    for b in r.motors.values():
        bench_mode(b, rpm)


def test_a_rig_motors_notices_name_its_joint_now(rig):
    bench = rig.bench()
    bench.select("wrist_pitch", 5)                       # a card added as elbow_pitch, set to another joint
    bench.notice("hello")
    texts = [n["text"] for n in bench.notices]
    assert texts[-2:] == ["wrist_pitch: Board: wrist_pitch at CAN id 5 (0x05)", "wrist_pitch: hello"]


def test_a_rig_polls_every_motor_and_switches_the_active_one(rig):
    wrist = rig.add_motor("wrist_pitch", 5)
    wait_until(lambda: rig.bench(wrist).readout.counts is not None)
    assert sorted(rig.worker.poll_ids) == [3, 5]
    assert rig.active == "m1" and rig.bench(wrist)._background
    rig.set_active(wrist)
    assert rig.active == wrist and not rig.bench(wrist)._background and rig.bench("m1")._background
    view = rig.state(active=wrist)
    assert view["joint"] == "wrist_pitch" and [m["active"] for m in view["motors"]] == [False, True]
    with pytest.raises(Refused, match="already"):
        rig.add_motor("base_yaw", 5)                     # one motor per CAN id
    rig.remove_motor(wrist)
    assert rig.active == "m1" and rig.worker.poll_ids == [3]
    with pytest.raises(Refused, match="last motor"):
        rig.remove_motor("m1")


def test_every_card_shows_its_home_switch_and_the_page_clears_one(rig):
    wrist = rig.add_motor("wrist_pitch", 5)
    wait_until(lambda: all(m["switch_on"] is False for m in rig.state()["motors"]))   # both outside their zones
    rig.bench("m1").switch.changes, rig.bench(wrist).switch.changes = 2, 4
    server.dispatch(rig, "clear_switch_log", {"motor": wrist})
    assert [m["switch_changes"] for m in rig.state()["motors"]] == [2, 0]   # that motor's only


def test_the_page_shows_each_motors_own_speed_and_a_move_given_none_goes_at_the_motors_own(rig, sim):
    wrist = rig.add_motor("wrist_pitch", 5)
    b = rig.bench(wrist)
    wait_until(lambda: b.readout.counts is not None and zeroed(b))
    bench_mode(b)                                        # its cap: 600 RPM
    server.dispatch(rig, "speed", {"speed": 120, "motor": wrist})
    server.dispatch(rig, "profile", {"acc": 230, "motor": wrist})
    view = rig.state()
    assert view["speed"] == bench_module.DEFAULT_SPEED["joint"] and view["profile"]["acc"] == 2   # the elbow's own
    rig.set_active(wrist)
    view = rig.state(active=wrist)
    assert view["speed"] == 120 and view["profile"]["acc"] == 230
    rig.set_active("m1")
    server.dispatch(rig, "move", {"value": 90, "motor": wrist})   # a card's: no speed, no acc - the wrist's own
    f5 = frames(sim, Cmd.MOVE_TO_AXIS, 5)[-1]
    assert (int.from_bytes(f5[1:3], "big"), f5[3]) == (120, 230)
    wait_until(lambda: b.readout.status == 1 and b.motion is None, 3.0)
    assert [m["speed_cap"] for m in rig.state()["motors"]] == [60, 600]


def test_the_page_lists_the_motors_by_can_id(rig):
    wrist = rig.add_motor("wrist_pitch", 5)
    base = rig.add_motor("base_yaw", 1)                  # added last, listed first
    assert [m["can_id"] for m in rig.state()["motors"]] == [1, 3, 5]
    rig.set_active(wrist)
    rig.remove_motor(wrist)
    assert rig.active == base                            # the active one gone: the first on the page takes over


def test_the_watch_adds_a_board_that_comes_on_later_but_not_one_taken_off(channel):
    elbow = FakeBoard(ELBOW, respond=False)              # not powered yet
    with FakeBoards(channel, [FakeBoard(2), elbow]), CANInterface(channel, "virtual", bitrate=None) as can:
        r = Rig(can, joint_speed=60.0)
        try:
            r.add_motor("shoulder_pitch", 2)
            r.watch(0.05)
            time.sleep(0.3)
            assert len(r.motors) == 1
            elbow.respond = True                         # powered on
            wait_until(lambda: len(r.motors) == 2)
            key = next(k for k, b in r.motors.items() if b.can_id == ELBOW)
            assert r.bench(key).joint_config.name == "elbow_pitch"
            assert "Added elbow_pitch at CAN id 3 - its board came on" in [n["text"] for n in r.notices.since(0)]
            r.remove_motor(key)                          # taken off: stays off
            time.sleep(0.3)
            assert len(r.motors) == 1
            r.add_motor("elbow_pitch", ELBOW)            # added by hand: back
        finally:
            r.close()


def test_the_watch_does_not_add_a_board_whose_can_id_is_changing(channel):
    with FakeBoards(channel, [FakeBoard(ELBOW)]), CANInterface(channel, "virtual", bitrate=None) as can:
        r = Rig(can, joint_speed=60.0)
        try:
            r.add_motor("elbow_pitch", ELBOW)
            wait_until(lambda: r.bench().readout.counts is not None)
            r.watch(0.02)                                # asks id 5 again and again while the board moves there
            assert r.bench().write_setting(0x8B, 5).startswith("CAN id set to 5")
            time.sleep(0.2)
            assert [b.can_id for b in r.motors.values()] == [5]
        finally:
            r.close()


class DroppingCAN(CANInterface):
    """A bus whose adapter drops off while `gone`: reads raise and reopening fails, as the arm's CANable did."""

    gone = False

    def receive(self, can_id=None, timeout=1.0, match=None):
        if self.gone:
            raise can.CanOperationError("Could not read from serial device")
        return super().receive(can_id, timeout, match)

    def reopen(self) -> None:
        if self.gone:
            raise can.CanOperationError("could not open port")
        super().reopen()


def test_a_lost_adapter_is_reported_nothing_goes_out_and_it_reconnects(channel):
    with FakeBoards(channel, [FakeBoard(ELBOW, simulate=True)]) as sim, \
            DroppingCAN(channel, "virtual", bitrate=None) as bus:
        r = Rig(bus, joint_speed=60.0)
        try:
            r.add_motor("elbow_pitch", ELBOW)
            b = r.bench()
            wait_until(lambda: b.readout.counts is not None and zeroed(b))
            bus.gone = True                              # unplugged
            wait_until(lambda: r.worker.lost)
            assert "CAN adapter lost (CanOperationError" in known(b.state()["bus_error"])
            texts = [n["text"] for n in r.notices.since(0)]
            assert any(t.startswith("CAN adapter lost") and "not even STOP" in t for t in texts)
            sent = len(sim.received)
            with pytest.raises(Refused, match="no reply"):
                b.enable(True)                           # dropped, not kept for later
            time.sleep(0.3)
            assert len(sim.received) == sent             # no polling, no frame queued meanwhile
            wait_until(lambda: not b._online, 2.5)
            bus.gone = False                             # plugged back in
            wait_until(lambda: not r.worker.lost and b._online, 3.0)
            assert r.worker.bus_error is None and r.worker._thread.is_alive()
            assert any(n["text"].startswith("CAN adapter back") for n in r.notices.since(0))
            assert len(sim.received) > sent and not any(f.data[0] == Cmd.ENABLE for f in sim.received[sent:])
            wait_until(lambda: zeroed(b) and len(frames(sim, Cmd.SET_ZERO)) == 2)   # a silence: zeroed again
        finally:
            r.close()


def test_discover_adds_the_boards_whose_id_is_a_joints(rig):
    added = rig.discover(1, 10)
    assert sorted(rig.bench(k).can_id for k in added) == [1, 2, 4, 5, 6]   # the elbow (3) was there already
    assert len(rig.motors) == 6


def test_stop_stops_every_motor(rig, sim):
    wrist = rig.add_motor("wrist_pitch", 5)
    wait_until(lambda: rig.bench(wrist).readout.counts is not None)
    bench_mode_all(rig, 60)
    rig.bench("m1").move_to(300, 60, 2)
    rig.bench(wrist).move_to(300, 60, 2)
    time.sleep(0.2)
    assert rig.halt_all() == {"m1": True, wrist: True}
    assert frames(sim, Cmd.EMERGENCY_STOP, 3) and frames(sim, Cmd.EMERGENCY_STOP, 5)


def test_a_move_together_checks_every_target_then_arrives_together(rig, sim):
    wrist = rig.add_motor("wrist_pitch", 5)
    wait_until(lambda: rig.bench(wrist).readout.counts is not None)
    bench_mode_all(rig)
    rig.bench("m1").set_profile(acc=250)                 # each motor's own board ramp
    rig.bench(wrist).set_profile(acc=240)
    rig.bench(wrist).set_limit("max", 45.0)
    with pytest.raises(Refused, match="nothing moved"):
        rig.move_together({"m1": 360, wrist: 90}, 100)   # the wrist's 90 is past its max
    assert frames(sim, Cmd.MOVE_TO_AXIS, 3) == [] and frames(sim, Cmd.MOVE_TO_AXIS, 5) == []
    rig.bench(wrist).set_limits_on(False)
    rig.move_together({"m1": 360, wrist: 90}, 100)
    elbow, wrist_f5 = frames(sim, Cmd.MOVE_TO_AXIS, 3)[-1], frames(sim, Cmd.MOVE_TO_AXIS, 5)[-1]
    rpm_elbow, rpm_wrist = int.from_bytes(elbow[1:3], "big"), int.from_bytes(wrist_f5[1:3], "big")
    assert (rpm_elbow, rpm_wrist) == (600, 150)           # a quarter of the travel at a quarter of the speed
    assert (elbow[3], wrist_f5[3]) == (250, 240)
    for key in ("m1", wrist):
        wait_until(lambda key=key: rig.bench(key).readout.status == 1 and rig.bench(key).motion is None, 3.0)
    assert rig.bench("m1").fresh_counts() == 0x4000 and rig.bench(wrist).fresh_counts() == 0x1000


def test_the_server_needs_its_token_and_a_local_host(rig):
    srv = server.make_server(rig, port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    port = srv.server_address[1]
    try:
        def get(path: str, headers: dict[str, str] | None = None) -> tuple[int, bytes, http.client.HTTPResponse]:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", path, headers=headers or {})
            res = conn.getresponse()
            return res.status, res.read(), res

        status, page, res = get("/")
        assert status == 200 and "default-src 'none'" in res.getheader("Content-Security-Policy", "")
        token = page.decode().split('name="dashboard-token" content="')[1].split('"')[0]
        assert len(token) > 20
        assert get("/api/state")[0] == 403
        assert get("/api/state", {"X-Dashboard-Token": "wrong"})[0] == 403
        assert get("/", {"Host": "evil.example:80"})[0] == 403
        status, body, _ = get("/api/state", {"X-Dashboard-Token": token})
        assert status == 200 and json.loads(body)["joint"] == "elbow_pitch"

        def post(body: dict) -> dict:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/cmd", body=json.dumps(body),
                         headers={"X-Dashboard-Token": token, "Content-Type": "application/json"})
            return json.loads(conn.getresponse().read())

        assert post({"action": "ping"}) == {"ok": True}
        refused = post({"action": "move", "value": 1, "speed": 100, "acc": 2})
        assert refused["ok"] is False and "cap" in refused["error"]
        assert post({"action": "limit", "side": "max", "value": 5})["ok"] is True
        saved = post({"action": "save_settings"})
        assert saved["ok"] is True and saved["message"].startswith("Saved: speed limit")
        assert post({"action": "limits_on", "on": False}) == {"ok": True}
        assert rig.bench().limit_view()["on"] is False
        assert post({"action": "nonsense"})["ok"] is False
        key = post({"action": "add_motor", "joint": "wrist_pitch", "can_id": 5})["key"]
        assert post({"action": "select_motor", "key": key}) == {"ok": True}
        status, body, _ = get(f"/api/state?active={key}", {"X-Dashboard-Token": token})
        view = json.loads(body)
        assert view["active"] == key and view["joint"] == "wrist_pitch" and len(view["motors"]) == 2
        assert post({"action": "limits_on", "on": False, "motor": "m1"}) == {"ok": True}   # another motor by key
    finally:
        srv.shutdown()
        srv.server_close()


def test_the_log_describes_motion_frames():
    assert describe("tx", bytes([0xF5, 0x00, 0x26, 0x02, 0x00, 0x04, 0x00])) == \
        "move to axis: to 1024 counts at 38 RPM, acc 2"
    assert describe("tx", bytes([0xF5, 0, 0, 4, 0, 0, 0])) == "move to axis: stop (ramp 4)"
    assert describe("tx", bytes([0xF6, 0x80, 0x1E, 0x02])) == "speed: CW at 30 RPM, acc 2"
    assert describe("rx", bytes([0xF5, 0x02])) == "reply F5 (move to axis): 02"
