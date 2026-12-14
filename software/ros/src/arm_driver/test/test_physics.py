"""physics.py: the arm in MuJoCo from the committed cad/robot/arm.xml - no ROS, no build. The trajectory between its
points; the arm held at the homed pose under gravity, following a move to its end, and meeting the table."""

from __future__ import annotations

import math

import mujoco
import pytest

from arm_driver import angles, physics
from robotic_arm import kinematics, settings

MJCF = kinematics.URDF.with_suffix(".xml")
SRDF = kinematics.URDF.with_suffix(".srdf")
HOLD_DEG = 0.1        # what gravity may bend a held joint by (the servos are stiff: physics.SERVO_HZ)
MOVE = {"base_yaw": 0.3, "elbow_pitch": 0.2, "wrist_pitch": -0.2}   # the MoveIt test's move, radians
# URDF degrees, inside the CAD's limits: the gripper pointing down through the table, the rest of the arm clear of it
THROUGH_THE_TABLE_DEG = {"shoulder_pitch": 17.6, "elbow_pitch": 138.4, "wrist_pitch": 18.6}


@pytest.fixture(scope="module")
def start() -> dict[str, float]:
    """The homed pose (every joint's 0 through the saved mapping) and the jaws open: where the sim node starts."""
    homed = {n: math.radians(d) for n, d in angles.home_urdf_deg(settings.load()).items()}
    return homed | angles.open_jaws(kinematics.URDF.read_text(), SRDF.read_text())


def off_deg(sim: physics.Sim, want: dict[str, float]) -> dict[str, float]:
    now = sim.positions()
    return {n: abs(math.degrees(now[n] - v)) for n, v in want.items()}


# --- the trajectory ---------------------------------------------------------------------------------------------
def test_a_trajectory_passes_its_points_and_rests_outside_them():
    t = physics.Trajectory(("a", "b"), (0.0, 1.0, 3.0), ((0.0, 1.0), (1.0, 1.0), (3.0, 0.0)),
                           ((0.0, 0.0), (1.5, 0.0), (0.0, 0.0)))
    for time, row, vel in zip(t.times, t.positions, t.velocities, strict=True):
        positions, velocities = t.at(time + 1e-12)
        assert positions == pytest.approx(row, abs=1e-9)
        assert velocities == pytest.approx(vel, abs=1e-6)
    assert t.at(-1.0) == ([0.0, 1.0], [0.0, 0.0])
    assert t.at(10.0) == ([3.0, 0.0], [0.0, 0.0])
    assert t.duration == 3.0


def test_a_trajectory_without_velocities_runs_straight_between_its_points():
    t = physics.Trajectory(("a",), (0.0, 2.0), ((1.0,), (3.0,)))
    assert t.at(0.5) == ([1.5], [1.0])


def test_a_trajectory_that_starts_later_starts_where_the_joints_stand():
    t = physics.Trajectory.from_start({"a": 0.5, "b": 9.0}, ["a"], [2.0], [[1.5]])
    assert t.times == (0.0, 2.0)
    assert t.at(1.0)[0] == pytest.approx([1.0])


@pytest.mark.parametrize("bad", [
    {"times": (0.0, 0.0), "positions": ((1.0,), (2.0,))},          # not rising
    {"times": (0.0, 1.0), "positions": ((1.0,),)},                 # a point short
    {"times": (0.0, 1.0), "positions": ((1.0,), (2.0, 3.0))},      # a value too many
    {"times": (), "positions": ()},                                # no points
])
def test_a_malformed_trajectory_is_refused(bad):
    with pytest.raises(ValueError):
        physics.Trajectory(("a",), bad["times"], bad["positions"])


# --- the arm ----------------------------------------------------------------------------------------------------
def test_the_arm_holds_the_homed_pose_under_gravity(start):
    sim = physics.Sim(MJCF, start)
    assert set(sim.servos) == set(angles.ARM_JOINTS) | {"jaw_a"}   # jaw_b follows jaw_a by the equality
    sim.step_until(2.0)
    assert sim.data.ncon == 0, "the arm touches itself or the table at the homed pose"
    off = off_deg(sim, {n: start[n] for n in angles.ARM_JOINTS})
    assert max(off.values()) < HOLD_DEG, off
    assert sim.positions()["jaw_b"] == pytest.approx(start["jaw_b"], abs=0.0005)   # metres: still open


def test_the_arm_follows_a_move_to_its_end_and_the_others_hold(start):
    sim = physics.Sim(MJCF, start)
    goal = {n: start[n] + d for n, d in MOVE.items()}
    midway = [(start[n] + goal[n]) / 2 for n in goal]
    trajectory = physics.Trajectory.from_start(sim.positions(), list(goal), [1.0, 2.0], [midway, list(goal.values())])
    sim.follow(trajectory)
    worst = 0.0
    while sim.time < 2.0:
        sim.step_until(sim.time + 0.05)
        wanted = dict(zip(goal, trajectory.at(sim.elapsed())[0], strict=True))
        worst = max(worst, *off_deg(sim, wanted).values())
    assert worst < HOLD_DEG, f"lagged its trajectory by {worst:.3f} deg"
    sim.step_until(3.0)
    assert max(off_deg(sim, goal).values()) < HOLD_DEG
    others = {n: start[n] for n in angles.ARM_JOINTS if n not in goal}
    assert max(off_deg(sim, others).values()) < HOLD_DEG


def test_held_mid_move_the_arm_stops_where_its_trajectory_stood(start):
    sim = physics.Sim(MJCF, start)
    sim.follow(physics.Trajectory.from_start(sim.positions(), ["base_yaw"], [2.0], [[start["base_yaw"] + 1.0]]))
    sim.step_until(1.0)
    sim.hold({})
    stopped = sim.targets()["base_yaw"]
    assert stopped == pytest.approx(start["base_yaw"] + 0.5, abs=0.01)
    sim.step_until(2.5)
    assert sim.positions()["base_yaw"] == pytest.approx(stopped, abs=math.radians(HOLD_DEG))
    assert sim.following() is None


def test_a_joint_without_a_servo_is_refused(start):
    sim = physics.Sim(MJCF, start)
    with pytest.raises(ValueError, match="jaw_b"):
        sim.hold({"jaw_b": 0.0})


def test_driven_into_the_table_the_arm_meets_it(start):
    """A slow move to a pose whose jaws would reach some 35 mm through the table (inside the CAD's limits, touching
    nothing else): the jaws' collision pieces land on the table, and the wrist stops short of its goal."""
    sim = physics.Sim(MJCF, start)
    goal = {n: math.radians(d) for n, d in THROUGH_THE_TABLE_DEG.items()}
    sim.follow(physics.Trajectory.from_start(sim.positions(), list(goal), [6.0], [list(goal.values())]))
    sim.step_until(8.0)
    table = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, "table")
    contacts = sim.data.contact[: sim.data.ncon]
    touching = {mujoco.mj_id2name(sim.model, mujoco.mjtObj.mjOBJ_BODY, sim.model.geom_bodyid[g])
                for c in contacts if table in (c.geom1, c.geom2) for g in (c.geom1, c.geom2) if g != table}
    assert touching >= {"jaw_a_link", "jaw_b_link"}, touching
    assert all(table in (c.geom1, c.geom2) for c in contacts), "the arm touches itself"
    assert off_deg(sim, goal)["wrist_pitch"] > 3.0, "the wrist went through the table"
