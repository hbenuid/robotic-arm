"""The arm in MuJoCo, without ROS: the sim node's physics (software/ros/plan.md step 3), plain enough to test alone.

The scene is cad/robot/arm.xml (the CAD's links, inertials and collision pieces) on the table - a plane at the top of
the planning scene's table (arm_driver.scene) - with a position servo on every joint that is not an equality's
follower (jaw_b follows jaw_a). The servos are stiff, as the boards hold their steps: each a critically damped
spring of SERVO_HZ at the start pose's inertia about its joint, the target velocity fed forward so a joint moving at
its target's speed feels no drag. Gravity stays on: what it bends the arm by, at rest, is a small fraction of a degree
(test/test_physics.py measures it). The servos have no torque limit (the user's choice): the URDF's efforts are
estimates, and at them the shoulder could not hold even the homed pose (cad/docs/open_issues.md) - so an arm driven
into the table or itself pushes on as hard as it takes; MoveIt never plans that.

A FollowJointTrajectory's points become a Trajectory, which the servos follow step by step (cubic between points that
carry velocities, as MoveIt's do; straight lines between points that do not).
"""

from __future__ import annotations

import bisect
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from arm_driver.scene import TABLE_GAP_M, TABLE_SIZE_M

TIMESTEP_S = 0.001    # 1 kHz physics: a 40 Hz servo is a quarter radian a step, well inside the integrator's reach
SERVO_HZ = 40.0       # each servo's natural frequency: the arm bends under gravity by under a tenth of a degree


@dataclass(frozen=True)
class Trajectory:
    """Timed points for some joints: `times` from the trajectory's start (s, strictly rising), `positions` and
    `velocities` a row per point, a value per name (`velocities` empty: straight lines between the points)."""

    names: tuple[str, ...]
    times: tuple[float, ...]
    positions: tuple[tuple[float, ...], ...]
    velocities: tuple[tuple[float, ...], ...] = ()

    def __post_init__(self) -> None:
        if not self.names or not self.times:
            raise ValueError("a trajectory needs joints and points")
        if len(self.positions) != len(self.times) or any(len(p) != len(self.names) for p in self.positions):
            raise ValueError("a position row per point, a value per joint")
        if self.velocities and (len(self.velocities) != len(self.times)
                                or any(len(v) != len(self.names) for v in self.velocities)):
            raise ValueError("a velocity row per point, a value per joint (or none at all)")
        if self.times[0] < 0 or any(b <= a for a, b in zip(self.times, self.times[1:], strict=False)):
            raise ValueError("the points' times must rise from 0 or later")

    @classmethod
    def from_start(cls, start: Mapping[str, float], names: Sequence[str], times: Sequence[float],
                   positions: Sequence[Sequence[float]], velocities: Sequence[Sequence[float]] = ()) -> Trajectory:
        """The points as given, led by `start` (the joints where they stand) at 0 when the first point is later - a
        trajectory whose first point is at 0 starts there, as MoveIt's do."""
        times, positions, velocities = list(times), [tuple(p) for p in positions], [tuple(v) for v in velocities]
        if times and times[0] > 0:
            times.insert(0, 0.0)
            positions.insert(0, tuple(start[n] for n in names))
            if velocities:
                velocities.insert(0, (0.0,) * len(names))
        return cls(tuple(names), tuple(times), tuple(positions), tuple(velocities))

    @property
    def duration(self) -> float:
        return self.times[-1]

    def at(self, t: float) -> tuple[list[float], list[float]]:
        """Positions and velocities `t` s after the start: the first point before it, the last (at rest) after."""
        if t <= self.times[0]:
            return list(self.positions[0]), [0.0] * len(self.names)
        if t >= self.times[-1]:
            return list(self.positions[-1]), [0.0] * len(self.names)
        i = bisect.bisect_right(self.times, t) - 1
        t0, t1 = self.times[i], self.times[i + 1]
        h, s = t1 - t0, (t - t0) / (t1 - t0)
        p0, p1 = self.positions[i], self.positions[i + 1]
        if not self.velocities:
            return ([a + (b - a) * s for a, b in zip(p0, p1, strict=True)],
                    [(b - a) / h for a, b in zip(p0, p1, strict=True)])
        v0, v1 = self.velocities[i], self.velocities[i + 1]
        # cubic Hermite: the positions and velocities at both ends
        h00, h10, h01, h11 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s, -2 * s**3 + 3 * s**2, s**3 - s**2
        d00, d10, d01, d11 = 6 * s**2 - 6 * s, 3 * s**2 - 4 * s + 1, -6 * s**2 + 6 * s, 3 * s**2 - 2 * s
        positions = [h00 * a + h10 * h * va + h01 * b + h11 * h * vb for a, b, va, vb in zip(p0, p1, v0, v1, strict=True)]
        velocities = [(d00 * a + d10 * h * va + d01 * b + d11 * h * vb) / h
                      for a, b, va, vb in zip(p0, p1, v0, v1, strict=True)]
        return positions, velocities


def scene(mjcf: Path) -> mujoco.MjSpec:
    """arm.xml with the sim's options, the table, a light and a position servo (gains set later) on each joint that
    is not an equality's follower."""
    spec = mujoco.MjSpec.from_file(str(mjcf))
    spec.option.timestep = TIMESTEP_S
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST   # the servos' damping taken implicitly
    spec.add_texture(name="table", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.82, 0.82, 0.80], rgb2=[0.72, 0.72, 0.70], width=256, height=256)
    spec.add_material(name="table", textures=["", "table"], texrepeat=[8, 8])
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_PLANE, material="table",
                            size=[TABLE_SIZE_M[0] / 2, TABLE_SIZE_M[1] / 2, 0.01], pos=[0, 0, -TABLE_GAP_M])
    spec.worldbody.add_light(name="sun", pos=[0, 0, 2], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    followers = {e.name1 for e in spec.equalities if e.type == mujoco.mjtEq.mjEQ_JOINT}
    for joint in spec.joints:
        if joint.name not in followers:
            spec.add_actuator(name=joint.name, target=joint.name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                              gaintype=mujoco.mjtGain.mjGAIN_FIXED, biastype=mujoco.mjtBias.mjBIAS_AFFINE)
    return spec


class Sim:
    """The arm in MuJoCo from `start` (every joint's value; the followers' too), held there by its servos.
    `hold` and `follow` set the servos' targets; `step_until` runs the physics to a time."""

    def __init__(self, mjcf: Path, start: Mapping[str, float]) -> None:
        self.model = scene(mjcf).compile()
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.joints = tuple(m.joint(i).name for i in range(m.njnt))
        self.servos = tuple(m.actuator(i).name for i in range(m.nu))
        missing = set(self.joints) - set(start)
        if missing:
            raise ValueError(f"no start value for {sorted(missing)}")
        self._qpos = {n: int(m.joint(n).qposadr[0]) for n in self.joints}
        self._qvel = {n: int(m.joint(n).dofadr[0]) for n in self.joints}
        for name in self.joints:
            self.data.qpos[self._qpos[name]] = start[name]
        mujoco.mj_forward(m, self.data)
        mass = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, self.data, mass)
        w = 2 * math.pi * SERVO_HZ
        for i, name in enumerate(self.servos):
            inertia = mass[self._qvel[name], self._qvel[name]]
            kp, kv = inertia * w * w, 2 * inertia * w
            m.actuator_gainprm[i, 0] = kp
            m.actuator_biasprm[i, :3] = (0.0, -kp, -kv)
        self._lead = [float(m.actuator_biasprm[i, 2] / m.actuator_biasprm[i, 1]) for i in range(m.nu)]   # kv / kp
        self._index = {name: i for i, name in enumerate(self.servos)}
        self._targets = {name: float(start[name]) for name in self.servos}
        self._trajectory: Trajectory | None = None
        self._since = 0.0
        self._apply({}, {})

    @property
    def time(self) -> float:
        return float(self.data.time)

    def positions(self) -> dict[str, float]:
        return {n: float(self.data.qpos[a]) for n, a in self._qpos.items()}

    def velocities(self) -> dict[str, float]:
        return {n: float(self.data.qvel[a]) for n, a in self._qvel.items()}

    def targets(self) -> dict[str, float]:
        """Where the servos are headed now (on a trajectory: its point at this time)."""
        return dict(self._targets)

    def hold(self, targets: Mapping[str, float]) -> None:
        """Hold these joints at these values (at rest), ending any trajectory; the others keep their targets."""
        unknown = set(targets) - set(self.servos)
        if unknown:
            raise ValueError(f"no servo on {sorted(unknown)}")
        if self._trajectory is not None:
            self._targets.update(zip(self._trajectory.names, self._trajectory.at(self.time - self._since)[0],
                                     strict=True))
            self._trajectory = None
        self._targets.update(targets)
        self._apply({}, {})

    def follow(self, trajectory: Trajectory) -> None:
        """Follow `trajectory` from now; after its end its joints hold its last point."""
        unknown = set(trajectory.names) - set(self.servos)
        if unknown:
            raise ValueError(f"no servo on {sorted(unknown)}")
        self.hold({})
        self._trajectory, self._since = trajectory, self.time

    def following(self) -> Trajectory | None:
        return self._trajectory

    def elapsed(self) -> float:
        """Seconds since the trajectory being followed started."""
        return self.time - self._since

    def step_until(self, t: float) -> None:
        """Run the physics on to time `t` (s), the servos' targets updated every step."""
        while self.data.time + TIMESTEP_S / 2 <= t:
            if self._trajectory is not None:
                positions, velocities = self._trajectory.at(self.time - self._since)
                names = self._trajectory.names
                self._apply(dict(zip(names, positions, strict=True)), dict(zip(names, velocities, strict=True)))
            mujoco.mj_step(self.model, self.data)

    def _apply(self, positions: Mapping[str, float], velocities: Mapping[str, float]) -> None:
        self._targets.update(positions)
        for name, i in self._index.items():
            self.data.ctrl[i] = self._targets[name] + self._lead[i] * velocities.get(name, 0.0)
