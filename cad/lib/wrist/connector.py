"""build123d builder of gripper_j3_connector (ConnectorParams) in its SolidWorks part frame: the plate in the x-z plane,
y 0 .. plate_t, its +Y face toward the wrist roll's output. LEGACY: the plate and the boss, two bodies as SolidWorks
modelled them, the boss's 20-tooth bore (and its recess into the plate) as the circle of its area. DEFAULT (seated): one
body - the plate, thicker, flat on the wrist roll pulley's face (lib/wrist/roll.py): the cage screws' counterbores in its
+Y (pulley) side, the rotor's 4x M4 through it into nut pockets open on its gripper face (y 0), the cable bore."""
from __future__ import annotations

import build123d as bd

from lib.fasteners import M3_SHCS
from lib.geom import align_min, cylinder, nut_pocket, single_solid
from lib.units import NUDGE
from lib.wrist.layout import clamp_points_in_plate
from lib.wrist.params import DEFAULT, WristConfig


def _y_cylinder(radius: float, y0: float, y1: float, xz=(0.0, 0.0)):
    """A cylinder along +Y from y0 to y1, its axis through (x, z) = xz."""
    return bd.Pos(xz[0], y0, xz[1]) * bd.Rot(-90.0, 0.0, 0.0) * bd.Cylinder(radius, y1 - y0, align=align_min())


def _plate(cfg: WristConfig):
    """The plate: the Ø disc_dia disc cut to its flats (x +/- half_width), the servo holder's and the cover's 4 holes."""
    c = cfg.connector
    disc = _y_cylinder(c.disc_dia / 2.0, 0.0, c.plate_t)
    flats = bd.Pos(0.0, c.plate_t / 2.0, 0.0) * bd.Box(2.0 * c.half_width, c.plate_t + 2 * NUDGE, c.disc_dia + 2.0)
    plate = disc & flats
    for x, z, dia in c.holes:
        plate = plate - _y_cylinder(dia / 2.0, -NUDGE, c.plate_t + NUDGE, (x, z))
    return plate


def _seated_cuts(cfg: WristConfig):
    """The seated plate's cuts, built in a frame L with Z along -Y (L = (x, z, -y): R' toward the gripper, the plate from
    z = -plate_t (its pulley side) to 0 (its gripper face)) so lib.geom's Z-axis cutters serve, then turned into the part
    frame: the cable bore; each cage screw's head counterbore from the pulley side; each M4's hole and its nut's closed
    hex pocket from nut_floor over the pulley side out through the gripper face, a flat toward the bore."""
    c, d = cfg.connector, cfg.roll
    t = c.plate_t
    head_depth = M3_SHCS.head_h + c.cage_head_clear               # the cage screw's head (3) + clear
    cuts = [cylinder(c.bore / 2.0, t + 2 * NUDGE, z0=-t - NUDGE)]
    for x, z, _dia in c.holes:
        cuts.append(cylinder(c.cage_head_bore / 2.0, head_depth + NUDGE, (x, z), z0=-t - NUDGE))
    for x, z in clamp_points_in_plate(cfg):
        cuts.append(cylinder(d.bolt_dia / 2.0, t + 2 * NUDGE, (x, z), z0=-t - NUDGE))
        cuts.append(nut_pocket(x, z, c.nut_af, -t + c.nut_floor, NUDGE))
    return bd.Rot(90.0, 0.0, 0.0) * bd.Compound(cuts)                # L (x, y, z) -> part (x, -z, y)


def build_connector(cfg: WristConfig = DEFAULT):
    c = cfg.connector
    if not c.seated:
        plate = _plate(cfg) - _y_cylinder(c.bore_r_eq, c.plate_t - c.recess_depth, c.plate_t + NUDGE)
        boss = _y_cylinder(c.boss_dia / 2.0, c.plate_t, c.boss_y1) - _y_cylinder(c.bore_r_eq, c.plate_t - NUDGE, c.boss_y1 + NUDGE)
        return bd.Compound([single_solid(plate), single_solid(boss)])
    return single_solid(_plate(cfg) - _seated_cuts(cfg))
