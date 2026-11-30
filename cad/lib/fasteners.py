"""The arm's own fasteners - a leaf (lib/params.py re-exports it; the lib/ packages that size a hole, a nut pocket or a
screw for them import it directly).

The standard sizes, the clearance holes printed parts take, and the plain-geometry screws and nut the arm's purchased
screw / nut parts are built from (the pulley bolts, the base motor mount's bolts, the elbow motor's screws, the idlers'
axles and nuts, the gripper's; the drive's patterns, cycloidal_housing_bolts and the rest, are its own): no
thread; a socket head's head carries its hex socket, a pan head's its cross recess, a nut its bore at the thread's
nominal diameter, so a screw runs through its nut line-to-line. Volumes are those of that geometry (the masses in
lib/params.py).

Tags as in lib/params.py. Units mm.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import build123d as bd

from lib.geom import cylinder, hex_prism, single_solid, through
from lib.units import NUDGE

# Close clearance holes for the arm's screws through printed parts.
M2_CLEAR = 2.4          # [DESIGN] M2 (the KY-003 board's screws through the base_yaw home bracket)
M3_CLEAR = 3.4          # [DESIGN] M3
M4_CLEAR = 4.4          # [DESIGN] M4 (the elbow block's and the 90T pulleys' pulley bolts)
M5_CLEAR = 5.5          # [DESIGN] M5

M3_PITCH = 0.5          # [DATASHEET] M3 coarse thread
M4_PITCH = 0.7          # [DATASHEET] M4 coarse thread
M5_PITCH = 0.8          # [DATASHEET] M5 coarse thread


@dataclass(frozen=True)
class ShcsSize:
    """A socket head cap screw (ISO 4762)."""
    d: float              # thread (and shank) diameter
    head_dia: float       # dk max
    head_h: float         # k max
    socket_af: float      # hex socket, across flats (the key size)
    socket_depth: float   # t min


@dataclass(frozen=True)
class PanSize:
    """A cross-recessed pan head screw (ISO 7045), its head a plain cylinder (the crown's dome left out)."""
    d: float              # thread (and shank) diameter
    head_dia: float       # dk max
    head_h: float         # k max
    recess_len: float     # the cross recess: each arm's length across the head ...
    recess_w: float       # ... its width ...
    recess_depth: float   # ... and depth


@dataclass(frozen=True)
class NutSize:
    """A hex nut (ISO 4032)."""
    d: float              # thread diameter: the modelled bore
    af: float             # s max
    h: float              # m max


M2_SHCS = ShcsSize(2.0, 3.8, 2.0, 1.5, 1.0)   # [DATASHEET] ISO 4762 M2
M2_NUT = NutSize(2.0, 4.0, 1.6)               # [DATASHEET] ISO 4032 M2
M4_SHCS = ShcsSize(4.0, 7.0, 4.0, 3.0, 2.0)   # [DATASHEET] ISO 4762 M4
M4_NUT = NutSize(4.0, 7.0, 3.2)               # [DATASHEET] ISO 4032 M4
M3_SHCS = ShcsSize(3.0, 5.5, 3.0, 2.5, 1.3)   # [DATASHEET] ISO 4762 M3
M3_NUT = NutSize(3.0, 5.5, 2.4)               # [DATASHEET] ISO 4032 M3
M3_PAN = PanSize(3.0, 5.6, 2.4, 3.2, 0.8, 1.2)   # [DATASHEET] ISO 7045 M3 (dk, k); the recess [ESTIMATE] (a PH1's)
M5_SHCS = ShcsSize(5.0, 8.5, 5.0, 4.0, 2.5)   # [DATASHEET] ISO 4762 M5 (the wrist idler's axle)
M5_NUT = NutSize(5.0, 8.0, 4.7)               # [DATASHEET] ISO 4032 M5

# The press for an M4 nut (M4_NUT, s 7) in a hex pocket printed ON ITS SIDE - its axis along the bed, a corner up -,
# PETG at 0.20 (the M4 NUT SIDE gauge, lib/gauges/fits.py m4hexs): the screw pulls the nut home, it stays when the
# screw is out; 6.85 took no nut, even drawn in. Every M4 press pocket that prints on its side takes it - the base's
# posts, the motor plate's sleeve lugs, the elbow 90T's channels in forearm_roll_block, the wrist 90T's in wrist_link.
M4_NUT_SIDE_PRESS_AF = 7.15   # [MEASURE]
# The same press in a pocket printed UPRIGHT - its axis up, a corner across -, PETG at 0.20, the pocket opening on the
# bed (j1_coupler_plate's test plate): the nut goes in with a push and stays when the part is turned over. Every upright
# M4 press pocket takes it - j1_coupler_plate's (the 120T's nuts and the plate screws'), forearm_roll_shaft's (the rotor
# clamp's nuts, lib/forearm/params.py RollDriveParams.clamp_nut_af); a pocket the nut drops into
# (the drive's housing nuts, lib/cycloidal/params.py bolt_nut_pocket_af) is no press.
M4_NUT_UPRIGHT_PRESS_AF = 7.1   # [MEASURE]

# The snug fits of an M4 socket head screw (M4_SHCS) through a part printed at LAYER_H_FINE (lib/params.py), its axis
# upright - PETG at 0.16, measured on the 120T pulley's test plate: the shank's hole it slides through by hand with no
# play, and the head's counterbore it goes into by hand and stays in when the part is turned over (M4_CLEAR and a 7.4
# counterbore both had play there). Every 0.16 part with M4 screws through it takes them - the 90T and 120T pulleys
# (lib/pulley/params.py DEFAULT); the forearm roll pulley takes the hole (its rotor clamp's heads sink in wider
# counterbores, lib/forearm/params.py RollDriveParams clamp_*).
M4_CLEAR_FINE = 4.2           # [MEASURE]
M4_HEAD_BORE_FINE = 7.05      # [MEASURE]
# The shank's snug hole at LAYER_H (0.20), its axis upright - measured on j1_coupler_plate's test plate (6 long), the
# same size as at 0.16. Every 0.20 M4 clearance hole printed upright takes it - j1_coupler_plate's and j1_coupler's
# plate screws, the 120T's holes through the plate, j1_motor_leg's foot screws, the drive's housing bolts (the shell
# ring, j1_link) and the output hub's, j1_link's gearbox screws, the elbow and wrist flanges' 90T screws, the forearm
# roll shaft's clamp screws; a hole printed
# on its side keeps M4_CLEAR (untested there).
M4_CLEAR_UPRIGHT = 4.2        # [MEASURE]


def hex_area(across_flats: float) -> float:
    return math.sqrt(3.0) / 2.0 * across_flats * across_flats


def shcs_volume(size: ShcsSize, length: float) -> float:
    """The modelled screw's volume: the head less its socket, and the shank `length` long (under the head)."""
    head = math.pi * (size.head_dia / 2.0) ** 2 * size.head_h - hex_area(size.socket_af) * size.socket_depth
    return head + math.pi * (size.d / 2.0) ** 2 * length


def _cross_area(size: PanSize) -> float:
    """The cross recess's section: two arms crossing, their shared square counted once."""
    return 2.0 * size.recess_len * size.recess_w - size.recess_w * size.recess_w


def pan_volume(size: PanSize, length: float) -> float:
    """The modelled pan head screw's volume: the head less its cross recess, and the shank `length` long."""
    head = math.pi * (size.head_dia / 2.0) ** 2 * size.head_h - _cross_area(size) * size.recess_depth
    return head + math.pi * (size.d / 2.0) ** 2 * length


def nut_volume(size: NutSize) -> float:
    """The modelled nut's volume: the hex less its bore."""
    return (hex_area(size.af) - math.pi * (size.d / 2.0) ** 2) * size.h


def shcs(size: ShcsSize, length: float, xy=(0.0, 0.0)):
    """One screw: the head's bearing face on z=0, the head in -Z (its socket open at the top, z = -head_h), the shank in
    +Z to z = length."""
    head = cylinder(size.head_dia / 2.0, size.head_h, xy, z0=-size.head_h)
    socket = bd.Pos(xy[0], xy[1], -size.head_h - NUDGE) * hex_prism(size.socket_af, 0.0, size.socket_depth + NUDGE)
    return single_solid(head - socket + cylinder(size.d / 2.0, length, xy))


def pan_screw(size: PanSize, length: float, xy=(0.0, 0.0)):
    """One pan head screw, as shcs(): the head's bearing face on z=0, the head in -Z (its cross recess open at the top,
    z = -head_h, the arms along X and Y), the shank in +Z to z = length."""
    head = cylinder(size.head_dia / 2.0, size.head_h, xy, z0=-size.head_h)
    z0 = -size.head_h - NUDGE
    cross = (bd.Pos(xy[0], xy[1], z0) * bd.extrude(bd.Rectangle(size.recess_len, size.recess_w), amount=size.recess_depth + NUDGE)
             + bd.Pos(xy[0], xy[1], z0) * bd.extrude(bd.Rectangle(size.recess_w, size.recess_len), amount=size.recess_depth + NUDGE))
    return single_solid(head - cross + cylinder(size.d / 2.0, length, xy))


def hex_nut(size: NutSize, angle_rad: float, xy=(0.0, 0.0), z0: float = 0.0):
    """One nut standing on z0 (its bearing face), a corner at `angle_rad` from +X (lib.geom.hex_prism), the bore on
    its axis."""
    nut = bd.Pos(xy[0], xy[1], z0) * hex_prism(size.af, angle_rad, size.h)
    return single_solid(nut - through(size.d / 2.0, size.h, xy, z0))

