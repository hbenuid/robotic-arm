"""Where the gripper module (assemblies/gripper.py) puts its parts - frames as data, pure Python.

Two frames:
- the base frame B (lib/gripper/params.py BaseParams): the plate's bottom on z 0, x along the jaws' travel, the servo
  toward +z, the fingers toward -z - every placement is worked out in it;
- the module frame M (the arm places it: lib/mounts.py MODULE_MOUNTS "gripper#1", lib/wrist/layout.py
  gripper_frame_in_module): its origin on the wrist roll's axis R' on gripper_j3_connector's plate's gripper face, +Z
  along R' toward the fingertips, +Y along the jaws' travel (the connector plate's long axis), +X = Y x Z - so
  M = R_MB (B - (x0, 0, seat)): X = B's y, Y = B's x, Z = -B's z, the pinion's axis on R'.

At zero the racks are centred (the jaws 23 apart, their faces at x0 -/+ 11.5): rack a on +y and jaw a's finger on -x,
rack b and jaw b turned half round the axis; the pinion meshes both at 0 deg (90 deg is 3.5 of its 14 teeth: a gap faces
each rack's middle tooth). Jaw a opens toward -x (M -Y), jaw b toward +x.
"""
from __future__ import annotations

import math

from lib.datum import angles
from lib.gripper.params import DEFAULT, GripperConfig

_I = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
_TURN_Y = ((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))   # half a turn about y: rack a / jaw a, turned over
_TURN_X = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))   # half a turn about x: rack b / jaw b
_SERVO = ((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))     # the servo's frame upside down: its +Y (to the spline) -> -z
_M_FROM_B = ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))
_CONNECTOR = ((-1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, -1.0, 0.0))   # gripper_j3_connector's frame in M: its plate's +Y
#                                                                       face toward the pulley (-Z), its long axis z on -Y


def x0(cfg: GripperConfig = DEFAULT) -> float:
    """The pinion's axis on the base's x: the servo's case centred between the posts' inner faces, its spline
    servo.spline_x off the case's middle (0.75)."""
    b, s = cfg.base, cfg.servo
    return (b.posts_x[0][1] + b.posts_x[1][0]) / 2.0 - ((s.case_x[0] + s.case_x[1]) / 2.0 - s.spline_x)


def stations(cfg: GripperConfig = DEFAULT) -> dict[str, float]:
    """B-frame z of everything stacked along the axis (seat: the back plate's outer face on the connector's plate, M's
    z 0), and the fasteners' (FastenerParams): each screw's heads' bearing face, each nut's."""
    from lib.wrist.params import DEFAULT as WRIST  # gripper_j3_connector's plate (lib/wrist owns the connector)

    b, s, c, r = cfg.base, cfg.servo, cfg.cage, cfg.rack
    tab_face = b.post_top_z                                   # 22: the tabs on the posts' tops
    servo_back = tab_face + s.tab_face                        # 53.2: the servo's back (its frame's y 0)
    back_in = servo_back + c.back_gap                         # 53.4: the cage's back plate, from here ...
    seat = back_in + c.back_t                                 # 58.4: ... to the connector's plate
    rack = b.plate_t + r.t                                    # 10: each rack turned over, its bar on the plate ...
    jaw = rack - r.post_top                                   # -0.3: ... its posts' tips, where its jaw's arm (turned over) sits
    pinion = b.plate_t + cfg.layout.pinion_gap                # 4.25
    return {
        "tab_face": tab_face, "tab_back": tab_face + s.tab_t, "servo_back": servo_back, "back_in": back_in,
        "seat": seat,
        "spline_end": servo_back - s.spline_top,              # 8.0
        "pinion": pinion,
        "rack": rack, "jaw": jaw,
        "tips": jaw - cfg.jaw.finger_top,                     # -45.3: the fingertips
        "rack_head": rack - r.head_z,                         # 7.2: the rack screws' heads on their counterbores' floor ...
        "jaw_nut": jaw - cfg.jaw.t,                           # -3.3: ... their nuts on the jaw bosses' pocket floors
        "ear_top": tab_face + s.tab_t + c.ear_t,              # 27.4: the tab screws' heads on the cage's ears ...
        "tab_nut": b.nut_z[1],                                # 20.25: ... their nuts pulled up to the posts' traps' top
        # the cage screws' heads on their counterbores' floor in the connector's pulley side (60.9: plate_t less the head and
        # its clear) ...
        "plate_far": seat + WRIST.connector.plate_t - cfg.fasteners.screw.head_h - WRIST.connector.cage_head_clear,
        "cage_nut": back_in + (c.back_t + c.nut_h) / 2.0,     # 57.2: ... their nuts pulled to their slots' connector side
        "horn_head": pinion + cfg.pinion.head_z,              # 6.65: the horn screw's head on its recess's floor
    }


def connector_holes(cfg: GripperConfig = DEFAULT) -> list[tuple[float, float]]:
    """gripper_j3_connector's plate holes in the base frame (x, y): its frame's (x, z) -> the module's (-x, -z) -> B."""
    from lib.wrist.params import DEFAULT as WRIST

    return [(x0(cfg) - z, -x) for x, z, _ in WRIST.connector.holes]


# The fasteners' patterns, each in its rows' frame (rows()): a screw set's heads' bearing face on z 0, the heads in -Z and
# the shanks in +Z (lib/fasteners.py shcs()); its nut set's on the same axes, each nut's bearing face on z 0, the nut in +Z.

def rack_screw_points(cfg: GripperConfig = DEFAULT) -> list[tuple[float, float]]:
    """A rack's two screws (and their nuts in its jaw) in the rack's own frame - the jaw's too, which its row turns the
    same way: the posts' holes (the export's own x, RackParams.holes_x), on the posts' middle line."""
    r = cfg.rack
    return [(hx, sum(r.post_y) / 2.0) for hx in r.holes_x]


def tab_screw_points(cfg: GripperConfig = DEFAULT) -> list[tuple[float, float]]:
    """The tab screws (and their nuts): the posts' holes, in the base frame turned over about x (y -> -y)."""
    b = cfg.base
    return [(hx, -s * b.hole_y) for hx in b.holes_x for s in (1.0, -1.0)]


def cage_screw_points(cfg: GripperConfig = DEFAULT) -> list[tuple[float, float]]:
    """The cage's screws onto the connector (and their nuts): the connector's holes, likewise turned over."""
    return [(x, -y) for x, y in connector_holes(cfg)]


def cage_nut_turns(cfg: GripperConfig = DEFAULT) -> list[float]:
    """Each cage nut's first corner from +x (radians: lib/geom.py hex_prism), as its slot holds it (lib/gripper/body.py
    build_cage): the -x pair's slots run out along x - a corner on x -, the +x pair's across - turned 30 deg."""
    return [0.0 if x < x0(cfg) else math.radians(30.0) for x, _ in cage_screw_points(cfg)]


def _mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def _vec(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def to_module(point, cfg: GripperConfig = DEFAULT) -> tuple:
    """A point of the base frame in the module frame."""
    seat = stations(cfg)["seat"]
    return tuple(round(v, 9) + 0.0 for v in _vec(_M_FROM_B, (point[0] - x0(cfg), point[1], point[2] - seat)))


def _row(rot_b, at_b, cfg: GripperConfig):
    """A part placed in the base frame (rotation, its origin) as a module-frame row placement."""
    return to_module(at_b, cfg), angles(_mul(_M_FROM_B, rot_b))


def rows(cfg: GripperConfig = DEFAULT) -> list:
    """The module's (part, role | None, placement in M) rows, at zero (the racks centred)."""
    s, z, x = cfg.servo, stations(cfg), x0(cfg)
    return [
        ("gripper_j3_connector", None, ((0.0, 0.0, 0.0), angles(_CONNECTOR))),
        ("gripper_cage", None, _row(_I, (0.0, 0.0, 0.0), cfg)),
        ("mg996r_servo", "gripper", _row(_SERVO, (x - s.spline_x, 0.0, z["servo_back"]), cfg)),
        ("gripper_base", None, _row(_I, (0.0, 0.0, 0.0), cfg)),
        ("gripper_pinion", None, _row(_I, (x, 0.0, z["pinion"]), cfg)),
        ("gripper_rack", "a", _row(_TURN_Y, (x, 0.0, z["rack"]), cfg)),
        ("gripper_rack", "b", _row(_TURN_X, (x, 0.0, z["rack"]), cfg)),
        ("gripper_jaw", "a", _row(_TURN_Y, (x, 0.0, z["jaw"]), cfg)),
        ("gripper_jaw", "b", _row(_TURN_X, (x, 0.0, z["jaw"]), cfg)),
        # the fasteners (FastenerParams), each set on its stations: a rack's screws and nuts turned as their rack and jaw,
        # the tab screws' and the cage screws' turned over (their heads toward +z), the horn screw as the pinion
        ("gripper_rack_screws", "a", _row(_TURN_Y, (x, 0.0, z["rack_head"]), cfg)),
        ("gripper_rack_screws", "b", _row(_TURN_X, (x, 0.0, z["rack_head"]), cfg)),
        ("gripper_rack_nuts", "a", _row(_TURN_Y, (x, 0.0, z["jaw_nut"]), cfg)),
        ("gripper_rack_nuts", "b", _row(_TURN_X, (x, 0.0, z["jaw_nut"]), cfg)),
        ("gripper_tab_screws", None, _row(_TURN_X, (0.0, 0.0, z["ear_top"]), cfg)),
        ("gripper_tab_nuts", None, _row(_TURN_X, (0.0, 0.0, z["tab_nut"]), cfg)),
        ("gripper_cage_screws", None, _row(_TURN_X, (0.0, 0.0, z["plate_far"]), cfg)),
        ("gripper_cage_nuts", None, _row(_TURN_X, (0.0, 0.0, z["cage_nut"]), cfg)),
        ("gripper_horn_screw", None, _row(_I, (x, 0.0, z["horn_head"]), cfg)),
    ]


def tool0(cfg: GripperConfig = DEFAULT) -> tuple:
    """The fingertips' midpoint in the module frame (robot/frames.py TOOL0_ORIGIN): on R'."""
    return to_module((x0(cfg), 0.0, stations(cfg)["tips"]), cfg)


def jaw_origin(cfg: GripperConfig = DEFAULT) -> tuple:
    """Where both jaw joints sit (robot/frames.py): on R', level with the racks' bars' outer faces."""
    return to_module((x0(cfg), 0.0, stations(cfg)["rack"]), cfg)
