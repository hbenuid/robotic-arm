"""gripper_j3_connector, parametric (lib/wrist/connector.py): LEGACY is the SolidWorks part - its plate and its boss, two
bodies (the volume / bbox match is tests/test_reference_match.py's) -, DEFAULT what the part builds: the plate alone,
5.75 thick, flat on the wrist roll pulley's face - the servo holder's and the cover's holes through it, the cage
screws' head counterbores in its pulley side, the rotor's 4 M4 through it into nut pockets open on its gripper face,
the cable bore (the stack along R': tests/wrist/test_roll_screws.py)."""
import math
from dataclasses import replace

import pytest

from lib.fasteners import M3_SHCS, M4_NUT, M4_NUT_UPRIGHT_PRESS_AF
from lib.geom import hex_circumdiameter
from lib.wrist import DEFAULT, LEGACY
from lib.wrist.layout import clamp_points_in_plate, module_to_plate, plate_to_module, stack_positions
from tests import built
from tests.helpers import is_inside

C = DEFAULT.connector
HEAD_DEPTH = M3_SHCS.head_h + C.cage_head_clear     # the cage screws' counterbores


@pytest.fixture(scope="module")
def legacy():
    from lib.wrist.connector import build_connector
    return build_connector(LEGACY)


def test_default_is_the_seated_plate():
    assert not LEGACY.connector.seated and C.seated
    assert DEFAULT.connector == replace(LEGACY.connector, seated=True, plate_t=5.75)
    assert LEGACY.connector.plate_t == 4.5 and C.bore == DEFAULT.roll.bore
    assert C.nut_af == M4_NUT_UPRIGHT_PRESS_AF and C.cage_head_bore == 5.7 and C.nut_floor == 1.0
    # the plate holds the M4 nut and its tip (0.15 under the gripper face) and the cage screws' heads (2.5 under them)
    S = stack_positions(DEFAULT)
    assert S["z_connector"] == S["z_face"] and S["z_gripper"] == pytest.approx(S["z_face"] + C.plate_t)
    assert S["z_gripper"] - S["z_clamp_tip"] == pytest.approx(0.15)
    assert S["z_clamp_nut"] - S["z_face"] == pytest.approx(C.nut_floor) and C.nut_floor >= 0.8
    assert C.plate_t - HEAD_DEPTH == pytest.approx(2.5)
    # the plate's (x, z) and the module's (x, y): one rotation and its inverse
    for x, z in clamp_points_in_plate():
        assert plate_to_module(*module_to_plate(*plate_to_module(x, z))) == pytest.approx(plate_to_module(x, z))
    # each nut's pocket inside the plate's flats with a wall to spare, clear of the cage screws' counterbores
    r_nut = hex_circumdiameter(C.nut_af) / 2.0
    for x, z in clamp_points_in_plate():
        assert C.half_width - (abs(x) + r_nut) >= 0.8, (x, z)
        for hx, hz, _ in C.holes:
            assert math.hypot(x - hx, z - hz) - r_nut - C.cage_head_bore / 2.0 >= 2.0
    # and each counterbore inside the disc's round end and the flats
    for hx, hz, _ in C.holes:
        assert C.disc_dia / 2.0 - (math.hypot(hx, hz) + C.cage_head_bore / 2.0) >= 0.8
        assert C.half_width - (abs(hx) + C.cage_head_bore / 2.0) >= 0.8


@pytest.mark.slow
def test_legacy_plate_and_boss(legacy):
    assert len(legacy.solids()) == 2
    plate, boss = sorted(legacy.solids(), key=lambda s: s.bounding_box().min.Y)
    assert (plate.bounding_box().min.Y, plate.bounding_box().max.Y) == pytest.approx((0.0, LEGACY.connector.plate_t))
    assert (boss.bounding_box().min.Y, boss.bounding_box().max.Y) == pytest.approx((LEGACY.connector.plate_t, LEGACY.connector.boss_y1))
    assert not is_inside(boss, 0.0, 8.0, 0.0) and is_inside(boss, C.bore_r_eq + 0.3, 8.0, 0.0)
    t = LEGACY.connector.plate_t
    assert not is_inside(plate, 0.0, t - 0.5, 0.0) and is_inside(plate, 0.0, t - 1.5, 0.0)   # the bore's 1 mm recess


@pytest.mark.slow
def test_the_part_is_the_seated_plate():
    part = built.part("gripper_j3_connector")
    assert part.is_valid and len(part.solids()) == 1
    t = C.plate_t
    bb = part.bounding_box()
    assert (bb.min.Y, bb.max.Y) == pytest.approx((0.0, t), abs=1e-6)
    assert (bb.min.X, bb.max.X) == pytest.approx((-C.half_width, C.half_width), abs=1e-6)
    # the plate, cut to its flats; the cable bore through
    assert is_inside(part, 0.0, t / 2.0, 15.0) and not is_inside(part, C.half_width + 0.5, 1.0, 0.0)
    for y in (0.5, t / 2.0, t - 0.5):
        assert not is_inside(part, 0.0, y, 0.0) and not is_inside(part, C.bore / 2.0 - 0.3, y, 0.0)
    # the 4 holes through, each with its head's counterbore from the pulley side (+Y), the plate whole under it
    for x, z, dia in C.holes:
        assert not is_inside(part, x, 1.0, z) and is_inside(part, x + dia / 2.0 + 0.3, 1.0, z)
        ring = x + (dia / 2.0 + C.cage_head_bore / 2.0) / 2.0
        assert not is_inside(part, ring, t - HEAD_DEPTH / 2.0, z) and is_inside(part, ring, t - HEAD_DEPTH - 0.5, z)
    # each M4's hole through; its nut's pocket open on the gripper face (y 0), the plate under it (nut_floor)
    for x, z in clamp_points_in_plate():
        r = math.hypot(x, z)
        ox, oz = x + 2.9 * x / r, z + 2.9 * z / r          # 2.9 off the screw's axis, away from R': inside the pocket's flat
        for y in (0.5, t - C.nut_floor - 0.5):
            assert not is_inside(part, x, y, z) and not is_inside(part, ox, y, oz)
        assert not is_inside(part, x, t - 0.5, z) and is_inside(part, ox, t - 0.5, oz)
    assert C.nut_floor + M4_NUT.h < t
