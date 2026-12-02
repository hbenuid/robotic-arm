"""The base's stiffened tower (lib/base/params.py TowerParams, CAP_CLEAR; lib/base/body.py _walls, _tower_under,
_corner_slopes) and the base in two prints (TowerSplitParams; _split_base, build_base_tower): the cap thickened down to
the running gap over the 120T, the inside a prism from the plate's top up to the cap with a 45 degree chamfer into the
cap's underside, the sides carried on to the joint face, the corners at the joint face sloped; cut at the plate's top
into the base and the tower (base_tower), the step under the plate a 45 degree band post to post with the plate inside
it cut along its slope - one face per flat - up to the tie bar, the frame round the window between the joint posts,
7 M4 down from the cap into nuts pressed into the band - probed on the built parts, their clearances to what turns
inside them measured. The tower, its bolts and nuts have no reference (lib/reference.py NO_REFERENCE): THIS file locks
their numbers."""
import math

import pytest

import parts
from lib import params as PARAMS
from lib import reference as R
from lib.base import (
    DEFAULT,
    LEGACY,
    inner_r,
    joint_window,
    mount_inner_half,
    outer_r,
    slit_band,
    tower_bolt_points,
    tower_bolt_y,
)
from lib.base.params import CAP_CLEAR, YAW_BELT_Y
from lib.fasteners import nut_volume, shcs_volume
from lib.pulley import YAW
from tests import built
from tests.helpers import interference, is_inside

T, C, P, J, S, SP = DEFAULT.tower, DEFAULT.cap, DEFAULT.plate, DEFAULT.joint, DEFAULT.shell, DEFAULT.split
FLANGE_TOP = YAW_BELT_Y + YAW.band_y1 / 2.0 + YAW.flange_t     # the 120T's flange on the cap's side: the belt centred on its band
X_POST = J.split_x - J.post_t                                   # the joint posts' back faces: the tie bar from here
# name -> (solids, volume mm^3, bbox min, bbox size): the build's own numbers
LOCKS = {
    "base_tower": (1, 197889.032, (-63.391857, -33.4, -63.391857), (118.391857, 28.307252, 126.783714)),
    "base_tower_bolts": (7, 3607.385, (-56.3, -56.3, -4.0), (81.8, 112.6, 34.0)),
    "base_tower_nuts": (7, 669.063, (-56.3, -56.3, 0.0), (82.341452, 112.6, 3.2)),
}


def test_the_numbers():
    """The cap's underside CAP_CLEAR (the running gap) over the 120T's flange: 12.9 thick, 9.9 under the thrust groove
    (the SolidWorks 8.9 and 5.9); the inside well off the 120T's flange, its chamfer under the cap the user's 5; LEGACY
    keeps the SolidWorks tower in one piece."""
    assert LEGACY.tower is None and LEGACY.split is None and DEFAULT.tower is not None and DEFAULT.split is not None
    assert C.underside_y - FLANGE_TOP == pytest.approx(CAP_CLEAR) == pytest.approx(1.5)
    assert C.top_y - C.underside_y == pytest.approx(12.907252, abs=1e-6)
    assert C.groove_y0 - C.underside_y == pytest.approx(9.907252, abs=1e-6)
    assert LEGACY.cap.top_y - LEGACY.cap.underside_y == pytest.approx(8.907252, abs=1e-6)
    assert T.inside - YAW.flange_dia / 2.0 == pytest.approx(8.356814, abs=1e-6)
    assert T.inside < inner_r(DEFAULT, C.underside_y) and T.sides_to_joint
    assert 0.0 < T.under_deg <= 45.0 + 1e-9 and T.corner_deg == 25.0     # the step prints unsupported; the user's slope
    assert T.cap_chamfer == 5.0 and T.inside - T.cap_chamfer > C.boss_r                   # the user's pick, clear of the boss


def test_the_split_layout():
    """The 7 M4: bolt_r off the inside lines - on the round half's flats (their normals' way) and on the sides -, a hole's
    wall 3.2 to the inside and 3.18 to the outside at the cap's top face, the counterbore 1.58 in from the outside and 4.0
    off the thrust groove; the heads 0.5 under the cap's top face; M4 x 30 down to the nuts' undersides, 3.4 of the
    plate over the nuts; the band's top edge 5.5 in from the tower's inside, so the tower stands on a ledge all round;
    the window 56 wide, its top flush with the tensioner's rails under the mount's plate."""
    pts = tower_bolt_points()
    assert len(pts) == 7 and sorted(d for _, _, d in pts) == [-90.0, -90.0, 90.0, 90.0, 135.0, 180.0, 225.0]
    for x, z, deg in pts:
        n = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
        assert x * n[0] + z * n[1] == pytest.approx(SP.bolt_r)                # bolt_r out along its flat's normal
    assert [c for x, z, d in pts if d in (135.0, 225.0) for c in (x, z)] == pytest.approx([-28.849957, 45.820519, -28.849957, -45.820519], abs=1e-6)
    top_r = outer_r(DEFAULT, C.top_y)
    assert SP.bolt_r - SP.hole_dia / 2.0 - T.inside == pytest.approx(3.2)
    assert top_r - SP.bolt_r - SP.hole_dia / 2.0 == pytest.approx(3.17619, abs=1e-6)
    assert top_r - SP.bolt_r - SP.head_bore / 2.0 == pytest.approx(1.57619, abs=1e-6)
    assert SP.bolt_r - SP.head_bore / 2.0 - C.groove_r[1] == pytest.approx(4.0)
    y = tower_bolt_y()
    assert C.top_y - y["y_head"] == pytest.approx(SP.bolt.head_h + 0.5) and SP.bolt_len == 30.0
    assert y["y_head"] - y["y_tip"] == pytest.approx(SP.bolt_len) and y["y_nut"] - y["y_tip"] == pytest.approx(SP.nut.h)
    assert y["y_cut"] == P.y[1] and y["y_cut"] - y["y_nut"] == pytest.approx(3.392748, abs=1e-6)
    assert T.inside - SP.band_inside == pytest.approx(5.5) and SP.nut_pocket_af > SP.nut.af
    window = joint_window()
    zs, ys = zip(*window, strict=True)
    assert max(zs) - min(zs) == SP.window_w == 56.0 and min(ys) - S.y0 == pytest.approx(SP.window_foot)
    assert max(ys) == pytest.approx(P.y[0] - DEFAULT.idler.rail_h) and max(ys) - min(ys) == pytest.approx(53.05)
    assert SP.window_w / 2.0 < mount_inner_half()                                     # inside the posts' window


def test_the_parts_have_no_reference():
    for name, (pieces, volume, lo, size) in LOCKS.items():
        mod, shape = parts.load(name), parts.build(name)
        assert parts.GROUPS[name] == "base" and name not in parts.unplaced() and len(shape.solids()) == pieces
        assert parts.bought(name) == (name != "base_tower")
        assert R.NO_REFERENCE[name].startswith(("parts/base/", "lib/base/body.py"))
        assert R.solid_volume(shape) == pytest.approx(volume, abs=1e-3)
        bb = shape.bounding_box()
        assert tuple(bb.min) == pytest.approx(lo, abs=1e-6) and tuple(bb.size) == pytest.approx(size, abs=1e-6)
        if parts.bought(name):
            assert mod.PURCHASE_QTY == pieces
    assert parts.load("base_tower_bolts").MASS_G == pytest.approx(PARAMS.STEEL_DENSITY * 7 * shcs_volume(SP.bolt, SP.bolt_len))
    assert parts.load("base_tower_nuts").MASS_G == pytest.approx(PARAMS.STEEL_DENSITY * 7 * nut_volume(SP.nut))


@pytest.fixture(scope="module")
def base():
    return built.part("base")


@pytest.fixture(scope="module")
def tower():
    return built.part("base_tower")


@pytest.mark.slow
def test_the_cut(base, tower):
    """The base ends at the plate's top, the tower starts there; the two never overlap."""
    assert base.bounding_box().max.Y == pytest.approx(P.y[1]) and tower.bounding_box().min.Y == pytest.approx(P.y[1])
    assert interference(base, tower) < 1e-3 and base.distance_to(tower) < 0.01


@pytest.mark.slow
def test_the_inside_runs_straight_up(tower):
    """The inside a prism `inside` off the axis from the plate's top up to cap_chamfer under the cap: the sides (at the
    round's end and at the joint face), the round half's flat on -X; solid outside it, open inside; then the chamfer in
    at 45 degrees to the cap's underside."""
    for y in (P.y[1] + 0.5, (P.y[1] + C.underside_y) / 2.0, C.underside_y - T.cap_chamfer - 0.5):
        for x in (0.5, J.split_x - 1.0):
            for sz in (1.0, -1.0):
                assert is_inside(tower, x, y, sz * (T.inside + 0.5)) and not is_inside(tower, x, y, sz * (T.inside - 0.5))
        assert is_inside(tower, -(T.inside + 0.5), y, 0.0) and not is_inside(tower, -(T.inside - 0.5), y, 0.0)
    for up in (1.0, 4.0):                                             # the chamfer: in by as much as it is up
        y, r = C.underside_y - T.cap_chamfer + up, T.inside - up
        assert is_inside(tower, -(r + 0.3), y, 0.0) and not is_inside(tower, -(r - 0.3), y, 0.0)
        assert is_inside(tower, 20.0, y, r + 0.3) and not is_inside(tower, 20.0, y, r - 0.3)
    x = (31.8 + T.inside) / 2.0                                       # between the boss and the inside
    assert is_inside(tower, x, C.underside_y + 0.3, 0.0) and not is_inside(tower, x, C.underside_y - 0.3, 0.0)


@pytest.mark.slow
def test_the_sides_reach_the_joint_face_and_the_corners_slope(tower):
    """The sides above the plate run out to the joint face; outside the cap's octagon there they slope down from its
    +X diagonal flats at corner_deg - 10.2 down at the joint face's corner."""
    k = math.tan(math.radians(T.corner_deg))
    for sz in (1.0, -1.0):
        x, z = J.split_x - 5.0, sz * 55.0
        d = (x + abs(z)) / math.sqrt(2.0)                              # out across the diagonal flat
        y = C.top_y - k * (d - S.r)                                    # the slope there
        assert is_inside(tower, x, y - 0.4, z) and not is_inside(tower, x, y + 0.4, z)
        assert is_inside(tower, 10.0, C.top_y - 0.3, sz * 50.0)         # inside the octagon: the cap's top face as it was
    drop = k * ((J.split_x + S.r) / math.sqrt(2.0) - S.r)
    assert drop == pytest.approx(10.203, abs=1e-3)
    assert is_inside(tower, J.split_x - 0.5, P.y[1] + 3.0, outer_r(DEFAULT, P.y[1] + 3.0) - 1.0)   # the side at the joint face


@pytest.mark.slow
def test_the_band_runs_post_to_post(base):
    """Under the tower, all round from one joint post to the other, the band steps back to the wall at under_deg from
    band_inside at the plate's top, ended flat under_slit_clear over the slits' band - where the plate is, the plate
    with it (its edge the band's slope, no strip over the inside) up to the posts' back faces: each of the band's five
    flats one face from its flat end to the plate's top."""
    t = math.tan(math.radians(T.under_deg))
    for deg, along in ((135.0, 0.0), (180.0, 10.0), (225.0, 0.0)):  # on each flat's normal, off its bolt's pocket
        u = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
        for drop in (2.0, 6.0, 9.0):
            y, r = P.y[1] - drop, SP.band_inside + drop / t
            for rr, solid in ((r + 0.5, True), (r - 0.5, False)):
                assert is_inside(base, rr * u[0] - along * u[1], y, rr * u[1] + along * u[0]) == solid
    for x in (10.0, 33.0, X_POST - 1.0):                             # the sides, between their bolts' pockets
        for sz in (1.0, -1.0):
            for drop in (2.0, 6.0, 9.0):
                y, r = P.y[1] - drop, SP.band_inside + drop / t
                assert is_inside(base, x, y, sz * (r + 0.5)) and not is_inside(base, x, y, sz * (r - 0.5))
    y_end = slit_band(DEFAULT)[1] + T.under_slit_clear
    r = inner_r(DEFAULT, y_end) - 0.5
    assert is_inside(base, -r, y_end + 0.3, 0.0) and not is_inside(base, -r, y_end - 0.3, 0.0)
    slope = [f for f in base.faces() if abs(f.normal_at().Y + math.sqrt(0.5)) < 1e-3 and f.center().X < X_POST
             and math.hypot(f.center().X, f.center().Z) > SP.band_inside]
    assert len(slope) == 5
    for f in slope:
        bb = f.bounding_box()
        assert bb.min.Y == pytest.approx(y_end, abs=1e-3) and bb.max.Y == pytest.approx(P.y[1], abs=1e-3)


@pytest.mark.slow
def test_the_tie_bar_and_the_window(base):
    """Past the posts' back faces the plate runs on across the end (the tie bar), over the frame between the posts and
    the window through it - 56 wide, its foot window_foot over the bottom face, its top flush with the tensioner's rails,
    its corners chamfered window_chamfer."""
    x = (X_POST + J.split_x) / 2.0
    _zs, ys = zip(*joint_window(), strict=True)
    y0, y1, w = min(ys), max(ys), SP.window_w / 2.0
    assert all(is_inside(base, x, y, 0.0) for y in (P.y[1] - 0.5, P.y[0] - 0.5, y1 + 0.5, y0 - 0.5))
    assert not any(is_inside(base, x, y, 0.0) for y in (y1 - 0.5, y0 + 0.5))
    mid = (y0 + y1) / 2.0
    for sz in (1.0, -1.0):
        assert is_inside(base, x, mid, sz * (w + 0.5)) and not is_inside(base, x, mid, sz * (w - 0.5))
        assert is_inside(base, x, y0 + 1.0, sz * (w - 1.0)) and is_inside(base, x, y1 - 1.0, sz * (w - 1.0))   # the chamfers
        assert not is_inside(base, x, y0 + SP.window_chamfer, sz * (w - 1.0))
    assert not is_inside(base, X_POST - 1.0, P.y[1] - 0.5, 0.0)            # the plate's neck over the inside: gone


@pytest.mark.slow
def test_the_bolts_hold_the_tower(base, tower):
    """Each M4's hole open from the cap's top face down through the cut to its nut's pocket, the counterbore over it,
    the pocket open from under the band up to its roof - a flat toward the axis -, the base solid over it; in place the
    heads on the counterbores' floors and the nuts on the pockets' roofs, nothing overlapping; the heads 1.5 (the
    running gap) under the turning j1_coupler_plate."""
    y = tower_bolt_y()
    side = SP.hole_dia / 2.0 + 0.5                                     # off the hole, in the counterbore or the pocket
    for x, z, deg in tower_bolt_points():
        n = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
        assert not any(is_inside(tower, x, yy, z) for yy in (P.y[1] + 0.3, (P.y[1] + C.top_y) / 2.0, C.top_y - 0.3))
        assert not is_inside(base, x, P.y[1] - 0.3, z) and not is_inside(base, x, y["y_nut"] + 0.3, z)
        assert not is_inside(tower, x + side * n[0], y["y_head"] + 0.3, z + side * n[1])
        assert is_inside(tower, x + side * n[0], y["y_head"] - 0.3, z + side * n[1])
        flat = SP.nut_pocket_af / 2.0                                  # the pocket's flats along the normal, its corners across
        assert not is_inside(base, x + (flat - 0.3) * n[0], y["y_nut"] - 0.3, z + (flat - 0.3) * n[1])
        assert is_inside(base, x + (flat + 0.3) * n[0], y["y_nut"] - 0.3, z + (flat + 0.3) * n[1])
        assert is_inside(base, x + side * n[0], y["y_nut"] + 0.3, z + side * n[1])     # the roof over the nut
    into = "base#1"
    bolts, nuts = built.placed("base_tower_bolts#1", into=into), built.placed("base_tower_nuts#1", into=into)
    for fastener in (bolts, nuts):
        assert interference(fastener, base) < 1e-3 and interference(fastener, tower) < 1e-3
    assert bolts.distance_to(tower) < 0.01 and nuts.distance_to(base) < 0.01 and interference(bolts, nuts) < 1e-3
    assert bolts.distance_to(built.placed("j1_coupler_plate#1", into=into)) == pytest.approx(1.5, abs=0.01)


@pytest.mark.slow
def test_what_turns_inside_keeps_clear(base, tower):
    """The 120T (turning) CAP_CLEAR or more off both prints; the belt 3 or more (the cap over its strands on the open
    side)."""
    pulley = built.placed("gt2_pulley_120t#1", into="base#1")
    belt = built.placed("yaw_belt#1", into="base#1")
    for part in (base, tower):
        assert part.distance_to(pulley) >= CAP_CLEAR - 0.01
        assert part.distance_to(belt) >= 3.0
