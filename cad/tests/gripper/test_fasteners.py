"""The gripper's fasteners (assemblies/gripper.py; lib/gripper/params.py FastenerParams): each rack's 2 M3 onto its jaw +
their nuts (gripper_rack_screws / _nuts, one set per jaw), the 4 M3 clamping the cage's ears and the MG996R's tabs onto
the base's posts + their nuts (gripper_tab_screws / _nuts), the cage's 4 M3 onto gripper_j3_connector's plate + their
nuts (gripper_cage_screws / _nuts) and the servo's horn screw holding the pinion (gripper_horn_screw). Purchased parts
with no reference (lib/reference.py NO_REFERENCE), which keep no reference file - THIS file locks their numbers (the
pieces, the modelled volume and the bounding box, measured on the build and written in), what they are and where they
sit: every one in a hole, pocket or counterbore the gripper's parts already have (no part changed for them). Their fit
against every other part of the module, and the racks' sets over the jaws' travel: tests/gripper/test_module.py."""
import math

import pytest
from build123d import Axis
from cad.build123d import closest_points

import parts
from assemblies import gripper as M
from lib import params as PARAMS
from lib import reference as R
from lib.fasteners import nut_volume, pan_volume, shcs_volume
from lib.gripper import DEFAULT as G
from lib.gripper import layout
from lib.wrist.params import DEFAULT as WRIST
from tests import built
from tests.helpers import interference

F, Z = G.fasteners, layout.stations()
RACK, RACK_NUTS = "gripper_rack_screws", "gripper_rack_nuts"
TAB, TAB_NUTS = "gripper_tab_screws", "gripper_tab_nuts"
CAGE, CAGE_NUTS = "gripper_cage_screws", "gripper_cage_nuts"
HORN = "gripper_horn_screw"
SCREWS, NUTS = (RACK, TAB, CAGE), (RACK_NUTS, TAB_NUTS, CAGE_NUTS)
# name -> (solids, volume mm^3, bbox min, bbox size): the build's own numbers
LOCKS = {
    RACK: (2, 340.534, (-23.14, 9.625, -3.0), (46.3, 5.5, 18.0)),
    RACK_NUTS: (2, 91.818, (-23.565426, 9.625, 0.0), (47.150853, 5.5, 2.4)),
    TAB: (4, 596.246, (-15.75, -7.75, -3.0), (53.5, 15.5, 15.0)),
    TAB_NUTS: (4, 183.635, (-16.175426, -7.75, 0.0), (54.350853, 15.5, 2.4)),
    CAGE: (4, 426.6, (-20.5, -5.25, -3.0), (42.5, 12.5, 9.0)),
    CAGE_NUTS: (4, 183.635, (-20.925426, -5.675426, 0.0), (42.925426, 13.350853, 2.4)),
    HORN: (1, 96.148, (-2.8, -2.8, -2.4), (5.6, 5.6, 8.4)),
}
# name -> (length under the head, order line's size, mass constant)
SCREW_SPECS = {
    RACK: (F.rack_len, "M3 x 15", PARAMS.GRIPPER_RACK_SCREWS_MASS_G),
    TAB: (F.tab_len, "M3 x 12", PARAMS.GRIPPER_TAB_SCREWS_MASS_G),
    CAGE: (F.cage_len, "M3 x 6", PARAMS.GRIPPER_CAGE_SCREWS_MASS_G),
}
NUT_MASSES = {RACK_NUTS: PARAMS.GRIPPER_RACK_NUTS_MASS_G, TAB_NUTS: PARAMS.GRIPPER_TAB_NUTS_MASS_G,
              CAGE_NUTS: PARAMS.GRIPPER_CAGE_NUTS_MASS_G}
# each set and the part it bears on (a head's seat, a nut's pocket), in the module
SEATS = {f"{RACK}:a": "gripper_rack:a", f"{RACK}:b": "gripper_rack:b", f"{RACK_NUTS}:a": "gripper_jaw:a",
         f"{RACK_NUTS}:b": "gripper_jaw:b", TAB: "gripper_cage", TAB_NUTS: "gripper_base", CAGE: "gripper_j3_connector",
         CAGE_NUTS: "gripper_cage", HORN: "gripper_pinion"}


@pytest.fixture(scope="module")
def module():
    return built.model(M.gripper)


def _leaf(module, label):
    return next(c for c in module.children if c.label == label)


def test_they_are_purchased_parts_with_no_reference_in_the_module():
    for name in (*SCREWS, *NUTS, HORN):
        mod = parts.load(name)
        assert parts.GROUPS[name] == "gripper" and parts.bought(name) and mod.PURCHASE_QTY == LOCKS[name][0], name
        assert R.NO_REFERENCE[name] == f"parts/gripper/{name}.py:_envelope()" and name not in parts.unplaced(), name
    # a rack's set rides with its jaw (one row each, roles a / b); the rest hold the base body together
    for side in ("a", "b"):
        assert {f"{RACK}:{side}", f"{RACK_NUTS}:{side}"} <= M.BODIES[f"jaw_{side}"]
    assert {TAB, TAB_NUTS, CAGE, CAGE_NUTS, HORN} <= M.BODIES["base"]
    roles = sorted((part, role) for part, role, _ in M.OCCURRENCES if part in (*SCREWS, *NUTS, HORN))
    assert roles == sorted([(RACK, "a"), (RACK, "b"), (RACK_NUTS, "a"), (RACK_NUTS, "b"), (TAB, None), (TAB_NUTS, None),
                            (CAGE, None), (CAGE_NUTS, None), (HORN, None)])


def test_the_screws_and_nuts():
    """ISO 4762 M3 at their lengths, ISO 4032 M3, the horn an ISO 7045 M3 pan head; each pattern on its holes (the tab
    and cage screws' mirrored in y: their rows turn them over about x) with its nuts on the same points; the masses the
    modelled steel."""
    for name, (length, spec, mass) in SCREW_SPECS.items():
        mod = parts.load(name)
        n = LOCKS[name][0]
        assert mod.SCREW == F.screw == PARAMS.M3_SHCS and mod.LENGTH == length, name
        assert mod.PURCHASE_SPEC == f"{spec} socket head cap screw (ISO 4762)", name
        assert mod.MASS_G == mass == pytest.approx(PARAMS.STEEL_DENSITY * n * shcs_volume(F.screw, length)), name
    for name, mass in NUT_MASSES.items():
        mod = parts.load(name)
        assert mod.NUT == F.nut == PARAMS.M3_NUT and mod.PURCHASE_SPEC == "M3 hex nut (ISO 4032)", name
        assert mod.MASS_G == mass == pytest.approx(PARAMS.STEEL_DENSITY * LOCKS[name][0] * nut_volume(F.nut)), name
    horn = parts.load(HORN)
    assert horn.SCREW == F.horn == PARAMS.M3_PAN and horn.LENGTH == F.horn_len == 6.0
    assert horn.PURCHASE_SPEC.startswith("M3 x 6 pan head screw (ISO 7045)") and "MG996R" in horn.PURCHASE_NOTE
    assert horn.MASS_G == PARAMS.GRIPPER_HORN_SCREW_MASS_G == pytest.approx(PARAMS.STEEL_DENSITY * pan_volume(F.horn, F.horn_len))
    assert (F.rack_len, F.tab_len, F.cage_len) == (15.0, 12.0, 6.0)
    for screws, nuts, points in ((RACK, RACK_NUTS, layout.rack_screw_points()), (TAB, TAB_NUTS, layout.tab_screw_points()),
                                 (CAGE, CAGE_NUTS, layout.cage_screw_points())):
        assert parts.load(screws).POINTS == parts.load(nuts).POINTS == tuple(points), screws
    r, b = G.rack, G.base
    assert layout.rack_screw_points() == [(hx, (r.post_y[0] + r.post_y[1]) / 2.0) for hx in r.holes_x]
    assert sorted((x, -y) for x, y in layout.tab_screw_points()) == sorted((hx, y) for hx in b.holes_x for y in (b.hole_y, -b.hole_y))
    assert sorted((x, -y) for x, y in layout.cage_screw_points()) == sorted(layout.connector_holes())
    assert layout.cage_nut_turns() == [0.0 if x < layout.x0() else math.radians(30.0) for x, _ in layout.cage_screw_points()]


def test_the_stations():
    """Where each set sits along the axis (the base frame's z) and how far each reaches. The racks': the heads on the bar's
    counterbore's floor - PapaBravo's, 0.2 shallower than the head -, the nuts on the bosses' pocket floors, the tips past
    the nuts and the bosses' ends. The tabs': the heads on the ears, the nuts pulled up to the traps' tops, the tips past
    them and short of the holes' floors, room for the heads and a key under the back plate. The cage's: the heads flush in
    their counterbores in the connector's pulley side, the nuts pulled to their slots' connector side, the tips 0.1 short
    of the nuts' far faces - an 8 would reach into the servo's back. The horn screw: its head flush in the pinion's recess,
    the tip in the spline."""
    r, j, b, c, p, head = G.rack, G.jaw, G.base, G.cage, G.pinion, F.screw.head_h
    assert (Z["rack_head"], Z["jaw_nut"], Z["ear_top"], Z["tab_nut"], Z["plate_far"], Z["cage_nut"], Z["horn_head"]) == pytest.approx(
        (7.2, -3.3, 27.4, 20.25, 60.9, 57.2, 6.65))
    # the racks'
    assert Z["rack_head"] == pytest.approx(Z["rack"] - r.head_z) and head - r.head_z == pytest.approx(0.2)
    assert r.head_r > F.screw.head_dia / 2.0 and r.hole_r > F.screw.d / 2.0
    tip = Z["rack_head"] - F.rack_len
    assert Z["jaw_nut"] == pytest.approx(Z["jaw"] - j.t) and j.nut_af > F.nut.af
    assert (Z["jaw_nut"] - F.nut.h) - tip == pytest.approx(2.1) and (Z["jaw"] - j.riser_top) - tip == pytest.approx(1.5)
    # the tabs'
    tip = Z["ear_top"] - F.tab_len
    assert Z["ear_top"] == pytest.approx(Z["tab_back"] + c.ear_t) and Z["tab_nut"] == b.nut_z[1]
    assert b.nut_z[1] - b.nut_z[0] > F.nut.h and b.nut_y[1] - b.nut_y[0] > F.nut.af
    assert (Z["tab_nut"] - F.nut.h) - tip == pytest.approx(2.45) and tip - b.hole_z == pytest.approx(6.4)
    assert Z["back_in"] - (Z["ear_top"] + head) == pytest.approx(23.0) and c.access_dia > F.screw.head_dia
    # the cage's
    tip = Z["plate_far"] - F.cage_len
    assert Z["plate_far"] == pytest.approx(Z["seat"] + WRIST.connector.plate_t - head - WRIST.connector.cage_head_clear)
    assert WRIST.connector.cage_head_clear == 0.25 and WRIST.connector.cage_head_bore > F.screw.head_dia
    assert Z["cage_nut"] == pytest.approx(Z["back_in"] + (c.back_t + c.nut_h) / 2.0) and c.nut_h > F.nut.h and c.nut_af > F.nut.af
    assert tip - (Z["cage_nut"] - F.nut.h) == pytest.approx(0.1) and tip - Z["back_in"] == pytest.approx(1.5)
    assert Z["servo_back"] - (Z["plate_far"] - (F.cage_len + 2.0)) == pytest.approx(0.3)   # an M3 x 8 into the servo's back
    # the horn screw
    assert F.horn.head_h == p.head_z and F.horn.head_dia / 2.0 < p.head_r and F.horn.d / 2.0 < p.hole_r
    assert Z["horn_head"] == pytest.approx(Z["pinion"] + p.head_z)
    assert Z["horn_head"] + F.horn_len - Z["spline_end"] == pytest.approx(4.65)


@pytest.mark.slow
@pytest.mark.parametrize("name", list(LOCKS))
def test_the_build_matches_its_numbers(name):
    solids, volume, lo, size = LOCKS[name]
    shape = built.part(name)
    assert len(shape.solids()) == solids
    assert R.solid_volume(shape) == pytest.approx(volume, abs=0.01)
    assert R.bbox_min(shape) == pytest.approx(lo, abs=1e-3) and R.bbox_size(shape) == pytest.approx(size, abs=1e-3)
    if name == HORN:
        one = pan_volume(F.horn, F.horn_len)
    else:
        one = shcs_volume(F.screw, SCREW_SPECS[name][0]) if name in SCREW_SPECS else nut_volume(F.nut)
    assert R.solid_volume(shape) == pytest.approx(solids * one, rel=1e-6)


@pytest.mark.slow
def test_in_place_each_sits_on_its_seat(module):
    """Each set bears on its seat - a head on its counterbore's floor, the ears, the connector's plate or the pinion's
    recess, a nut on its pocket's floor, its trap's or its slot's side - and each screw runs through its nuts (the module's
    fits: tests/gripper/test_module.py)."""
    for label, seat in SEATS.items():
        assert closest_points(_leaf(module, label), _leaf(module, seat)).distance < 0.01, (label, seat)
    for screws, nuts in ((f"{RACK}:a", f"{RACK_NUTS}:a"), (f"{RACK}:b", f"{RACK_NUTS}:b"), (TAB, TAB_NUTS), (CAGE, CAGE_NUTS)):
        s, n = _leaf(module, screws), _leaf(module, nuts)
        assert closest_points(s, n).distance < 0.01 and interference(s, n) < 0.01, screws
        for nut in n.solids():   # every nut on a screw's axis
            assert any(math.isclose(nut.center().X, sc.center().X, abs_tol=1e-6)
                       and math.isclose(nut.center().Y, sc.center().Y, abs_tol=1e-6) for sc in s.solids()), screws


@pytest.mark.slow
@pytest.mark.parametrize("name, host", [(f"{RACK_NUTS}:a", "gripper_jaw:a"), (TAB_NUTS, "gripper_base"),
                                        (CAGE_NUTS, "gripper_cage")])
def test_the_pockets_hold_the_nuts_from_turning(module, name, host):
    """Each nut sits in its pocket, trap or slot as its flats are turned - 20 degrees about its own axis runs its corners
    into the part."""
    nuts, part = _leaf(module, name), _leaf(module, host)
    for solid in nuts.solids():
        c = solid.center()
        turned = solid.rotate(Axis((c.X, c.Y, 0.0), (0.0, 0.0, 1.0)), 20.0)
        assert interference(turned, part) > 0.1, (name, c.X, c.Y)
