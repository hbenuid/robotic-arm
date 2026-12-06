"""The forearm roll frame's removable back panel (lib/forearm/params.py BackPanelParams): a printed plate
(forearm_roll_back_panel) standing proud of the frame's rear face over a step across it, over the shaft's bay alone (its
opening the bay's bore; under the step a ledge, then the frame's rear drops straight down), held by 4 magnet pairs
(roll_back_magnets). Both are designed here with no
reference (lib/reference.py NO_REFERENCE) - THIS file locks their numbers (pieces, volume, bounding box, measured on the
build and written in) and what they are: the panel's outer face proud out past the rear line, one plane, its sides the
frame's side faces carried on, its top end and top corners the tower's facets, its outer outline chamfered; the plate
t thick over the room behind it, closed by the skirt, the magnets in posts on the step's floor; run_gap off the turning
shaft, no locating rim; its grill's slots open onto the bay, grill_inset inside its bore and grill_clear off the cables'
keyhole, which runs from the roll axis down out through its bottom edge; the frame's step, ledge and pockets; each magnet pressed to its pocket's bottom, the pair facing across the step's floor - and all
of it clear of the rest of the drive. The elbow motor and its board against the whole module over the elbow's range:
tests/forearm/test_roll_drive.py."""
import math

import pytest
from build123d import GeomType
from cad.build123d import closest_points

import parts
from assemblies import forearm_roll_drive as M
from lib import params as PARAMS
from lib import reference as R
from lib.forearm import DEFAULT, motor_pocket, stack_positions
from lib.forearm.roll import (
    back_face,
    back_grill,
    back_grill_field,
    back_keyhole,
    back_magnet,
    back_magnet_depths,
    back_opening_s,
    back_point,
    rear_drop,
    rear_line,
)
from lib.geom import cylinder
from lib.style import EDGE_CHAMFER
from tests import built
from tests.helpers import interference, is_inside

D, S = DEFAULT.drive, stack_positions(DEFAULT)
B = D.back
PLATE = B.t / 2.0 - B.proud      # the plate's middle, in from the rear face (out past it: negative)
CHAMFER = min(B.proud, EDGE_CHAMFER)
PANEL, MAGNETS, FRAME = "forearm_roll_back_panel", "roll_back_magnets", "forearm_roll_block"
# name -> (solids, volume mm^3, bbox min, bbox size): the build's own numbers
LOCKS = {
    PANEL: (1, 7267.467, (-29.9, -29.911262, -25.285291), (59.8, 59.811262, 32.029481)),
    MAGNETS: (8, 113.097, (-28.3, -21.444642, -18.50489), (56.6, 34.981463, 19.177939)),
}


@pytest.fixture(scope="module")
def module():
    return built.model(M.forearm_roll_drive)


def _leaf(module, label):
    return next(c for c in module.children if c.label == label)


def _out(point) -> float:
    """How far a module point stands out past the rear line (negative: inside it)."""
    (nu, nv), dist = rear_line(DEFAULT)
    return nu * (point.Y - S["y_elbow"]) + nv * point.Z - dist


def _at(x: float, y: float, out: float) -> tuple[float, float, float]:
    """The module point at module (x, y), `out` past the rear line (negative: in from it)."""
    (nu, nv), dist = rear_line(DEFAULT)
    return (x, y, (dist + out - nu * (y - S["y_elbow"])) / nv)


def test_they_are_designed_here_with_no_reference_on_the_stator():
    assert parts.GROUPS[PANEL] == parts.GROUPS[MAGNETS] == "joints"
    assert not parts.bought(PANEL) and parts.bought(MAGNETS)
    assert R.NO_REFERENCE[PANEL] == "lib/forearm/roll.py:build_back_panel(DEFAULT)"
    assert R.NO_REFERENCE[MAGNETS] == f"parts/joints/{MAGNETS}.py:_envelope()"
    assert parts.load(PANEL).REFERENCE is None and PANEL not in parts.unplaced() and MAGNETS not in parts.unplaced()
    assert PANEL in M.BODIES["stator"] and MAGNETS in M.BODIES["stator"]   # they stay with the frame: elbow_link
    rows = {part: (role, pos) for part, role, pos in M.OCCURRENCES if part in (PANEL, MAGNETS)}
    assert rows == {PANEL: (None, (0.0, 0.0, 0.0)), MAGNETS: (None, (0.0, 0.0, 0.0))}   # built at their stations


def test_the_magnets():
    """A pair at each point, the disc's datasheet size, the mass the modelled NdFeB; each disc in a pocket 0.2 wider and
    0.1 deeper than it, the panel's pocket where it was with the panel flush - its floor 0.4 in from the rear face, the
    post's foot on the step's floor."""
    mod = parts.load(MAGNETS)
    assert mod.PURCHASE_QTY == 2 * len(B.magnet_points) == LOCKS[MAGNETS][0] == 8
    assert (B.magnet_dia, B.magnet_t) == (3.0, 2.0) and mod.PURCHASE_SPEC == "3 x 2 mm N52 NdFeB disc magnet"
    assert mod.MASS_G == PARAMS.ROLL_BACK_MAGNETS_MASS_G == pytest.approx(PARAMS.NDFEB_DENSITY * 8 * math.pi * 1.5**2 * 2.0)
    assert B.pocket_dia - B.magnet_dia == pytest.approx(0.2) and B.pocket_depth - B.magnet_t == pytest.approx(0.1)
    assert B.t - B.pocket_depth == pytest.approx(0.4)
    frame_depth, panel_depth = back_magnet_depths(DEFAULT)
    assert frame_depth + B.magnet_t == pytest.approx(B.t + B.pocket_depth) and panel_depth == pytest.approx(B.t - B.pocket_depth)
    assert frame_depth - (panel_depth + B.magnet_t) == pytest.approx(0.2)   # the pair's faces across the step's floor


def test_the_rear_face_frame():
    """back_face: the roll axis' point on the rear line, n its normal, t along it; back_point walks the face."""
    z0, (nu, nv), (tu, tv) = back_face(DEFAULT)
    (lu, lv), dist = rear_line(DEFAULT)
    assert (nu, nv) == (lu, lv) and math.isclose(nu * tu + nv * tv, 0.0, abs_tol=1e-12) and tu > 0.0
    for x, s in ((0.0, 0.0), (20.0, -40.0), (-10.0, 25.0)):
        x0, y0, zz = back_point(x, s, 0.0, DEFAULT)
        assert x0 == x and math.isclose(nu * (y0 - S["y_elbow"]) + nv * zz, dist, abs_tol=1e-9)
        assert math.isclose(nu * (back_point(x, s, 2.0, DEFAULT)[1] - S["y_elbow"]) + nv * back_point(x, s, 2.0, DEFAULT)[2], dist - 2.0, abs_tol=1e-9)
    assert back_point(0.0, 0.0, 0.0, DEFAULT)[1] == 0.0 and math.isclose(back_point(0.0, 0.0, 0.0, DEFAULT)[2], z0)


@pytest.mark.slow
@pytest.mark.parametrize("name", [PANEL, MAGNETS])
def test_the_build_matches_its_numbers(name):
    solids, volume, lo, size = LOCKS[name]
    shape = built.part(name)
    assert len(shape.solids()) == solids
    assert R.solid_volume(shape) == pytest.approx(volume, abs=0.01)
    assert R.bbox_min(shape) == pytest.approx(lo, abs=1e-3) and R.bbox_size(shape) == pytest.approx(size, abs=1e-3)
    if name == MAGNETS:
        assert R.solid_volume(shape) == pytest.approx(solids * math.pi * (B.magnet_dia / 2.0) ** 2 * B.magnet_t, rel=1e-6)


@pytest.mark.slow
def test_the_frames_step_ledge_and_pockets():
    """The step across the rear face (t deep, its bottom edge at `bottom`, just under the bay's bore - which meets the
    face down to back_opening_s -); under it the face whole for `ledge`, then nothing: the frame's rear drops straight down
    (roll.py rear_drop), 20 or more over the motor's pocket; the opening the bay's bore alone, the frame solid beside it;
    the magnets' pockets in the step's floor, 1.5 or more of wall to the bay's bore, the side faces and the tower's
    octagon (the upper pair beside the bore, as high as its facets leave room; the lower pair beside its lower half)."""
    block = built.part(FRAME)
    assert -back_opening_s(DEFAULT) - B.bottom >= 3.0                                  # the skirt and its margin under the bore
    for x, s in ((24.0, -25.0), (25.0, 10.0), (-10.0, 30.0)):
        assert not is_inside(block, *back_point(x, s, B.t - 0.2, DEFAULT)) and is_inside(block, *back_point(x, s, B.t + 0.2, DEFAULT)), (x, s)
    assert is_inside(block, *back_point(0.0, B.bottom - B.ledge + 0.5, 0.5, DEFAULT))
    y_v, z_v = rear_drop(DEFAULT)                                     # the ledge's foot, the vertical face down from it
    assert (y_v, z_v) == pytest.approx(back_point(0.0, B.bottom - B.ledge, 0.0, DEFAULT)[1:])
    assert is_inside(block, 0.0, y_v - 5.0, z_v + 0.5) and not is_inside(block, 0.0, y_v - 5.0, z_v - 0.5)
    assert not is_inside(block, *back_point(0.0, -20.0, B.t + 1.0, DEFAULT))                  # the bore ...
    assert is_inside(block, *back_point(D.bay_r + 0.5, -20.0, B.t + 1.0, DEFAULT))   # ... the side wall beside it
    _y0, y1, _z0, _z1 = motor_pocket(DEFAULT)
    assert rear_drop(DEFAULT)[0] - y1 >= 20.0
    for x, s in B.magnet_points:
        assert not is_inside(block, *back_point(x, s, B.t + B.pocket_depth - 0.1, DEFAULT)) and is_inside(block, *back_point(x, s, B.t + B.pocket_depth + 0.1, DEFAULT))
        assert D.block_x[1] - (abs(x) + B.pocket_dia / 2.0) >= 1.5
        for depth in (B.t, B.t + B.pocket_depth):
            for k in range(36):
                a = 2.0 * math.pi * k / 36
                _x, y, z = back_point(x + B.pocket_dia / 2.0 * math.cos(a), s + B.pocket_dia / 2.0 * math.sin(a), depth, DEFAULT)
                if z < S["z_bearing_1"]:
                    assert math.hypot(_x, y) - D.bay_r >= 1.5, (x, s)
                assert (D.tower_y * math.sqrt(2.0) - (abs(_x) + y)) / math.sqrt(2.0) >= 1.5, (x, s)   # the octagon's diagonal flat


@pytest.mark.slow
def test_the_panel_stands_proud_and_clear_of_the_shaft(module):
    """Its outer face proud out past the rear line, nothing of it further, one plane (it prints flat, outer face down);
    nothing of it deeper than the step's floor - no locating rim; on the step's floor (contact, no overlap with the
    frame); run_gap or more off the shaft's rear face at any roll (a disc collar_od across round the roll axis from the
    shaft's rear face: the flange's sweep) - with no relief: the plate lifted clear; as wide as the frame less side_clear,
    its top and top corners side_clear inside the tower's octagon - the raised part too, on the same planes."""
    panel, frame, shaft = _leaf(module, PANEL), _leaf(module, FRAME), _leaf(module, "forearm_roll_shaft")
    outs = [_out(v) for v in panel.vertices()]
    assert max(outs) == pytest.approx(B.proud, abs=1e-6) and min(outs) == pytest.approx(-B.t, abs=1e-6)
    _z0, (nu, nv), _t = back_face(DEFAULT)
    outer = [f for f in panel.faces() if f.geom_type == GeomType.PLANE and abs(f.normal_at().Y - nu) < 1e-6
             and abs(f.normal_at().Z - nv) < 1e-6 and max(abs(_out(v) - B.proud) for v in f.vertices()) < 1e-6]
    assert len(outer) == 1
    assert interference(panel, frame) == pytest.approx(0.0, abs=1e-6) and closest_points(panel, frame).distance < 1e-6
    sweep = cylinder(D.collar_od / 2.0, S["z_shoulder_1"] - S["z_shaft_end"], z0=S["z_shaft_end"])
    assert closest_points(panel, sweep).distance >= D.run_gap
    assert closest_points(panel, shaft).distance >= D.run_gap
    half, top = D.block_x[1] - B.side_clear, D.tower_y - B.side_clear
    assert panel.bounding_box().min.X == pytest.approx(-half) and panel.bounding_box().max.Y == pytest.approx(top)
    assert max(abs(v.X) + v.Y for v in panel.vertices()) == pytest.approx(top * math.sqrt(2.0), abs=1e-6)
    straight = B.proud - CHAMFER                                  # out to here the raised part's sides and top run on straight
    for out in (0.5 * straight, straight - 0.05):
        assert is_inside(panel, *_at(half - 0.1, 0.0, out)) and not is_inside(panel, *_at(half + 0.1, 0.0, out)), out
        assert is_inside(panel, *_at(0.0, top - 0.1, out)) and not is_inside(panel, *_at(0.0, top + 0.1, out)), out
        assert is_inside(panel, *_at(20.0, top * math.sqrt(2.0) - 20.0 - 0.15, out))      # the top corner's facet
        assert not is_inside(panel, *_at(20.0, top * math.sqrt(2.0) - 20.0 + 0.15, out))


@pytest.mark.slow
def test_the_plate_its_chamfer_the_skirt_and_the_room(module):
    """Probed across a side (s -5, clear of the grill and the magnets) and at the top: the plate t thick from proud
    out, its outer outline chamfered CHAMFER at 45 deg; behind it the room proud deep, closed by the skirt skirt_w wide in
    the face's plane - the plane of the print's layers: 4 perimeters - off the side faces and, at the top, off the tower's
    facets where they come nearest (at the room's top or its floor: they lean); each magnet's post skirt_w round its
    pocket, the pocket open."""
    panel = _leaf(module, PANEL)
    half, top = D.block_x[1] - B.side_clear, D.tower_y - B.side_clear
    for h in (B.proud - CHAMFER + 0.05, B.proud - 0.05):          # the chamfer, inset h - (proud - CHAMFER)
        inset = h - (B.proud - CHAMFER)
        assert is_inside(panel, *back_point(half - inset - 0.1, -5.0, -h, DEFAULT)), h
        assert not is_inside(panel, *back_point(half - inset + 0.1, -5.0, -h, DEFAULT)), h
    x = half - B.skirt_w - 1.0                                    # under the outer face, inside the room's footprint
    for depth in (-B.proud + 0.1, B.t - B.proud - 0.1):
        assert is_inside(panel, *back_point(x, -5.0, depth, DEFAULT)), depth                    # the plate
    for depth in (B.t - B.proud + 0.1, B.t / 2.0, B.t - 0.1):
        assert not is_inside(panel, *back_point(x, -5.0, depth, DEFAULT)), depth                # the room
    for depth in (B.t - B.proud + 0.1, B.t - 0.1):                # the skirt along the side, skirt_w thick
        assert is_inside(panel, *back_point(half - B.skirt_w + 0.1, -5.0, depth, DEFAULT)), depth
        assert not is_inside(panel, *back_point(half - B.skirt_w - 0.1, -5.0, depth, DEFAULT)), depth
    _z0, (nu, _nv), (tu, _tv) = back_face(DEFAULT)
    s_top = [(top + nu * d) / tu for d in (B.t - B.proud, B.t)]  # the top end along the face at the room's top and floor
    edge = min(s_top) - B.skirt_w
    depth = B.t - B.proud + 0.1                                   # just inside the room's top
    assert is_inside(panel, *back_point(0.0, edge + 0.1, depth, DEFAULT)) and not is_inside(panel, *back_point(0.0, edge - 0.1, depth, DEFAULT))
    for px, ps in B.magnet_points:
        assert not is_inside(panel, *back_point(px, ps, B.t - 0.3, DEFAULT)), (px, ps)          # the pocket
        r = B.pocket_dia / 2.0 + B.skirt_w - 0.2
        assert is_inside(panel, *back_point(px - math.copysign(r, px), ps, B.t - 0.3, DEFAULT)), (px, ps)   # its post


@pytest.mark.slow
def test_the_grill(module):
    """The grill (lib/style.py GRILL_SLOT / GRILL_PITCH): one hole in the panel's outer face per slot, grill_w wide on the
    roll axis' line and every grill_pitch beside it (probed just over the keyhole's round end and its clearance, where
    the field is still as wide as over the axis), ribs between them; the field grill_inset inside the bay's bore, the
    slots grill_clear short of the cables' keyhole, the magnets' pockets further; every slot opens through the room onto
    the bay (nothing of the frame behind it)."""
    panel, frame = _leaf(module, PANEL), _leaf(module, FRAME)
    field = back_grill_field(DEFAULT).bounding_box()
    half = D.bay_r - B.grill_inset
    assert (field.min.X, field.max.X, field.min.Y) == pytest.approx((-half, half, -(back_opening_s(DEFAULT) - B.grill_inset)))
    n = int((half - B.grill_w / 2.0) // B.grill_pitch)
    outer = [f for f in panel.faces() if all(abs(_out(v) - B.proud) < 1e-6 for v in f.vertices())]
    assert len(outer) == 1 and len(outer[0].inner_wires()) == 2 * n + 1 == 11   # the keyhole runs out through the edge
    s = B.cable_w / 2.0 + B.grill_clear + 1.0
    for k in range(-n, n + 1):
        x = k * B.grill_pitch
        assert not is_inside(panel, *back_point(x, s, PLATE, DEFAULT)), k
        assert not is_inside(panel, *back_point(x + B.grill_w / 2.0 - 0.05, s, PLATE, DEFAULT)), k
        assert is_inside(panel, *back_point(x + B.grill_w / 2.0 + 0.05, s, PLATE, DEFAULT)), k
    grill = back_grill(DEFAULT)
    assert closest_points(grill, back_keyhole(DEFAULT)).distance == pytest.approx(B.grill_clear, abs=1e-3)
    for x, s in B.magnet_points:
        assert closest_points(grill, back_magnet(x, s, back_magnet_depths(DEFAULT)[1], DEFAULT)).distance >= 4.0, (x, s)
    assert interference(grill, frame) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.slow
def test_the_cable_keyhole(module):
    """The cables' keyhole: cable_w wide - the three middle grill slots and their ribs, so the ribs beside it are the
    grill's own -, its round end centred on the roll axis' point, open from there down out through the panel's bottom
    edge, through the plate and the skirt; the panel whole just beside it and over its round end; the magnets' pockets
    well clear."""
    panel = _leaf(module, PANEL)
    assert B.cable_w == pytest.approx(2 * B.grill_pitch + B.grill_w)
    r = B.cable_w / 2.0
    for s in (r - 0.3, 0.0, -10.0, -25.0, B.bottom + B.gap + 0.3):
        for depth in (PLATE, B.t - 0.3):                         # through the plate and the skirt
            assert not is_inside(panel, *back_point(0.0, s, depth, DEFAULT)), (s, depth)
            assert not is_inside(panel, *back_point(r - 0.3, min(s, 0.0), depth, DEFAULT)), (s, depth)
    for s in (-5.0, -15.0):                                       # the ribs beside it (to the next slots at r + grill_pitch - ...)
        assert is_inside(panel, *back_point(r + 0.3, s, PLATE, DEFAULT)) and is_inside(panel, *back_point(-r - 0.3, s, PLATE, DEFAULT)), s
    assert is_inside(panel, *back_point(0.0, r + 0.3, PLATE, DEFAULT))                    # over the round end
    keyhole = back_keyhole(DEFAULT)
    for x, s in B.magnet_points:
        assert closest_points(keyhole, back_magnet(x, s, back_magnet_depths(DEFAULT)[1], DEFAULT)).distance >= 4.0, (x, s)


@pytest.mark.slow
def test_the_magnets_sit_in_their_pockets_clear_of_the_drive(module):
    """Each disc on its pocket's bottom (touching its own part: the frame's in the step's floor, the panel's in its
    inner face), the pair 0.2 apart across the step's floor; no interference with anything in the drive."""
    magnets, panel, frame = _leaf(module, MAGNETS), _leaf(module, PANEL), _leaf(module, FRAME)
    frame_depth, panel_depth = back_magnet_depths(DEFAULT)
    for solid in magnets.solids():
        c = solid.center()
        depth = -_out(c) - B.magnet_t / 2.0          # its outer face's depth in from the rear line
        own = frame if depth > B.t else panel
        assert depth == pytest.approx(frame_depth if own is frame else panel_depth, abs=1e-6)
        assert closest_points(solid, own).distance < 1e-6
    for other in module.children:
        if other is not magnets:
            assert interference(magnets, other) == pytest.approx(0.0, abs=1e-6), other.label


@pytest.mark.slow
def test_the_panel_clears_the_rest_of_the_drive(module):
    panel = _leaf(module, PANEL)
    for other in module.children:
        if other is not panel:
            assert interference(panel, other) == pytest.approx(0.0, abs=1e-6), other.label
