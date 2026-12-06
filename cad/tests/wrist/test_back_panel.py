"""The wrist frame's removable back panel (lib/wrist/params.py WristBackPanelParams): a printed plate (wrist_back_panel)
standing proud of wrist_link's slanted rear over a step over the tower and the shaft's bay bored through the rear, held
by 4 magnet pairs (wrist_back_magnets) - the forearm roll frame's (tests/forearm/test_roll_back_panel.py) one joint
further out. Both are designed here with no reference (lib/reference.py NO_REFERENCE) - THIS file locks their numbers
(pieces, volume, bounding box, measured on the build and written in) and what they are: the panel's outer face proud
out past the rear plane, one plane (it prints flat), its outline chamfered as tall as it stands; the plate t thick over
the room behind it, closed by the skirt, the magnets in posts on the step's floor; on the step's floor, run_gap off the
turning shaft, no locating rim; its openings open (the cables' keyhole from R' out through its edge, any MKS board plug
room under it), its grill's slots open onto the bay, grill_inset inside the bay's bore and grill_clear off the keyhole; the frame's
step and pockets; each magnet pressed to its pocket's bottom, the pair facing across the step's floor - and all of it
clear of the rest of the drive."""
import math

import pytest
from build123d import Box, GeomType, Pos, Vector
from cad.build123d import closest_points

import parts
from assemblies import wrist_roll_drive as M
from lib import params as PARAMS
from lib import reference as R
from lib.datum import to_location
from lib.geom import cylinder
from lib.style import EDGE_CHAMFER
from lib.wrist import DEFAULT
from lib.wrist.layout import (
    board_plug_rooms,
    board_window,
    far_face_x,
    module_frame_in_host,
    rear_line,
    rear_plane,
    stack_positions,
    toward_motor,
)
from lib.wrist.roll import (
    _on_rear,
    back_grill,
    back_grill_field,
    back_magnet,
    back_magnet_depths,
    back_point,
    cable_keyhole,
)
from tests import built
from tests.helpers import interference, is_inside

D, S = DEFAULT.roll, stack_positions(DEFAULT)
B = D.back
PLATE = B.t / 2.0 - B.proud      # the plate's middle, in from the rear plane (out past it: negative)
PANEL, MAGNETS = "wrist_back_panel", "wrist_back_magnets"
# name -> (solids, volume mm^3, bbox min, bbox size): the build's own numbers
LOCKS = {
    PANEL: (1, 5444.516, (-27.0, -30.0, -21.204624), (54.0, 53.932894, 9.110901)),
    MAGNETS: (8, 113.097, (-23.03, -18.99795, -17.781645), (46.06, 39.819558, 6.991984)),
}


@pytest.fixture(scope="module")
def module():
    return built.model(M.wrist_roll_drive)


@pytest.fixture(scope="module")
def frame():
    """wrist_link (the drive's frame) in the module frame."""
    return built.part("wrist_link").moved(to_location(module_frame_in_host(DEFAULT)).inverse())


def _leaf(module, label):
    return next(c for c in module.children if c.label == label)


def _out(point) -> float:
    """How far a module point stands out past the rear plane (negative: inside it)."""
    (px, py, pz), (nx, ny, nz) = rear_plane(DEFAULT)
    return nx * (point.X - px) + ny * (point.Y - py) + nz * (point.Z - pz)


def test_they_are_designed_here_with_no_reference_on_the_stator():
    assert parts.GROUPS[PANEL] == parts.GROUPS[MAGNETS] == "wrist"
    assert not parts.bought(PANEL) and parts.bought(MAGNETS) and parts.load(PANEL).ACCENT
    assert R.NO_REFERENCE[PANEL] == "lib/wrist/roll.py:build_back_panel(DEFAULT)"
    assert R.NO_REFERENCE[MAGNETS] == f"parts/wrist/{MAGNETS}.py:_envelope()"
    assert parts.load(PANEL).REFERENCE is None and PANEL not in parts.unplaced() and MAGNETS not in parts.unplaced()
    assert PANEL in M.BODIES["stator"] and MAGNETS in M.BODIES["stator"]   # they stay with the frame: wrist_pitch_link
    rows = {part: (role, pos) for part, role, pos in M.OCCURRENCES if part in (PANEL, MAGNETS)}
    assert rows == {PANEL: (None, (0.0, 0.0, 0.0)), MAGNETS: (None, (0.0, 0.0, 0.0))}   # built at their stations


def test_the_magnets():
    """A pair at each point, the points mirrored about R' as the frame is (its far face the coupler face's mirror); the
    disc's datasheet size, the mass the modelled NdFeB; each disc in a pocket 0.2 wider and 0.1 deeper than it, the
    panel's pocket where it was with the panel flush - its floor 0.4 in from the rear plane, the post's foot on the
    step's floor."""
    mod = parts.load(MAGNETS)
    assert mod.PURCHASE_QTY == 2 * len(B.magnet_points) == LOCKS[MAGNETS][0] == 8
    assert sorted(B.magnet_points) == sorted((-x, y) for x, y in B.magnet_points)
    assert (B.magnet_dia, B.magnet_t) == (3.0, 2.0) and mod.PURCHASE_SPEC == "3 x 2 mm N52 NdFeB disc magnet"
    assert mod.MASS_G == PARAMS.WRIST_BACK_MAGNETS_MASS_G == pytest.approx(PARAMS.NDFEB_DENSITY * 8 * math.pi * 1.5**2 * 2.0)
    assert B.pocket_dia - B.magnet_dia == pytest.approx(0.2) and B.pocket_depth - B.magnet_t == pytest.approx(0.1)
    assert B.t - B.pocket_depth == pytest.approx(0.4)
    frame_depth, panel_depth = back_magnet_depths(DEFAULT)
    assert frame_depth + B.magnet_t == pytest.approx(B.t + B.pocket_depth) and panel_depth == pytest.approx(B.t - B.pocket_depth)
    assert frame_depth - (panel_depth + B.magnet_t) == pytest.approx(0.2)   # the pair's faces across the step's floor


def test_the_rear_plane():
    """rear_plane: the rear line's plane (it holds the module's X), its normal outward (behind the frame); back_point
    walks it and steps in along the normal."""
    (ya, za), (yb, zb) = rear_line(DEFAULT)
    (px, py, pz), (nx, ny, nz) = rear_plane(DEFAULT)
    assert (px, py, pz) == (0.0, ya, za) and nx == 0.0 and nz < 0.0 and math.isclose(math.hypot(ny, nz), 1.0)
    assert math.isclose(ny * (yb - ya) + nz * (zb - za), 0.0, abs_tol=1e-9)
    for x, y in ((0.0, 0.0), (20.0, -25.0), (-10.0, 15.0)):
        x0, y0, z0 = back_point(x, y, 0.0, DEFAULT)
        assert x0 == x and y0 == y and math.isclose(ny * (y0 - ya) + nz * (z0 - za), 0.0, abs_tol=1e-9)
        _x1, y1, z1 = back_point(x, y, 2.0, DEFAULT)
        assert math.isclose(ny * (y1 - ya) + nz * (z1 - za), -2.0, abs_tol=1e-9)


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
def test_the_panels_pockets_keep_two_beads_off_its_edges(module):
    """Each magnet pocket in the panel's inner face 0.8 (two beads of a 0.4 nozzle: the printability check's minimum) or
    more off every face of the panel round it - its own wall and the faces parallel to the rear plane (its floor's skin,
    the face it opens on) left out. The check itself misses these: the panel is slanted, its edges meet the pockets at
    an angle."""
    panel = _leaf(module, PANEL)
    n = Vector(*rear_plane(DEFAULT)[1]).normalized()
    sides = [f for f in panel.faces() if not (f.geom_type == GeomType.PLANE and abs(abs(f.normal_at().dot(n)) - 1.0) < 1e-6)]
    for x, y in B.magnet_points:
        pocket = _on_rear(x, y, B.pocket_dia / 2.0, B.t - B.pocket_depth, B.pocket_depth, DEFAULT)
        walls = [d for f in sides if (d := closest_points(pocket, f).distance) > 1e-6
                 or not (f.geom_type == GeomType.CYLINDER and abs(f.radius - B.pocket_dia / 2.0) < 1e-3)]
        assert min(walls) >= 0.8 - 1e-3, (x, y, min(walls))


@pytest.mark.slow
def test_the_frames_step_and_pockets(frame):
    """The step over the tower: t deep, the frame solid past it (at the tower's far side and beside the bay, on both
    sides of R'); not where the plate runs on behind the frame (the step stops at its free face); the bay bored on through
    it; the magnets' pockets in the step's floor, 3 or more of wall to the bay's bore and to the plate's coupler face."""
    for x, y in ((0.0, -27.0), (26.0, 0.0), (-24.5, 0.0), (15.0, -20.0)):
        assert not is_inside(frame, *back_point(x, y, B.t - 0.2, DEFAULT)) and is_inside(frame, *back_point(x, y, B.t + 0.2, DEFAULT)), (x, y)
    assert not is_inside(frame, *back_point(0.0, 0.0, B.t + 0.5, DEFAULT))                     # the bay, on through the step
    s = toward_motor(DEFAULT)
    assert is_inside(frame, *back_point(S["x_free"] - 1.0, s * 15.0, 1.0, DEFAULT))           # the plate: no step in it
    for x, y in B.magnet_points:
        assert not is_inside(frame, *back_point(x, y, B.t + B.pocket_depth - 0.1, DEFAULT)) and is_inside(frame, *back_point(x, y, B.t + B.pocket_depth + 0.1, DEFAULT))
        assert x - B.pocket_dia / 2.0 - S["x_coupler"] >= 3.0
        for depth in (B.t, B.t + B.pocket_depth):
            for k in range(36):
                a = 2.0 * math.pi * k / 36
                px, py, pz = back_point(x + B.pocket_dia / 2.0 * math.cos(a), y + B.pocket_dia / 2.0 * math.sin(a), depth, DEFAULT)
                if pz < S["z_bearing_1"]:
                    assert math.hypot(px, py) - D.bay_r >= 3.0, (x, y)


@pytest.mark.slow
def test_the_panel_stands_proud_flat_and_clear_of_the_shaft(module, frame):
    """Its outer face proud out past the rear plane, nothing of it further, one plane (it prints flat, outer face down);
    nothing of it deeper than the step's floor - no locating rim; on the step's floor (contact, no overlap with the
    frame); run_gap or more off the shaft and its flange's sweep at any roll; its edge gap short of the board's window,
    side_clear off the plate."""
    panel, shaft = _leaf(module, PANEL), _leaf(module, "wrist_roll_shaft")
    outs = [_out(v) for v in panel.vertices()]
    assert max(outs) == pytest.approx(B.proud, abs=1e-6) and min(outs) == pytest.approx(-B.t, abs=1e-6)
    (_p, (_nx, ny, nz)) = rear_plane(DEFAULT)
    flats = [f for f in panel.faces() if f.geom_type == GeomType.PLANE and abs(f.normal_at().Y - ny) < 1e-6 and abs(f.normal_at().Z - nz) < 1e-6]
    outer = [f for f in flats if max(abs(_out(v) - B.proud) for v in f.vertices()) < 1e-6]
    assert len(outer) == 1                                                                             # one outer face, flat
    assert interference(panel, frame) == pytest.approx(0.0, abs=1e-6) and closest_points(panel, frame).distance < 1e-6
    sweep = cylinder(D.collar_od / 2.0, S["z_bearing_1"] - S["z_shaft_end"], z0=S["z_shaft_end"])   # the shaft behind bearing 1, turning
    assert closest_points(panel, sweep).distance >= D.run_gap and closest_points(panel, shaft).distance >= D.run_gap
    s = toward_motor(DEFAULT)
    w0, w1, _, _ = board_window(DEFAULT)
    bb = panel.bounding_box()
    assert (bb.max.Y if s > 0 else -bb.min.Y) == pytest.approx(s * (w0 if s > 0 else w1) - B.gap, abs=1e-6)


@pytest.mark.slow
def test_the_plate_its_chamfer_the_skirt_and_the_room(module):
    """Probed across the far face's side on R' (y 0, clear of the grill, the notches and the magnets): the plate t thick
    from proud out; its outline the frame's carried on - the far face's outline chamfer (EDGE_CHAMFER) on the rear plane
    - and chamfered at 45 deg as tall as it stands, so the frame's chamfer runs on out in one face; behind it the room
    proud deep, closed by the skirt - skirt_w thick where the chamfer leans in over the room's top, thicker below; each
    magnet's post skirt_w round its pocket, the pocket open."""
    panel = _leaf(module, PANEL)
    xf = far_face_x(DEFAULT)
    edge = xf - EDGE_CHAMFER                                    # the outline on the rear plane at the far face
    for h in (0.05, B.proud / 2.0, B.proud - 0.05):             # out past the rear plane: the chamfer, inset h
        assert is_inside(panel, *back_point(edge - h - 0.1, 0.0, -h, DEFAULT)), h
        assert not is_inside(panel, *back_point(edge - h + 0.1, 0.0, -h, DEFAULT)), h
    x = edge - B.proud - 0.5                                    # under the outer face, inside the room's footprint
    for depth in (-B.proud + 0.1, B.t - B.proud - 0.1):
        assert is_inside(panel, *back_point(x, 0.0, depth, DEFAULT)), depth                       # the plate
    for depth in (B.t - B.proud + 0.1, B.t / 2.0, B.t - 0.1):
        assert not is_inside(panel, *back_point(x, 0.0, depth, DEFAULT)), depth                   # the room
    top = B.t - B.proud + 0.1                                   # just inside the room's top: the skirt at its thinnest
    room_edge = edge - B.skirt_w - max(0.0, B.proud - B.t)
    assert is_inside(panel, *back_point(room_edge + 0.1, 0.0, top, DEFAULT))
    assert not is_inside(panel, *back_point(room_edge - 0.1, 0.0, top, DEFAULT))
    outside_at_top = edge - (B.proud - B.t)                     # the chamfer's face there
    assert outside_at_top - room_edge == pytest.approx(B.skirt_w)
    for px, py in B.magnet_points:
        assert not is_inside(panel, *back_point(px, py, B.t - 0.3, DEFAULT)), (px, py)            # the pocket
        r = B.pocket_dia / 2.0 + B.skirt_w - 0.2
        assert is_inside(panel, *back_point(px, py + math.copysign(r, -py), B.t - 0.3, DEFAULT)), (px, py)   # its post


@pytest.mark.slow
def test_the_panels_notches(module):
    """The cables' keyhole - notch_w wide (the rotor's bore, and the three middle grill slots with their ribs, so the ribs
    beside it are the grill's own), its round end centred on R', open from there out through the panel's edge toward the
    motor, through the plate and the skirt; the panel whole just beside it and under its round end - and the MKS board's
    plug rooms: nothing of the panel in any."""
    panel = _leaf(module, PANEL)
    s, r = toward_motor(DEFAULT), B.notch_w / 2.0
    assert B.notch_w == pytest.approx(D.bore) and B.notch_w == pytest.approx(2 * B.grill_pitch + B.grill_w)
    for y in (-(r - 0.3), 0.0, D.bay_r - 1.0, D.bay_r, D.bay_r + 1.0):
        for depth in (PLATE, B.t - 0.3):                         # through the plate and the skirt
            assert not is_inside(panel, *back_point(0.0, s * y, depth, DEFAULT)), (y, depth)
            assert not is_inside(panel, *back_point(r - 0.3, s * max(y, 0.0), depth, DEFAULT)), (y, depth)
    for y in (5.0, D.bay_r - 1.0):                                # the ribs beside it, then the plate past the grill
        assert is_inside(panel, *back_point(r + 0.3, s * y, PLATE, DEFAULT)) and is_inside(panel, *back_point(-r - 0.3, s * y, PLATE, DEFAULT)), y
    assert is_inside(panel, *back_point(0.0, -s * (r + 0.3), PLATE, DEFAULT))             # under the round end
    for name, (x0, x1, y0, y1, z0, z1) in board_plug_rooms(DEFAULT).items():
        room = Pos((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0) * Box(x1 - x0, y1 - y0, z1 - z0)
        assert interference(panel, room) < 1e-6, name


@pytest.mark.slow
def test_the_grill(module, frame):
    """The grill (lib/style.py GRILL_SLOT / GRILL_PITCH): one hole in the panel's outer face per slot, grill_w wide on R'
    and every grill_pitch beside it (probed just past the keyhole's round end and its clearance), ribs between them; the
    field's corners grill_inset inside the bay's bore (cut along R'), its edge toward the motor grill_edge from R', the
    slots grill_clear short of the cables' keyhole, the magnets' pockets further; every slot opens through the room onto
    the bay (nothing of the frame just behind the panel)."""
    panel = _leaf(module, PANEL)
    flats, edge = back_grill_field(DEFAULT)
    assert edge == pytest.approx(toward_motor(DEFAULT) * B.grill_edge)
    n = int((flats - B.grill_w / 2.0) // B.grill_pitch)
    outer = [f for f in panel.faces() if all(abs(_out(v) - B.proud) < 1e-6 for v in f.vertices())]
    assert len(outer) == 1 and len(outer[0].inner_wires()) == 2 * n + 1 == 9   # the keyhole runs out through the edge
    y = -toward_motor(DEFAULT) * (B.notch_w / 2.0 + B.grill_clear + 1.0)
    for k in range(-n, n + 1):
        x = k * B.grill_pitch
        assert not is_inside(panel, *back_point(x, y, PLATE, DEFAULT)), k
        assert not is_inside(frame, *back_point(x, y, B.t + 0.5, DEFAULT)), k
        assert not is_inside(panel, *back_point(x + B.grill_w / 2.0 - 0.05, y, PLATE, DEFAULT)), k
        assert is_inside(panel, *back_point(x + B.grill_w / 2.0 + 0.05, y, PLATE, DEFAULT)), k
    grill = back_grill(DEFAULT)                     # a prism along R' through everything
    radii = [math.hypot(v.X, v.Y) for v in grill.vertices()]
    assert max(radii) <= D.bay_r - B.grill_inset + 1e-6 and flats == pytest.approx((D.bay_r - B.grill_inset) * math.cos(math.pi / 8.0))
    assert closest_points(grill, cable_keyhole(DEFAULT)).distance == pytest.approx(B.grill_clear, abs=1e-3)
    for x, y in B.magnet_points:
        assert closest_points(grill, back_magnet(x, y, back_magnet_depths(DEFAULT)[1], DEFAULT)).distance >= 4.0, (x, y)


@pytest.mark.slow
def test_the_magnets_sit_in_their_pockets_clear_of_the_drive(module, frame):
    """Each disc on its pocket's bottom (touching its own part: the frame's in the step's floor, the panel's in its
    inner face), the pair 0.2 apart across the step's floor; no interference with anything in the drive or the frame."""
    magnets, panel = _leaf(module, MAGNETS), _leaf(module, PANEL)
    frame_depth, panel_depth = back_magnet_depths(DEFAULT)
    for solid in magnets.solids():
        c = solid.center()
        depth = -_out(c) - B.magnet_t / 2.0          # its outer face's depth in from the rear plane
        own = frame if depth > B.t else panel
        assert depth == pytest.approx(frame_depth if own is frame else panel_depth, abs=1e-6)
        assert closest_points(solid, own).distance < 1e-6
    assert interference(magnets, frame) == pytest.approx(0.0, abs=1e-6)
    for other in module.children:
        if other is not magnets:
            assert interference(magnets, other) == pytest.approx(0.0, abs=1e-6), other.label


@pytest.mark.slow
def test_the_panel_clears_the_rest_of_the_drive(module):
    panel = _leaf(module, PANEL)
    for other in module.children:
        if other is not panel:
            assert interference(panel, other) == pytest.approx(0.0, abs=1e-6), other.label
