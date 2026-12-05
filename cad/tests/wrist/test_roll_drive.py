"""The wrist roll drive (assemblies/wrist_roll_drive.py): the joint's axis R' WRIST_ROLL_OFFSET across the wrist_pitch axis
(a wrist offset) and parallel to the SolidWorks roll axis, the module frame on wrist_link (its frame), the stack (the
pancake centred on the pitch axis, its 20T's band the 40T's, the 6806 pair under the band, the rotor split between them
and clamped), the belt a stock length, the parts' fits inside the module and against wrist_link, the pancake's way in,
the plate's slots on its tapped holes and its pilot, the rotor's walls, and what the drive replaced (the pancake's and its 20T's records retired, the bracket dropped).
The joint limits it sets: tests/test_sweeps.py."""
import math

import pytest
from build123d import GeomType, Location, Vector
from cad.build123d import closest_points

from assemblies import wrist_roll_drive as M
from lib import params as PARAMS
from lib import placements as P
from lib.belts import STANDARD_2GT_LENGTHS, belt_length, pulley_od
from lib.datum import to_location
from lib.wrist import DEFAULT
from lib.wrist.layout import (
    board_headers,
    board_plug_notches,
    board_plug_rooms,
    board_window,
    clamp_nut_pocket,
    clamp_points,
    far_face_x,
    module_frame_in_host,
    motor_pocket,
    pad_bolt_points,
    rear_line,
    rear_z,
    roll_belt_loop,
    side_plug_room,
    side_wall_x,
    stack_positions,
    toward_motor,
)
from robot import frames as F
from tests import built
from tests.helpers import interference, is_inside, part_colours

S = stack_positions(DEFAULT)
D = DEFAULT.roll
RUN_GAP = 1.0      # the least gap between the turning rotor and the frame
# The board's 4x M3 x 30 (the kit's, 19.6 into the motor) run through the pancake's own 4x M3 in the same holes - on the
# motor the board's replace them (their length on a pancake: docs/open_issues.md): 4x 79.4 mm^3 of shank in the model
KIT_OVERLAP = 317.7
# ... and their tips reach 0.6 into the thread of the pancake's 4x M3 x 8 from the front (wrist_roll_motor_screws): the
# kit's M3 x 30 are too long on a pancake (the same open issue), 4x 4.24 mm^3 in the model
FRONT_OVERLAP = 4 * math.pi * (PARAMS.M3_SHCS.d / 2.0) ** 2 * (
    PARAMS.MKS_SERVO42D_SCREW_REACH - (D.pancake.body_length - D.pad_screw_thread))   # 16.96


def _offset_from_line(point, origin, axis) -> float:
    d = [p - o for p, o in zip(point, origin, strict=True)]
    t = sum(x * y for x, y in zip(d, axis, strict=True))
    return math.sqrt(sum((x - t * y) ** 2 for x, y in zip(d, axis, strict=True)))


def test_module_frame_and_record():
    """On wrist_link#1 (turned with it: beyond the forearm's turn), +Z along the wrist_roll axis toward the gripper, the
    origin on it; the pitch axis WRIST_ROLL_OFFSET across - the pancake sits on it."""
    loc = to_location(module_frame_in_host(DEFAULT))
    x = (loc * Location((1.0, 0.0, 0.0))).position - loc.position
    z = (loc * Location((0.0, 0.0, 1.0))).position - loc.position
    assert (x - Vector(0, 0, -1)).length < 1e-9 and (z - Vector(1, 0, 0)).length < 1e-9   # module +X = host -Z, +Z = host +X
    world = P.location("wrist_roll_drive#1", "world")
    zw = (world * Location((0.0, 0.0, 1.0))).position - world.position
    assert abs(zw.dot(Vector(*F.WRIST_ROLL_AXIS)) - 1.0) < 1e-6
    assert _offset_from_line(tuple(world.position), F.WRIST_ROLL_ORIGIN, F.WRIST_ROLL_AXIS) < 0.01
    # the wrist offset: R' the belt's centre distance from the pitch axis (perpendicular to both) - the pancake on it
    assert PARAMS.WRIST_ROLL_OFFSET == D.centre_distance == -D.side * S["y_motor"] > 40.0
    assert _offset_from_line(tuple(world.position), F.WRIST_PITCH_ORIGIN, F.WRIST_PITCH_AXIS) == pytest.approx(D.centre_distance, abs=0.01)
    # ... on the pitch axis' outer side (D.side): away from where the wrist swings as the elbow folds (elbow_pitch +)
    elbow = F.JOINT_BY_NAME["elbow_pitch"]
    swing = Vector(*elbow.axis_w).cross(Vector(*F.WRIST_PITCH_ORIGIN) - Vector(*elbow.origin_w))
    pitch = Vector(*F.WRIST_PITCH_AXIS)
    across = world.position - Vector(*F.WRIST_PITCH_ORIGIN)
    across = across - pitch * across.dot(pitch)
    assert D.side == -1.0 and across.dot(swing.normalized()) < -30.0
    motor = (world * Location((S["x_motor"], S["y_motor"], 0.0))).position
    assert _offset_from_line(tuple(motor), F.WRIST_PITCH_ORIGIN, F.WRIST_PITCH_AXIS) < 0.01
    # and the SolidWorks roll axis through the wrist centre, parallel: off it across the plate and along its normal - less
    # the wrist flange's inset, which moved the wrist that far along the pitch axis toward the forearm
    assert _offset_from_line(F.WRIST_CENTRE, F.WRIST_ROLL_ORIGIN, F.WRIST_ROLL_AXIS) == pytest.approx(
        math.hypot(D.centre_distance, DEFAULT.end_face.axis_z - (DEFAULT.plate.thickness - D.axis_h) - DEFAULT.pitch_inset), abs=0.05)


def test_what_the_drive_replaced():
    """The pancake's and its 20T's SolidWorks records are retired (the module carries both), gripper_clamp_bracket is
    dropped (its product skipped); the wrist's links carry the module's bodies."""
    assert {"nema17_pancake#1", "gt2_pulley_20t#1"} <= set(P.RETIRED) and "gripper_clamp_bracket#1" not in P.OCCURRENCES
    assert "brack_for_hand_cmap" in {s["label"] for s in P.DATA["skipped"]}
    assert F.LINKS["wrist_pitch_link"][-1] == "wrist_roll_drive#1:stator" and F.LINKS["wrist_roll_link"][0] == "wrist_roll_drive#1:rotor"
    assert M.BODIES["rotor"] == {"wrist_roll_shaft", "wrist_roll_pulley", "wrist_roll_clamp_screws", "wrist_roll_clamp_nuts",
                                 "wrist_roll_home_magnet"}
    assert M.BODIES["stator"] == {"bearing_6806", "nema17_pancake", "wrist_roll_motor_screws", "mks_servo42d", "gt2_pulley_20t",
                                  "wrist_roll_belt", "wrist_back_panel", "wrist_back_magnets", "wrist_roll_home_fin",
                                  "ky003_hall_sensor", "wrist_roll_home_board_screws", "wrist_roll_home_board_nuts"}


def test_stack():
    p = D.pancake
    # the pancake centred on the pitch axis' station, 1+ mm over the plate's free face (its pocket's floor); its 20T's
    # band level with the 40T's
    assert S["z_motor_face"] + S["z_motor_rear"] == 0.0 and S["z_motor_face"] - S["z_motor_rear"] == p.body_length
    assert -p.body_w / 2.0 - S["x_free"] >= 1.0 and S["x_free"] - S["x_coupler"] == DEFAULT.plate.thickness
    assert S["z_20t"] + D.t20_hub == S["z_ring_mid"] == S["z_motor_face"] + D.t20
    # the stations, the band back: its rear flange, run_gap, bearing 2 (just under the front face), the lip, bearing 1;
    # the hubs meet in the lip's middle; the face in front of the band
    assert S["z_ring_flange_1"] == pytest.approx(S["z_ring"] - D.ring_flange_t)
    assert S["z_boss"] == pytest.approx(S["z_ring_flange_1"] - D.run_gap) == pytest.approx(S["z_bearing_2"] + D.bearing_width)
    assert S["z_lip"] == pytest.approx(S["z_bearing_2"] - D.lip) and S["z_bearing_1"] == pytest.approx(S["z_lip"] - D.bearing_width)
    assert S["z_meet"] == pytest.approx(S["z_lip"] + D.lip / 2.0) and S["z_face"] == pytest.approx(S["z_ring_end"] + D.face_t)
    # nothing proud of the front face (the frame prints flat on it): bearing 2 just under it, in its seat open through it;
    # the plate the pancake's screw heads' counterbores + 4 under them
    assert S["z_front"] - S["z_boss"] == pytest.approx(0.25)
    assert S["z_front"] - S["z_pad_seat"] == D.pad_cbore_depth and S["z_pad_seat"] - S["z_motor_face"] == 4.0
    # the bay, bored on through the rear: the plate's coupler face 4+ mm under it, bearing 1 through it with the shaft;
    # the frame's rear at the tower's far side the station that keeps the frame clear to wrist pitch +38 deg (the back
    # panel standing proud sets the upper limit below that)
    # the bay's floor held where the former shaft put it (the frame unchanged), the shaft's way in from behind clear
    assert S["z_bay"] == pytest.approx(S["z_bearing_1"] - D.bay_depth) == pytest.approx(-12.6)
    assert S["z_bay"] <= S["z_shaft_end"] - (S["z_meet"] - S["z_bearing_1"]) - D.bay_clear
    assert S["z_rear"] == pytest.approx(S["z_bay"] - D.tower_wall)
    assert -D.bay_r - S["x_coupler"] >= 4.0 and D.bay_r > D.bearing_od / 2.0 + 1.0
    # the closed far face: the plate's coupler face mirrored about R' (the frame symmetric about the centre plane R' and
    # the motor's axis share), its wall the plate's thickness - its inside the free face's mirror, outside the pancake's
    # body and the board's housing; the tower's octagon past both faces, cut by them alike
    p = D.pancake
    assert far_face_x(DEFAULT) == -S["x_coupler"] == D.axis_h and S["x_motor"] == 0.0
    assert D.side_t == DEFAULT.plate.thickness and side_wall_x(DEFAULT) == far_face_x(DEFAULT) - D.side_t == -S["x_free"]
    assert side_wall_x(DEFAULT) >= p.body_w / 2.0 + D.pocket_clear and side_wall_x(DEFAULT) >= D.board_w / 2.0 + D.board_clear
    assert D.frame_r > far_face_x(DEFAULT)
    # the pancake and its board turned together (motor_spin_deg): the pancake's plug and the board's motor plug out at
    # the open bottom end, side by side - nothing in the walls for them; the board's two side plugs toward the two walls,
    # each in a notch in its wall's rear edge (board_plug_notches) - plug_clear round its header's outline and along Y
    # past the tension travel, out through the rear, plug_skin of the wall left outside: its cable bent straight back at
    # the plug, so its straight room (side_plug_room) is short of MKS_PLUG_ROOM
    s = toward_motor(DEFAULT)
    heads = board_headers(DEFAULT)
    assert heads["motor"][1] == (0, round(s)) and {heads[n][1] for n in ("side_neg_x", "side_pos_x")} == {(1, 0), (-1, 0)}
    rooms, bent, notches = board_plug_rooms(DEFAULT), side_plug_room(DEFAULT), board_plug_notches(DEFAULT)
    assert set(bent) == set(notches) == {"side_neg_x", "side_pos_x"}
    assert all(r == pytest.approx(5.5) and r < PARAMS.MKS_PLUG_ROOM[n] for n, r in bent.items())
    assert s * (rooms["motor"][2 if s > 0 else 3] - S["y_motor"]) > D.board_w / 4.0          # at the open bottom end
    for name, (x0, x1, y0, y1, z0, z1) in notches.items():
        (_hx0, _hx1, hy0, hy1, _hz0, hz1), (ux, _uy) = heads[name]
        rx0, rx1, *_ = rooms[name]
        if ux > 0:
            assert (x0, x1) == (side_wall_x(DEFAULT), rx1) and far_face_x(DEFAULT) - x1 == pytest.approx(D.plug_skin)
        else:
            assert (x0, x1) == (rx0, S["x_free"]) and x0 - S["x_coupler"] == pytest.approx(D.plug_skin)
        assert (y0, y1) == pytest.approx((hy0 - D.plug_clear - D.pad_slot_len / 2.0, hy1 + D.plug_clear + D.pad_slot_len / 2.0))
        assert z0 == -math.inf and z1 == pytest.approx(hz1 + D.plug_clear)
    # mirrored: the two notches the same depth, the same skin, either side of the centre plane
    (a0, a1, *_), (b0, b1, *_) = notches.values()
    assert sorted((a0, a1)) == pytest.approx(sorted((-b1, -b0)))
    # the rear: one slanted plane from the tower's far rear corner to rear_low past the panel's edge, flat beyond
    (ya, za), (yb, zb) = rear_line(DEFAULT)
    w0, w1, _, _ = board_window(DEFAULT)
    assert (ya, za) == (-s * D.frame_r, S["z_rear"]) and (yb, zb) == (s * D.rear_bend, D.rear_low)
    assert s * yb > s * (w0 if s > 0 else w1) and zb < za
    assert rear_z(ya - s, DEFAULT) == za and rear_z(yb + s * 10.0, DEFAULT) == zb
    # the pocket: round the body and the tension travel, clear of the tower's seats (its edge toward R', on D.side)
    y0, y1, z0, _ = motor_pocket(DEFAULT)
    assert y1 - S["y_motor"] == p.body_w / 2.0 + D.pad_slot_len / 2.0 + D.pocket_clear
    near = -D.side * (y1 if D.side > 0 else y0)
    assert near >= (D.bearing_od + D.seat_add) / 2.0 + 2.0 and near >= D.bay_r + 1.5
    # behind it no wall: the MKS board's window - its housing + the tension travel + board_clear, from in front of the
    # pancake's rear face (where the housing starts) out through the frame's rear and the bottom - 1.4+ off the shaft's
    # bay too; the board's back behind the frame
    w0, w1, wz0, wz1 = board_window(DEFAULT)
    assert (D.board_w, D.board_stack) == (PARAMS.MKS_SERVO42D_W, PARAMS.MKS_SERVO42D_STACK) and D.board_w > p.body_w
    half = D.board_w / 2.0 + D.pad_slot_len / 2.0 + D.board_clear
    assert w1 - S["y_motor"] == pytest.approx(half) and S["y_motor"] - w0 == pytest.approx(half)
    w_near, p_near = (w1, y1) if D.side > 0 else (w0, y0)
    assert -D.side * w_near >= D.bay_r + 1.4 and -D.side * w_near < -D.side * p_near
    assert wz0 == S["z_rear"] < z0 < S["z_motor_rear"] < wz1 and S["z_board_back"] < S["z_rear"]


def test_the_belt_is_a_stock_length_at_the_slots_middle():
    """2 : 1, the stock length's centre distance with the pancake at its slots' middle (no idler yet:
    docs/open_issues.md); the 40T's band in front of the boss."""
    assert D.belt in STANDARD_2GT_LENGTHS and PARAMS.WRIST_ROLL_BELT_LENGTH == D.belt
    assert belt_length(roll_belt_loop(DEFAULT)) == pytest.approx(D.belt, abs=0.01)
    assert PARAMS.WRIST_ROLL_RATIO == D.ring_teeth / 20 == 2.0
    assert D.ring_core_dia < pulley_od(D.ring_teeth) - 2 * 0.75   # the band's annulus round its core (the root)


def test_the_rotor_walls():
    """Inside the band's core the rotor's M4s between the cable bore and the core (1.15 each side). An M4's head and nut
    are wider than that wall: the heads' counterbores in the shaft and the nuts' pockets in the connector open into the
    cable bore - a clean cut through, no knife edge (0.5 / 0.3 past the bore's wall, as the forearm roll's nut slots) -
    and their outer sides keep a wall to the shaft's journal and to the connector's flats."""
    r_core, r_bore, r_bolt = D.ring_core_dia / 2.0, D.bore / 2.0, D.bolt_dia / 2.0
    head = D.clamp_screw.head_dia / 2.0 + D.clamp_head_clear
    af, z0, z1 = clamp_nut_pocket(DEFAULT)
    for x, y in clamp_points(DEFAULT):
        r = math.hypot(x, y)
        assert r + r_bolt == pytest.approx(r_core - 1.15) and r - r_bolt == pytest.approx(r_bore + 1.15)
        assert r_bore - (r - head) == pytest.approx(0.5)                     # the heads' counterbores: through the bore's wall
        assert r_bore - (r - af / 2.0) == pytest.approx(0.3)                 # the nuts' pockets' flat: likewise
        assert (D.bearing_bore + D.journal_add) / 2.0 - (r + head) >= 3.0    # the journal round the counterbores
    assert af == DEFAULT.connector.nut_af > D.nut.af
    assert (z0, z1) == (S["z_clamp_nut"], S["z_gripper"])


def test_the_connector_turns_with_the_gripper():
    """connector_turn_deg: the gripper's connector's plate x axis in the module's x-y plane, where the gripper module
    (placed by its record, assemblies/gripper.py's row) puts it - the SolidWorks gripper's turn."""
    from assemblies import gripper
    from assemblies._occurrences import row_location

    host = P.location("wrist_link#1", "world")
    (row,) = [placement for part, _, placement in gripper.OCCURRENCES if part == "gripper_j3_connector"]
    conn = host.inverse() * P.location("gripper#1", "world") * row_location(row)
    m = to_location(module_frame_in_host(DEFAULT)).inverse() * conn
    x = (m * Location((1.0, 0.0, 0.0))).position - m.position
    y = (m * Location((0.0, 1.0, 0.0))).position - m.position
    assert math.degrees(math.atan2(x.Y, x.X)) == pytest.approx(D.connector_turn_deg, abs=1e-3) and abs(x.Z) < 1e-6
    assert (y - Vector(0, 0, -1)).length < 1e-6                     # its hub-side +Y back along R', toward the pulley
    assert (m.position.X, m.position.Y) == pytest.approx((0.0, 0.0), abs=1e-3)
    assert m.position.Z == pytest.approx(S["z_gripper"], abs=1e-3)   # the connector's gripper face, flat on the pulley


@pytest.fixture(scope="module")
def module():
    return built.model(M.wrist_roll_drive)


@pytest.fixture(scope="module")
def frame():
    """wrist_link (the drive's frame) in the module frame."""
    return built.part("wrist_link").moved(to_location(module_frame_in_host(DEFAULT)).inverse())


def _leaf(module, label):
    return next(c for c in module.children if c.label == label)


@pytest.mark.slow
def test_totals_and_bodies(module):
    got = M.totals(shape=module)
    assert (got["leaves"], got["solids"]) == (M.EXPECTED["leaves"], M.EXPECTED["solids"])
    assert abs(got["solid_volume"] - M.EXPECTED["solid_volume"]) < 0.5
    for body in M.BODIES:
        got = M.totals(body, shape=module)
        assert (got["leaves"], got["solids"]) == (M.EXPECTED["bodies"][body]["leaves"], M.EXPECTED["bodies"][body]["solids"])
        assert abs(got["solid_volume"] - M.EXPECTED["bodies"][body]["solid_volume"]) < 0.5


@pytest.mark.slow
def test_module_colors(module):
    """Standalone: every part in its colour, as in the arm (tests/helpers.py part_colours)."""
    assert module.label == "wrist_roll_drive"
    assert part_colours(module) == {True: 14, False: 4}   # 2 bearings, the pancake, its board, its 20T, the belt, the magnets,
    #                                                       the 3 screw and nut sets, the KY-003, its screws, its nuts, the
    #                                                       home magnet / the shaft, the pulley, the back panel, the home
    #                                                       sensor's fin


@pytest.mark.slow
def test_bearings_press_on_the_journals_and_slip_in_the_seats(module, frame):
    for label, hub, z, dia in (("bearing_6806:wrist_roll_1", "wrist_roll_shaft", S["z_bearing_1"],
                                D.bearing_bore + D.journal_add),                                 # ~99 mm^3
                               ("bearing_6806:wrist_roll_2", "wrist_roll_pulley", S["z_bearing_2"],
                                D.pulley_journal_dia)):                                          # ~66 mm^3
        press = math.pi / 4.0 * (dia ** 2 - D.bearing_bore ** 2) * D.bearing_width
        b = _leaf(module, label)
        assert interference(b, frame) < 1.0, label
        assert 0.9 * press <= interference(b, _leaf(module, hub)) <= press + 0.5, label
        bb = b.bounding_box()
        assert math.isclose(bb.min.Z, z, abs_tol=1e-6) and math.isclose(bb.max.Z, z + D.bearing_width, abs_tol=1e-6)


@pytest.mark.slow
def test_everything_else_is_clean(module, frame):
    """Every pair in the module and every row against the frame below 1 mm^3, but the bearings' presses and the board's
    screws in the pancake (KIT_OVERLAP) and in the thread of its front screws (FRONT_OVERLAP)."""
    press = {("bearing_6806:wrist_roll_1", "wrist_roll_shaft"), ("bearing_6806:wrist_roll_2", "wrist_roll_pulley")}
    kit = {frozenset({"mks_servo42d:wrist_roll", "nema17_pancake:wrist_roll"}): KIT_OVERLAP,
           frozenset({"mks_servo42d:wrist_roll", "wrist_roll_motor_screws"}): FRONT_OVERLAP}
    names = [c.label for c in module.children]
    for i, a in enumerate(names):
        assert interference(_leaf(module, a), frame) < 1.0, f"{a} x wrist_link"
        for b in names[i + 1:]:
            if (a, b) in press or (b, a) in press:
                continue
            vol = interference(_leaf(module, a), _leaf(module, b))
            limit = kit.get(frozenset({a, b}))
            if limit is not None:
                assert 0.9 * limit <= vol <= limit + 0.01, f"{a} x {b}: {vol:.1f} mm^3 (designed ~{limit:.1f})"
                continue
            assert vol < 1.0, f"{a} x {b}: {vol:.1f} mm^3"


@pytest.mark.slow
def test_the_rotor_turns_clear_of_the_frame(module, frame):
    """The pulley and the shaft keep run_gap off the frame; the two hubs meet face
    to face in the lip."""
    for label in ("wrist_roll_pulley", "wrist_roll_shaft"):
        gap = closest_points(_leaf(module, label), frame).distance
        assert gap >= RUN_GAP - 0.01, f"{label}: {gap:.2f} mm off the frame"
    pulley, shaft = _leaf(module, "wrist_roll_pulley"), _leaf(module, "wrist_roll_shaft")
    assert math.isclose(pulley.bounding_box().min.Z, S["z_meet"], abs_tol=1e-6) and math.isclose(shaft.bounding_box().max.Z, S["z_meet"], abs_tol=1e-6)
    assert closest_points(pulley, shaft).distance < 1e-6 and interference(pulley, shaft) < 1e-3


@pytest.mark.slow
def test_the_clamp_nut_pockets():
    """Each M4 nut's pocket in the connector (where the gripper module puts it, in the module frame) a closed hex on its
    screw's axis, a flat toward the bore: open inside its flats (along the radius) and its corners (across it), the
    connector outside them - but at the inner flat, which opens into the cable bore -, open at the gripper face, the
    connector whole under it (nut_floor) but for the screw's hole."""
    from assemblies import gripper
    from assemblies._occurrences import row_location
    from lib.wrist.layout import gripper_frame_in_module

    (row,) = [placement for part, _, placement in gripper.OCCURRENCES if part == "gripper_j3_connector"]
    conn = built.part("gripper_j3_connector").moved(to_location(gripper_frame_in_module(DEFAULT)) * row_location(row))
    af, z0, z1 = clamp_nut_pocket(DEFAULT)
    zn, flat, corner = (z0 + z1) / 2.0, af / 2.0, af / math.sqrt(3.0)
    for x, y in clamp_points(DEFAULT):
        rc = math.hypot(x, y)
        u, t = (x / rc, y / rc), (-y / rc, x / rc)                                 # radial (to a flat), tangential (to a corner)
        for k, reach in ((u, flat), (t, corner)):
            for s in (1.0, -1.0):
                assert not is_inside(conn, x + s * (reach - 0.2) * k[0], y + s * (reach - 0.2) * k[1], zn)
                if (k, s) != (u, -1.0):
                    assert is_inside(conn, x + s * (reach + 0.3) * k[0], y + s * (reach + 0.3) * k[1], zn)
        assert rc - flat < D.bore / 2.0                                             # the inner flat past the bore's wall
        assert not is_inside(conn, x + (flat - 0.2) * u[0], y + (flat - 0.2) * u[1], z1 - 0.2)   # open at the gripper face
        assert is_inside(conn, x + (flat - 0.2) * u[0], y + (flat - 0.2) * u[1], (S["z_connector"] + z0) / 2.0)


@pytest.mark.slow
def test_the_pancake_and_its_board_slide_in_from_the_bottom(module, frame):
    """The pancake and its board go in from the frame's bottom - its end beyond the motor, away from R' - toward R',
    motor_drop back (its pilot behind the plate, its shaft up the slit, its plug trailing out at the bottom, the board
    through the window), and forward into the pilot slot: clear of the frame from outside it to the seat, in 2 mm steps,
    and forward."""
    kit = [_leaf(module, label) for label in ("nema17_pancake:wrist_roll", "mks_servo42d:wrist_roll")]
    s = toward_motor(DEFAULT)
    bb = frame.bounding_box()
    bottom = bb.max.Y if s > 0 else -bb.min.Y                       # the frame's end beyond the motor (s * y)
    out = bottom - (s * S["y_motor"] - D.board_w / 2.0) + 2.0      # the kit's edge toward R' past it
    for k in range(int(out // 2.0) + 1):
        for part in kit:
            vol = interference(part.moved(Location((0.0, s * 2.0 * k, -D.motor_drop))), frame)
            assert vol < 0.5, f"{part.label} {2.0 * k:.0f} mm out, {D.motor_drop} back: {vol:.1f} mm^3 in the frame"
    for k in range(11):
        for part in kit:
            vol = interference(part.moved(Location((0.0, 0.0, -D.motor_drop * k / 10.0))), frame)
            assert vol < 0.5, f"{part.label} {D.motor_drop * k / 10.0:.2f} back: {vol:.1f} mm^3 in the frame"
    # and the belt's tension travel: the pancake clear of the frame at both ends of its slots, the board's housing
    # board_clear off the window's sides
    pancake, board = kit
    for dy in (-D.pad_slot_len / 2.0, D.pad_slot_len / 2.0):
        assert interference(pancake.moved(Location((0.0, dy, 0.0))), frame) < 0.5
        gap = closest_points(board.moved(Location((0.0, dy, 0.0))), frame).distance
        assert gap >= D.board_clear - 0.01, f"the board {gap:.2f} mm off the frame at {dy:+.1f}"


@pytest.mark.slow
def test_the_board_sits_on_the_pancake(module, frame):
    """The MKS board on the pancake's rear face, centred on its axis, turned with it (its motor plug, the board frame's -Y,
    toward the open bottom end, beside the pancake's); its back board_stack behind that face, the frame's rear in front
    of it; off the plate's free face."""
    board = _leaf(module, "mks_servo42d:wrist_roll")
    bb = board.bounding_box()
    assert math.isclose(bb.min.Z, S["z_board_back"], abs_tol=1e-6) and S["z_board_back"] < S["z_rear"]
    assert math.isclose((bb.min.Y + bb.max.Y) / 2.0, S["y_motor"], abs_tol=1e-6)
    assert math.isclose(bb.min.X, S["x_motor"] - D.board_w / 2.0, abs_tol=1e-6) and bb.min.X > S["x_free"]
    a = math.radians(D.motor_spin_deg)
    (x0, y0, _, x1, y1, _), _ = PARAMS.MKS_SERVO42D_HEADERS["motor"]
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    want = (S["x_motor"] + cx * math.cos(a) - cy * math.sin(a), S["y_motor"] + cx * math.sin(a) + cy * math.cos(a))
    assert toward_motor(DEFAULT) * (want[1] - S["y_motor"]) > D.board_w / 4.0   # toward the open bottom end
    assert any(math.dist(want, ((b.min.X + b.max.X) / 2.0, (b.min.Y + b.max.Y) / 2.0)) < 1e-6
               for b in (s.bounding_box() for s in board.solids()))


def _z_cylinders(shape) -> list[tuple[float, float, float, float, float]]:
    """(x, y, radius, z0, z1) of each cylindrical face of `shape` along Z: its axis' x-y (Face.axis_of_rotation, never
    a face centre: lib/AGENTS.md), its radius, its z extent."""
    out = []
    for f in shape.faces().filter_by(GeomType.CYLINDER):
        axis, bb = f.axis_of_rotation, f.bounding_box()
        if abs(abs(axis.direction.Z) - 1.0) < 1e-6:
            out.append((axis.position.X, axis.position.Y, f.radius, bb.min.Z, bb.max.Z))
    return out


@pytest.mark.slow
def test_the_plate_slots_on_the_pancakes_holes(module, frame):
    """The plate's 4 bolt slots on the pancake's 4 tapped M3 and its pilot slot on its Ø22 pilot, each measured on its
    part: the vendor model's tapped holes (bores under M3_CLEAR off the pilot, up to the mounting face) on pad_bolt_points
    and nowhere else, the pilot on the motor's axis; each slot through the plate centred on them - the bolt slots from the
    pancake's face to their counterbores' floor (z_pad_seat), the pilot's through pad_t; its end arcs pad_slot_len / 2
    either way along Y, the belt's tension travel - an M3's clearance (M3_CLEAR) wide, the pilot's wider than the pilot."""
    p, motor, face, half = D.pancake, (S["x_motor"], S["y_motor"]), S["z_motor_face"], D.pad_slot_len / 2.0
    points = pad_bolt_points(DEFAULT)
    cyls = _z_cylinders(_leaf(module, "nema17_pancake:wrist_roll"))
    holes = [c for c in cyls if 1.0 < c[2] < PARAMS.M3_CLEAR / 2.0 and c[4] > face - 0.5
             and math.dist(c[:2], motor) > p.pilot_dia / 2.0]
    for xy in points:
        assert any(math.dist(c[:2], xy) < 1e-3 for c in holes), f"no tapped hole of the pancake at {xy}"
    assert all(min(math.dist(c[:2], xy) for xy in points) < 1e-3 for c in holes), "a tapped hole off the slots"
    pilot = [c for c in cyls if math.dist(c[:2], motor) < 1e-3 and math.isclose(c[2], p.pilot_dia / 2.0, abs_tol=1e-3)
             and c[4] > face]
    assert pilot, "no Ø22 pilot on the motor's axis in front of its mounting face"
    frame_cyls = _z_cylinders(frame)

    def width(xy, top) -> float:
        """The slot centred on xy: its two end arcs, half either way along Y from the pancake's face to `top` - its width."""
        radii = []
        for dy in (-half, half):
            ends = [c[2] for c in frame_cyls if math.dist(c[:2], (xy[0], xy[1] + dy)) < 1e-3
                    and math.isclose(c[3], face, abs_tol=1e-3) and math.isclose(c[4], top, abs_tol=1e-3)]
            assert ends, f"no slot end through the plate at ({xy[0]:.2f}, {xy[1] + dy:.2f})"
            radii += ends
        return 2.0 * min(radii)

    widths = [round(width(xy, S["z_pad_seat"]), 3) for xy in points]
    assert min(widths) >= PARAMS.M3_CLEAR - 1e-6, f"the bolt slots {widths} wide, under M3_CLEAR ({PARAMS.M3_CLEAR})"
    pilot_w = width(motor, S["z_front"])
    assert pilot_w > p.pilot_dia, f"the pilot slot {pilot_w:.3f} wide, the pilot Ø{p.pilot_dia}"
