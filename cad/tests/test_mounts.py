"""The belt joints' mounts (lib/mounts.py, materialised into reference/placements.json by
tools/reference/mount_placements.py): each NEMA 17 sits on the pad its printed host carries (a SolidWorks link, or
the base's bolt-on motor mount, itself bolted to the base by 4x M4 into nuts pressed into the base) - the elbow's on its
5:1 gearbox, the gearbox on the web across j1_link's motor hole, held down by its 4x M4 up through the web, flush in its
pockets, the motor on the gearbox by its 4x M3 - with its shaft parallel to the joint axis, its MKS board on its rear
face; each joint's 6806 pair stands on the lip of its bore
with the coupler's shoulder on the upper inner ring and the 90T's ring under the lower one; each 90T clamped
by its 4x M4 screws + nuts; j1_coupler stands on the base_yaw thrust bearing in the base's groove, held down by its
120T; and nothing runs into the neighbours but the nuts' designed press in their pockets."""
import functools
import math
from dataclasses import replace

import pytest
from build123d import Align, Cylinder, GeomType, Location, Pos, Vector

import parts
from assemblies import forearm_roll_drive
from assemblies._occurrences import placement_at, world_rows
from lib import mounts
from lib import params as PARAMS
from lib import placements as P
from lib.base import DEFAULT as BASE
from lib.base.params import RING_CLEAR
from lib.bearings import (
    BEARING_6806_SHOULDER_DIA,
    BEARING_6806_WIDTH,
    THRUST_BORE,
    THRUST_CAGE_WIDTH,
    THRUST_OD,
    THRUST_WASHER_WIDTH,
)
from lib.coupler import DEFAULT as COUPLER
from lib.cycloidal import DEFAULT_CONFIG, arm_mount_points, sleeve_bolt_z, sleeve_end, stack_positions
from lib.datum import BASE_BOTTOM_Y, to_location
from lib.fasteners import M4_CLEAR_FINE, M4_CLEAR_UPRIGHT, M4_HEAD_BORE_FINE, hex_area
from lib.forearm import DEFAULT as FOREARM
from lib.forearm import pulley_bolt_points
from lib.pulley import DEFAULT as PULLEY_90T
from lib.pulley import WRIST as PULLEY_90T_WRIST
from lib.pulley import YAW as PULLEY_120T
from lib.pulley.params import YAW_HUB_CUT
from lib.upper_arm import DEFAULT as UPPER_ARM
from lib.upper_arm.params import ELBOW_MOTOR_CENTRES
from lib.wrist import DEFAULT as WRIST
from lib.wrist.params import PITCH_INSET
from lib.yaw_coupler import DEFAULT as YAW_COUPLER
from lib.yaw_coupler.layout import (
    HEAD_SEAT,
    fork_foot_nut_z,
    fork_foot_screw_frame,
    fork_foot_screw_points,
    fork_hub_nut_z,
    fork_hub_screw_frame,
    fork_hub_screw_points,
    fork_sleeve_bolt_deg,
    fork_sleeve_nut_r,
    fork_sleeve_screw_frame,
    fork_sleeve_seat_r,
)
from lib.yaw_coupler.params import RIM_CLEAR, THRUST_CLEAR
from robot import frames as F
from tests import built
from tests.helpers import interference, is_inside

MOTORS = [m for m in mounts.MOUNTS if m.part in mounts.MOTORS]
BOARDS = {m.host: m for m in mounts.MOUNTS if m.part == mounts.BOARD}
ON_AXIS = [m for m in mounts.MOUNTS if m.part in (mounts.BEARING, mounts.THRUST_CAGE, mounts.THRUST_WASHER, mounts.PULLEY, mounts.WRIST_PULLEY,
                                                  mounts.YAW_PULLEY, *mounts.PULLEY_BOLTS)]
THRUST = ("washer_as6590#1", "bearing_axk6590#1", "washer_as6590#2")   # up the base_yaw axis
# per belt joint: (upper bearing, lower bearing, the housing, the coupler whose stub runs through them, its driven pulley)
STACKS = {
    "base_yaw": ("bearing_6806#1", "bearing_6806#2", "base_tower#1", "j1_coupler_plate#1", "gt2_pulley_120t#1"),   # the base's tower
    "elbow_pitch": ("bearing_6806#3", "bearing_6806#4", "j1_link#1", "elbow_flange", "gt2_pulley_90t#3"),
    "wrist_pitch": ("bearing_6806#5", "bearing_6806#6", "j2_link#1", "wrist_flange#1", "gt2_pulley_90t_wrist#1"),
}
NO_SHOULDER = ("base_yaw",)   # the coupler stands on the thrust bearing, not on the upper inner ring
# per bolted pulley: (its screw set, its nut set, the pulley, what the nuts sit in, the nut_af of that pocket, how much of
# each nut is inside it) - the elbow's nuts wholly in the block's channels, the wrist's wholly in wrist_link's, the
# base_yaw ones wholly in j1_coupler_plate's pockets
PULLEY_BOLTS = {
    "elbow_pitch": ("elbow_pulley_screws#1", "elbow_pulley_nuts#1", "gt2_pulley_90t#3", "forearm_roll_drive#1",
                    FOREARM.drive.nut_af, FOREARM.drive.nut_t),
    "wrist_pitch": ("wrist_pulley_screws#1", "wrist_pulley_nuts#1", "gt2_pulley_90t_wrist#1", "wrist_link#1",
                    WRIST.flange.nut_af, PARAMS.M4_NUT.h),
    "base_yaw": ("yaw_pulley_screws#1", "yaw_pulley_nuts#1", "gt2_pulley_120t#1", "j1_coupler_plate#1",
                 YAW_COUPLER.hub.nut_af, YAW_COUPLER.hub.nut_depth),
}


# per set of the fork's screws and nuts (lib/mounts.py FORK_MOUNTS): (its screw set, its nut set, the screws' host,
# the part the nuts sit in - the drive's hub and motor plate at their world pose, _drive_part)
FORK = {
    "hub": ("fork_hub_screws#1", "fork_hub_nuts#1", "j1_coupler#1", "cycloidal_output_hub"),
    "foot": ("fork_foot_screws#1", "fork_foot_nuts#1", "j1_motor_leg#1", "j1_coupler#1"),
    "sleeve": ("fork_sleeve_screws#1", "fork_sleeve_nuts#1", "j1_motor_leg#1", "cycloidal_motor_plate"),
}


def _journal_press(pulley_key: str) -> float:
    """The designed overlap of a pulley's journal in its joint's lower 6806 (mm^3): its hub (the 0.16 press,
    BEARING_6806_JOURNAL_FINE) over the bearing's bore, the bearing's whole width."""
    cfg = PULLEY_120T if pulley_key.startswith("gt2_pulley_120t") else PULLEY_90T
    return math.pi / 4.0 * (cfg.hub_dia ** 2 - PARAMS.BEARING_6806_BORE ** 2) * PARAMS.BEARING_6806_WIDTH


def _stub_press() -> float:
    """The designed overlap of a joint's stub in its upper 6806 (mm^3): the 0.20 press (BEARING_6806_JOURNAL) over the
    bearing's bore, the bearing's whole width (the stub runs on through the lip)."""
    return math.pi / 4.0 * (PARAMS.BEARING_6806_JOURNAL ** 2 - PARAMS.BEARING_6806_BORE ** 2) * PARAMS.BEARING_6806_WIDTH


# the stub's holder as a neighbour: the elbow flange is a part of the forearm roll drive's module
_STUB_HOLDER = {"elbow_flange": "forearm_roll_drive#1"}


def _press(nut_af: float | None, depth: float, count: int = len(PARAMS.pulley_90t_bolt_points())) -> float:
    """The designed overlap of `count` nuts (ISO 4032, M4_NUT.af across flats; a joint's 4 by default) in pockets nut_af
    across flats, `depth` of each nut inside (docs/open_issues.md: the PETG press) - mm^3; none where the pocket is the
    wider (the base's posts: their press is PETG's undersize on its side, JointParams.nut_pocket_af)."""
    assert nut_af is not None, "the joint's nut pockets"
    return count * max(0.0, hex_area(PARAMS.M4_NUT.af) - hex_area(nut_af)) * depth


@functools.cache
def _drive_part(name: str):
    """A part of the cycloidal drive at its world pose (assemblies/_occurrences.py world_rows; tests/built.py: shared,
    read-only)."""
    (world,) = [w for part, _, w in world_rows("cycloidal_drive#1") if part == name]
    return built.part(name).moved(placement_at(name, world))


def _on_plane(shape, origin: Vector, z: Vector, sign: int) -> bool:
    """A planar face of `shape` in the plane through origin normal to z, its outward normal along sign * z."""
    return any(round(f.normal_at().dot(z)) == sign and abs((f.center() - origin).dot(z)) < 1e-3
               for f in shape.faces().filter_by(GeomType.PLANE) if abs(abs(f.normal_at().dot(z)) - 1.0) < 1e-6)


def _world(key: str) -> Location:
    return P.location(key, "world")


@functools.cache
def _roll_part(name: str = "forearm_roll_block"):
    """A part of the roll drive - its block, its elbow flange - at its world pose (tests/built.py: shared, read-only)."""
    return built.leaf(forearm_roll_drive.forearm_roll_drive, name).moved(_world("forearm_roll_drive#1"))


def _dir(loc: Location, local=(0.0, 0.0, 1.0)) -> Vector:
    return (loc * Location(local)).position - loc.position


def test_every_motor_has_its_board_and_they_sit_in_the_same_link():
    assert len(MOTORS) == 3 and set(BOARDS) == {m.key for m in MOTORS}
    for m in MOTORS:
        b = BOARDS[m.key]
        assert (b.link, b.joint) == (m.link, m.joint)
        body = PARAMS.CYCLOIDAL_MOTOR_BODY_LEN if m.part == mounts.MOTOR_48 else PARAMS.NEMA17_40_BODY_LEN
        turn = mounts.BOARD_TURNS[b.key]   # a quarter turn on the motor's square screw pattern
        assert turn % 90.0 == 0.0 and b.frame == mounts.board_frame(body, turn) == ((0.0, 0.0, -body), (0.0, 0.0, turn))
        assert m.key in F.LINKS[m.link] and b.key in F.LINKS[m.link], m.link
        if m.host == "eg17_g5_gearbox#1":   # the elbow motor on its gearbox, the gearbox on j1_link's web
            gearbox = mounts.BY_KEY[m.host]
            assert gearbox.part == mounts.GEARBOX and gearbox.host == "j1_link#1" and (gearbox.link, gearbox.joint) == (m.link, m.joint)
            continue
        host = P.OCCURRENCES[m.host]   # a printed host: a SolidWorks record, or the base's bolt-on motor mount
        assert host["kind"] == "part" and not getattr(parts.load(host["part"]), "COTS", False)
        assert "mount" not in host or mounts.BY_KEY[m.host].host == "base#1"


@pytest.mark.parametrize("m", MOTORS, ids=[m.joint for m in MOTORS])
def test_motor_shaft_is_on_its_joint_axis(m):
    """+Z of the motor frame (the shaft) parallel to the joint axis, the mounting face on the host's pad face."""
    joint = F.JOINT_BY_NAME[m.joint]
    z = _dir(_world(m.key)).normalized()
    assert abs(abs(z.dot(Vector(*joint.axis_w))) - 1.0) < 1e-6, (m.key, tuple(z))
    # the board is the motor frame shifted to the rear face
    board = _world(BOARDS[m.key].key)
    want = _world(m.key) * to_location(BOARDS[m.key].frame)
    assert (board.position - want.position).length < 1e-4 and (_dir(board) - _dir(want)).length < 1e-6


@pytest.mark.slow
@pytest.mark.parametrize("m", MOTORS, ids=[m.joint for m in MOTORS])
def test_mounting_face_lies_on_the_host_pad(m):
    """The motor's mounting face (its local z=0 plane) coincides with a planar face of the host at the pattern
    centre: the underside of the pad under the base motor mount's plate, the elbow gearbox's input face, j2_link's
    web."""
    world = _world(m.key)
    origin, z = world.position, _dir(world).normalized()
    host = built.placed(m.host)
    faces = [f for f in host.faces().filter_by(GeomType.PLANE)
             if abs(abs(f.normal_at().dot(z)) - 1.0) < 1e-6 and abs((f.center() - origin).dot(z)) < 1e-3]
    assert faces, f"{m.key}: no planar face of {m.host} through the mounting plane"
    # ... and the shaft points away from the host's material: the pad face's outward normal is -Z of the motor
    assert any(f.normal_at().dot(z) < -0.99 for f in faces), f"{m.key}: the shaft points into {m.host}"


@pytest.mark.slow
def test_the_elbow_gearbox_sits_on_the_web():
    """The elbow motor's gearbox (eg17_g5_gearbox#1): its output face (z=0) on the top of the web across j1_link's motor
    hole, at the pad's axis, its shaft (+Z) down the web's bore - on the elbow's axis' parallel, ELBOW_MOTOR_CENTRES off;
    the motor's frame its own moved EG17_G5.length down its body (the motor's face on its input face)."""
    m, g = mounts.BY_KEY["eg17_g5_gearbox#1"], PARAMS.EG17_G5
    assert (m.host, m.link, m.joint) == ("j1_link#1", "upper_arm_link", "elbow_pitch")
    assert m.frame == ((UPPER_ARM.pad.x, PARAMS.J1_MOTOR_PAD_FACE_Y, 0.0), (90.0, 0.0, 0.0))
    assert mounts.BY_KEY["nema17_40mm#2"].frame == ((0.0, 0.0, -g.length), (0.0, 0.0, 0.0))
    world = _world(m.key)
    origin, z = world.position, _dir(world).normalized()
    joint = F.JOINT_BY_NAME["elbow_pitch"]
    assert abs(abs(z.dot(Vector(*joint.axis_w))) - 1.0) < 1e-6
    d = origin - Vector(*joint.origin_w)
    assert (d - Vector(*joint.axis_w) * d.dot(Vector(*joint.axis_w))).length == pytest.approx(ELBOW_MOTOR_CENTRES, abs=0.01)
    assert _on_plane(built.placed("j1_link#1"), origin, z, -1), "the web's top face is not under the gearbox's face"
    assert _on_plane(built.placed(m.key), origin, z, 1)
    assert UPPER_ARM.arm.seat_boss_depth > g.boss_t and UPPER_ARM.arm.seat_boss_dia > g.boss_dia


@pytest.mark.slow
def test_motors_and_boards_clear_their_neighbours():
    """Interference budget (mm^3) of every mount against the hosts, the pulleys and the placed drives: zero everywhere
    (the Ø22 pilot boss used to stand in j2_link's Ø20 central slot - the parametric forearm's slot is 22.3 wide) but
    the pulley nuts' designed press in their nut_af pockets (_press, test_pulley_bolts_clamp_their_joints), the base
    motor mount's nuts' in the base's posts (JointParams.nut_pocket_af) and the fork's sleeve nuts' in the sleeve's lugs
    (ShellParams.sleeve_nut_af, test_the_fork_bolts_hold_the_drive), the pulleys' journals' in their lower 6806s
    (_journal_press) and the stubs' in their upper ones (_stub_press). The yoke's motor leg is a neighbour too: the
    screws hosted on it are skipped below."""
    neighbours = ["base#1", "base_tower#1", "base_motor_mount#1", "j1_coupler#1", "j1_motor_leg#1", "j1_link#1", "j2_link#1", "gt2_pulley_90t#3",
                  "gt2_pulley_90t_wrist#1", "gt2_pulley_120t#1", "wrist_link#1"]
    shapes = {k: built.placed(k) for k in neighbours}
    shapes |= {k: built.placed(k) for k in ("cycloidal_drive#1", "forearm_roll_drive#1")}
    budget = {(nuts, host): _press(nut_af, depth) + 0.5 for _, nuts, _, host, nut_af, depth in PULLEY_BOLTS.values()}
    joint = BASE.joint
    budget[("base_motor_mount_nuts#1", "base#1")] = _press(joint.nut_pocket_af, joint.nut.h) + 0.5
    budget[("fork_sleeve_nuts#1", "cycloidal_drive#1")] = (
        _press(DEFAULT_CONFIG.shell.sleeve_nut_af, PARAMS.M4_NUT.h, PARAMS.CYCLOIDAL_SLEEVE_BOLT_COUNT) + 0.5)
    journals = {(lower, pulley): _journal_press(pulley) + 0.5 for _, lower, _, _, pulley in STACKS.values()}
    journals |= {(upper, _STUB_HOLDER.get(holder, holder)): _stub_press() + 0.5 for upper, _, _, holder, _ in STACKS.values()}
    budget |= journals
    # line-to-line fits (the elbow's upper 6806 seat Ø42.0) leave float noise in the boolean
    # that differs per machine (0.05 mm^3 on x86_64 Linux, 0 on arm64 macOS) - the suite's 1 mm^3 'no overlap' budget;
    # a real misfit is far above it (0.1 mm across a bearing's face is ~68 mm^3)
    for m in mounts.MOUNTS:
        part = built.placed(m.key)
        for key, other in shapes.items():
            if key == m.key:
                continue   # a re-seated pulley is a neighbour of the others
            vol = interference(part, other)
            assert vol <= budget.get((m.key, key), 1.0), f"{m.key} x {key}: {vol:.1f} mm^3"
    # the mounts do not run into each other either - but each pulley's journal pressed into its lower 6806 and each stub
    # into its upper one, the base_yaw motor's
    # screws' thread in the vendor 48 mm motor's tapped holes, modelled at the M3 minor diameter (the screws at the major:
    # the drive's motor bolts' budget, tests/cycloidal/test_assembly.py), 4 x the thread (MotorParams.holes) long - and
    # the nuts' designed press in j1_coupler_plate's pockets (a mount itself): the 120T's and the plate screws' - none in
    # the model while the pocket is the wider (M4_NUT_UPRIGHT_PRESS_AF: the press is PETG's undersize upright), so then
    # they keep the 1 mm^3 'no overlap'
    plate_press = _press(YAW_COUPLER.split.nut_af, PARAMS.M4_NUT.h)
    plate = {frozenset(("j1_coupler_plate#1", nuts)): plate_press + 0.5 for nuts in ("yaw_pulley_nuts#1", "coupler_plate_nuts#1")}
    designed = {frozenset(("nema17_48mm#1", "yaw_motor_screws#1")): 37.1,
                **(plate if plate_press > 0.0 else {}),
                **{frozenset(pair): limit for pair, limit in journals.items()}}
    placed = [(m.key, built.placed(m.key)) for m in mounts.MOUNTS]
    for i, (ka, a) in enumerate(placed):
        for kb, b in placed[i + 1:]:
            if mounts.BY_KEY[kb].host == ka or mounts.BY_KEY[ka].host == kb:
                continue   # a board on its motor: the kit's screws run through the motor by design
            vol, limit = interference(a, b), designed.get(frozenset((ka, kb)))
            if limit is None:
                assert vol < 1.0, f"{ka} x {kb}: {vol:.1f} mm^3"
            else:
                assert limit * 0.9 <= vol <= limit, f"{ka} x {kb}: {vol:.1f} mm^3 (designed ~{limit})"


@pytest.mark.slow
def test_base_motor_stack_clears_the_table():
    """Under the motor mount's plate the 48 mm motor + board stack (62.1) ends BASE_MOTOR_TABLE_CLEAR above the base's
    mounting face: nothing of base_link reaches below the table."""
    stack = [m for m in mounts.MOUNTS if m.joint == "base_yaw" and m.part in (mounts.MOTOR_48, mounts.BOARD)]
    lowest = min(built.placed(m.key).bounding_box().min.Y for m in stack)
    assert math.isclose(PARAMS.BASE_MOTOR_PATTERN_CENTRE[1] - lowest, PARAMS.CYCLOIDAL_MOTOR_BODY_LEN + PARAMS.MKS_SERVO42D_STACK, abs_tol=0.05)
    assert math.isclose(lowest - BASE_BOTTOM_Y, PARAMS.BASE_MOTOR_TABLE_CLEAR, abs_tol=0.05), lowest - BASE_BOTTOM_Y
    assert min(built.placed(f"{k}#1").bounding_box().min.Y for k in ("base", "base_motor_mount")) == pytest.approx(BASE_BOTTOM_Y, abs=1e-4)


@pytest.mark.slow
def test_belt_pulley_planes_are_reachable():
    """The wrist and base motors' shafts (22 mm past the mounting face) and the elbow gearbox's (EG17_G5.shaft_end past
    its output face) reach the plane of the driven pulley each drives straight: the pulley's mid-plane lies between the
    face and the shaft tip along the shaft's axis (the 20T's band in the driven pulley's: docs/open_issues.md)."""
    motor_shaft = DEFAULT_CONFIG.motor.shaft_length
    for m, pulley_key, shaft in (("eg17_g5_gearbox#1", "gt2_pulley_90t#3", PARAMS.EG17_G5.shaft_end),
                                 ("nema17_40mm#3", "gt2_pulley_90t_wrist#1", motor_shaft), ("nema17_48mm#1", "gt2_pulley_120t#1", motor_shaft)):
        world = _world(m)
        z = _dir(world).normalized()
        pulley = built.placed(pulley_key)
        bb = pulley.bounding_box()
        centre = Vector((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2)
        station = (centre - world.position).dot(z)
        assert 0.0 < station < shaft, f"{m}: the pulley's mid-plane is {station:.1f} mm along the shaft"


def test_elbow_20t_runs_in_the_90ts_band():
    """The elbow's 20T (gt2_pulley_20t_8mm#1, MOTOR_PULLEY_MOUNTS), on the gearbox's Ø8 shaft: its bore along the shaft,
    its tooth band's centre (RollDriveParams.t20_hub from its hub face) level with the elbow 90T's along the elbow axis
    and the stock belt's centre distance from it across; its hub face up in the bore of the web across j1_link's motor
    hole, clear of the gearbox's boss and shoulder, its set screws (4 from the hub face, the vendor model's) past the
    web's face where a key reaches them, one of them (the pulley's +Z) over the shaft's keyway (the gearbox's +X); the
    shaft's end within its bore (the pulley rides on most of it)."""
    gearbox, t20 = P.location("eg17_g5_gearbox#1", "world"), P.location("gt2_pulley_20t_8mm#1", "world")
    t90, axis = P.location("gt2_pulley_90t#3", "world"), Vector(*F.JOINT_BY_NAME["elbow_pitch"].axis_w).normalized()
    assert abs(abs((t20 * Location((1.0, 0.0, 0.0))).position.sub(t20.position).dot(axis)) - 1.0) < 1e-6
    band20 = (t20 * Location((FOREARM.drive.t20_hub, 0.0, 0.0))).position
    band90 = (t90 * Location((0.0, PULLEY_90T.band_y1 / 2.0, 0.0))).position
    along = (band20 - band90).dot(axis)
    assert abs(along) < 0.01, f"the 20T's band {along:+.3f} mm off the 90T's"
    assert math.sqrt((band20 - band90).length ** 2 - along ** 2) == pytest.approx(ELBOW_MOTOR_CENTRES, abs=0.01)
    rel, g = gearbox.inverse() * t20, PARAMS.EG17_G5
    hub = rel.position
    assert (hub.X, hub.Y) == pytest.approx((0.0, 0.0), abs=1e-6) and hub.Z == pytest.approx(PARAMS.J1_MOTOR_20T_HUB_Z)
    web = UPPER_ARM.arm.web_t + UPPER_ARM.arm.seat_screw.head_h                    # 11, flush with the slab's underside
    assert g.boss_t + g.shoulder_t < hub.Z < web                                    # up in the web's bore
    assert hub.Z + 4.0 - web > 0.5                                                   # the set screws' axis past the web's face
    assert g.shaft_end - hub.Z > 12.5                                                # 13.75 of the shaft in the 14.45 long bore
    screw = (rel * Location((0.0, 0.0, 1.0))).position - hub                         # the pulley's +Z set screw ...
    assert tuple(screw) == pytest.approx((1.0, 0.0, 0.0), abs=1e-6)                  # ... toward the keyway (+X)
    key_z = (g.shaft_end - g.key_from_end - g.key_l, g.shaft_end - g.key_from_end)
    assert key_z[0] < hub.Z + 4.0 < key_z[1]                                         # ... along its length


@pytest.mark.parametrize(("motor_key", "screws_key", "under_heads", "head", "length", "thread"), [
    ("nema17_40mm#2", "elbow_motor_screws#1", PARAMS.EG17_G5.plate_t, PARAMS.M3_SHCS.head_h,
     PARAMS.J1_MOTOR_SCREW_LEN, PARAMS.J1_MOTOR_SCREW_LEN - PARAMS.EG17_G5.plate_t),
    ("nema17_40mm#3", "wrist_motor_screws#1", FOREARM.web.thickness - FOREARM.holes.screw.head_h, FOREARM.holes.screw.head_h,
     PARAMS.J2_MOTOR_SCREW_LEN, FOREARM.holes.thread),
    ("nema17_48mm#1", "yaw_motor_screws#1", PARAMS.YAW_MOTOR_SCREW_Y - PARAMS.BASE_MOTOR_PATTERN_CENTRE[1],
     BASE.motor.holes.screw.head_h, PARAMS.YAW_MOTOR_SCREW_LEN, BASE.motor.holes.thread),
])
def test_the_motor_screws_hold_it_down_through_the_web(motor_key, screws_key, under_heads, head, length, thread):
    """The elbow, the wrist and the base_yaw motor's 4x M3 SHCS (MOTOR_SCREW_MOUNTS): each screw on one of the motor's
    bolt axes, its head's bearing face on its pocket's floor in the web (the web - the base_yaw motor's plate and its
    pad; the elbow's gearbox's input plate - under the heads out from the motor's face, on its shaft's side), the
    head's end flush with the web's far face (the elbow's on the plate's face, in the gearbox's corner channel), its tip
    `thread` into the motor - short of its tapped holes' bottoms."""
    motor, screws = P.location(motor_key, "world"), P.location(screws_key, "world")
    rel = motor.inverse() * screws                       # the screws' frame in the motor's (its face z = 0, its shaft +Z)
    assert tuple((rel * Location((0.0, 0.0, 1.0))).position - rel.position) == pytest.approx((0.0, 0.0, -1.0), abs=1e-9)
    half = PARAMS.NEMA17_BOLT_SP / 2.0
    bolts = sorted((sx * half, sy * half) for sx in (1, -1) for sy in (1, -1))
    points = parts.load(mounts.BY_KEY[screws_key].part).POINTS
    axes = sorted(((p.X, p.Y) for p in ((rel * Location((x, y, 0.0))).position for x, y in points)),
                  key=lambda a: (round(a[0], 3), round(a[1], 3)))  # paired by rounded keys: equal Xs differ by float noise
    assert all(a == pytest.approx(b, abs=1e-6) for a, b in zip(axes, bolts, strict=True)), axes
    assert rel.position.Z == pytest.approx(under_heads)                                 # the heads on the pockets' floors ...
    assert head == PARAMS.M3_SHCS.head_h                                                # ... flush with the web's underside
    tip = (rel * Location((0.0, 0.0, length))).position.Z
    assert tip == pytest.approx(-thread) and -tip < PARAMS.MOTOR_40.bolt_hole_depth


def test_the_gearbox_screws_hold_it_down_through_the_web():
    """The elbow gearbox's 4x M4 SHCS (MOTOR_SCREW_MOUNTS): each screw on one of the gearbox's M4 axes (on its bolt
    circle, on its X and Y axes), its head's bearing face on its pocket's floor in the web (web_t under the heads out
    from the gearbox's face), the head's end flush with the web's underside, its tip J1_GEARBOX_SCREW_THREAD into the
    gearbox - short of its holes' bottoms."""
    gearbox, screws, g = _world("eg17_g5_gearbox#1"), _world("elbow_gearbox_screws#1"), PARAMS.EG17_G5
    rel = gearbox.inverse() * screws
    assert tuple((rel * Location((0.0, 0.0, 1.0))).position - rel.position) == pytest.approx((0.0, 0.0, -1.0), abs=1e-9)
    r = g.bolt_pcd / 2.0
    axes = sorted((round(p.X, 6), round(p.Y, 6)) for p in ((rel * Location((x, y, 0.0))).position
                                                           for x, y in parts.load("elbow_gearbox_screws").POINTS))
    assert axes == sorted(((r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)))
    a = UPPER_ARM.arm
    assert rel.position.Z == pytest.approx(a.web_t) and a.web_t + a.seat_screw.head_h == pytest.approx(PARAMS.J1_MOTOR_PAD_FACE_Y - 5.5)
    tip = (rel * Location((0.0, 0.0, PARAMS.J1_GEARBOX_SCREW_LEN))).position.Z
    assert tip == pytest.approx(-PARAMS.J1_GEARBOX_SCREW_THREAD) and -tip < g.bolt_depth


def test_the_wrist_pitch_motor_sits_on_its_round_holes():
    m = mounts.BY_KEY["nema17_40mm#3"]
    assert m.frame[0][0] == PARAMS.J2_MOTOR_X and m.frame[0][2] == PARAMS.J2_MOTOR_WEB_FACE_Z


def test_the_base_takes_the_48mm_motor_and_the_links_the_40mm_one():
    by_joint = {m.joint: m.part for m in mounts.MOUNTS if m.part in mounts.MOTORS}
    assert by_joint == {"base_yaw": "nema17_48mm", "elbow_pitch": "nema17_40mm", "wrist_pitch": "nema17_40mm"}


def test_bearings_and_pulleys_sit_on_their_joint_axes():
    """Each bearing's +Z and each pulley's +Y (lib/mounts.py AXES) runs along its joint's axis, its origin on the
    axis; a pair per belt joint, riding with its housing's link; the elbow's and the wrist's pulley PULLEY_SEAT_SHIFT out
    from its retired SolidWorks pose, along its own axis - each turned with its host's bolt pattern (the elbow block's,
    wrist_link's flange) -, the base_yaw 120T on j1_coupler, hub up, its hub end at the stub's end, turned onto the stub's
    diagonal holes; each pulley-bolt pattern centred on its joint's axis too."""
    for m in ON_AXIS:
        joint, (local, on_axis) = F.JOINT_BY_NAME[m.joint], mounts.AXES[m.part]
        world = _world(m.key)
        axis = Vector(*joint.axis_w)
        assert on_axis and abs(abs(_dir(world, local).normalized().dot(axis)) - 1.0) < 1e-6, m.key
        d = world.position - Vector(*joint.origin_w)
        assert (d - axis * d.dot(axis)).length < 0.01, m.key
        assert m.key in F.LINKS[m.link], m.key
    by_joint = {j: [m.key for m in ON_AXIS if m.joint == j and m.part == mounts.BEARING] for j in STACKS}
    assert by_joint == {j: list(s[:2]) for j, s in STACKS.items()}
    for j, (up, _, host, _, _) in STACKS.items():
        assert mounts.BY_KEY[up].host == host and mounts.BY_KEY[up].link == F.JOINT_BY_NAME[j].parent
    for key, spin in (("gt2_pulley_90t#3", FOREARM.drive.pulley_bolt_deg), ("gt2_pulley_90t_wrist#1", WRIST.flange.pulley_bolt_deg)):
        m = mounts.BY_KEY[key]
        assert m.host in P.RETIRED and m.frame == ((0.0, PARAMS.PULLEY_SEAT_SHIFT, 0.0), (0.0, spin, 0.0))
        assert m.link == F.JOINT_BY_NAME[m.joint].child
    m, hub = mounts.BY_KEY["gt2_pulley_120t#1"], YAW_COUPLER.hub
    assert m.host == "j1_coupler#1" and m.link == F.JOINT_BY_NAME[m.joint].child == "shoulder_link"
    assert m.frame == ((0.0, round(hub.stub_y0 + PULLEY_120T.end_y, 6), 0.0), (180.0, hub.hole_deg, 0.0))
    assert _dir(_world(m.key), (0.0, 1.0, 0.0)).dot(Vector(*F.JOINT_BY_NAME[m.joint].axis_w)) < -0.999   # hub up, outer face down


@pytest.mark.slow
def test_the_elbow_pulley_holes_line_up_with_the_block_bolts():
    """The elbow 90T turned with the block's bolt pattern: each M4 axis runs through the pulley's hole along its
    whole length and on into the elbow flange's clearance hole and the block's in its spigot, the hub solid 3 mm beside
    it (a pattern 45 deg off would put every axis in solid hub)."""
    D = FOREARM.drive
    module = _world("forearm_roll_drive#1")
    block, flange = _roll_part(), _roll_part("elbow_flange")
    pulley = built.placed("gt2_pulley_90t#3")

    def at(x, y, z):
        p = (module * Location((x, y, z))).position
        return p.X, p.Y, p.Z

    face, ye = D.stub_x[0], D.elbow_y   # the pattern is about the elbow axis, at module y = elbow_y (the elbow offset)
    for y, z in pulley_bolt_points(FOREARM):
        for x in (face - 1.0, face - D.pulley_hub_len / 2.0, face - D.pulley_hub_len + 1.0):
            assert not is_inside(pulley, *at(x, ye + y, z)), (y, z, x)
        assert not is_inside(flange, *at(face + 1.0, ye + y, z)) and not is_inside(block, *at(D.nut_seat_x - 0.5, ye + y, z)), (y, z)
        r = D.pulley_bolt_r
        assert is_inside(pulley, *at(face - 1.0, ye + y + 3.0 * z / r, z - 3.0 * y / r)), (y, z)


def test_the_pulley_bolts_reach_their_nuts():
    """The arithmetic of the three 90T stacks (lib/mounts.py FASTENER_MOUNTS): each screw set's heads on the floors of
    the pulley's counterbores (GT2_PULLEY_90T_HEAD_SEAT under its outer face; the wrist's own 90T's
    GT2_PULLEY_90T_WRIST_HEAD_SEAT), its nuts on their host's seats - the elbow block's and wrist_link's channel seats,
    j1_coupler's pockets under the floor of the pocket over its hub - and every screw a stock ISO 4762 length, a
    multiple of 5, uncut, reaching two pitches past its nut; every host drills the pulley's own hole circle, with M4
    clearance."""
    D, C, F, (y0, y1) = FOREARM.drive, COUPLER, WRIST.flange, PARAMS.GT2_PULLEY_90T_FACE_Y
    H, K, seat = YAW_COUPLER.hub, YAW_COUPLER.yoke, PARAMS.GT2_PULLEY_90T_HEAD_SEAT
    wseat = PARAMS.GT2_PULLEY_90T_WRIST_HEAD_SEAT
    seats = {"elbow_pitch": seat, "wrist_pitch": wseat, "base_yaw": seat}
    past = {}
    for joint, length in (("elbow_pitch", D.pulley_screw_len), ("wrist_pitch", F.pulley_screw_len), ("base_yaw", H.pulley_screw_len)):
        screws, nuts = (mounts.BY_KEY[k] for k in PULLEY_BOLTS[joint][:2])
        assert screws.host == PULLEY_BOLTS[joint][2] and nuts.host == screws.key, joint
        assert screws.frame == ((0.0, round(y1 - seats[joint], 6), 0.0), (90.0, 0.0, 0.0)), joint      # +Z into the hub
        past[joint] = length - (nuts.frame[0][2] + PARAMS.M4_NUT.h)
        assert past[joint] >= 2 * PARAMS.M4_PITCH - 1e-9, joint
        assert length % 5.0 == 0.0, joint                                                        # a stock length ...
        assert parts.load(screws.part).PURCHASE_SPEC == f"M4 x {length:g} socket head cap screw (ISO 4762)", joint   # ... uncut
    assert math.isclose(mounts.BY_KEY["elbow_pulley_nuts#1"].frame[0][2], D.nut_seat_x - (D.stub_x[0] - (y1 - seat - y0)))
    assert math.isclose(mounts.BY_KEY["wrist_pulley_nuts#1"].frame[0][2], F.stub_z[1] - F.nut_seat_z + (y1 - wseat - y0))
    # the two flanges' stubs alike, 9 from the 90T's face to the bearing's top - the wrist's stands where the retired
    # coupler stood, PITCH_INSET nearer the forearm -; each flange its own part, its 90T's screws on through it into the
    # frame's nuts: the elbow's in the roll frame's spigot, the wrist's in wrist_link's plate - both 1 of the frame under
    # the nut -, the wrist's nuts 2 nearer its 90T (the pancake under the plate): its own 90T holds the heads 2 higher,
    # so both are the same M4 x 35, each 2 pitches past its nut
    assert F.stub_z[1] - F.stub_z[0] == D.stub_x[1] - D.stub_x[0] == 9.0
    assert F.nut_seat_z == F.post_z[0] - 1.0 and D.nut_seat_x == D.block_x[0] - D.spigot_h + 1.0
    assert D.pulley_screw_len == F.pulley_screw_len == 35.0 and seat - wseat == 2.0
    assert past["wrist_pitch"] == pytest.approx(past["elbow_pitch"]) == pytest.approx(2 * PARAMS.M4_PITCH)
    assert F.stub_z[1] - F.post_z[0] == pytest.approx(C.stub_y1 - PITCH_INSET)
    yaw_seat_to_end = PULLEY_120T.face_y - seat - PULLEY_120T.end_y   # the 120T's: its plain hub gone (YAW_HUB_CUT)
    assert yaw_seat_to_end == pytest.approx(y1 - seat - y0 - YAW_HUB_CUT)
    assert math.isclose(mounts.BY_KEY["yaw_pulley_nuts#1"].frame[0][2], yaw_seat_to_end + K.pocket_y0 - H.nut_depth - H.stub_y0, abs_tol=1e-6)
    assert PULLEY_90T.counterbore == (M4_HEAD_BORE_FINE, seat) and seat >= PARAMS.M4_SHCS.head_h + 0.5   # the heads under the face
    assert PULLEY_90T_WRIST == replace(PULLEY_90T, counterbore=(M4_HEAD_BORE_FINE, wseat))   # the wrist's: nothing else differs
    assert wseat == PARAMS.M4_SHCS.head_h - 1.0                                               # its heads 1 proud of the face
    assert PULLEY_90T.hole_dia == M4_CLEAR_FINE > PARAMS.M4_SHCS.d and M4_HEAD_BORE_FINE > PARAMS.M4_SHCS.head_dia  # snug, 0.16
    assert D.pulley_hub_len == y1 - y0 and D.nut_t == H.nut_depth == PARAMS.M4_NUT.h
    assert D.pulley_bolt_r == C.pulley_bolt_r == F.pulley_bolt_r == H.hole_r == PARAMS.GT2_PULLEY_90T_BOLT_R
    assert D.pulley_bolt_dia == F.pulley_bolt_dia == PARAMS.M4_CLEAR > PARAMS.M4_SHCS.d   # the frames' holes, on their side
    assert D.flange_bolt_dia == F.flange_bolt_dia == H.hole_dia == M4_CLEAR_UPRIGHT > PARAMS.M4_SHCS.d   # upright, 0.20


@pytest.mark.slow
@pytest.mark.parametrize("joint", list(PULLEY_BOLTS))
def test_pulley_bolts_clamp_their_joints(joint):
    """Each 90T's 4x M4: the heads bear on the floors of the pulley's counterbores, clear of their walls (under its
    outer face; the wrist's own 90T's 1 proud of it), each shank runs through the pulley's snug M4_CLEAR_FINE hole (the SolidWorks Ø3.9 took no M4 - the part
    opens it), the nuts bear on their host's seats and sit in its pockets with exactly the designed press, and the ring the
    heads sweep clears the parent link through a whole turn."""
    screws_key, nuts_key, pulley_key, host_key, nut_af, depth = PULLEY_BOLTS[joint]
    ws, wn = _world(screws_key), _world(nuts_key)
    z = _dir(ws).normalized()
    pulley = built.placed(pulley_key)
    host = _roll_part() if host_key == "forearm_roll_drive#1" else built.placed(host_key)

    def planar(shape, origin: Vector, sign: int) -> bool:
        return any(round(f.normal_at().dot(z)) == sign and abs((f.center() - origin).dot(z)) < 1e-3
                   for f in shape.faces().filter_by(GeomType.PLANE) if abs(abs(f.normal_at().dot(z)) - 1.0) < 1e-6)

    seat = PARAMS.GT2_PULLEY_90T_WRIST_HEAD_SEAT if joint == "wrist_pitch" else PARAMS.GT2_PULLEY_90T_HEAD_SEAT
    cfg = {"base_yaw": PULLEY_120T, "wrist_pitch": PULLEY_90T_WRIST}.get(joint, PULLEY_90T)
    assert cfg.counterbore[1] == seat, joint
    assert planar(pulley, ws.position, -1), joint          # the counterbores' floors, facing the heads
    assert planar(pulley, ws.position - z * seat, -1), joint   # the outer face, over them
    assert planar(host, wn.position, 1), joint             # the seat, facing the nuts
    hub = cfg.face_y - seat - cfg.end_y                    # the floors to the hub's end (the 120T's YAW_HUB_CUT shorter)
    r_hole, r_bore = PULLEY_90T.hole_dia / 2.0, PULLEY_90T.counterbore[0] / 2.0
    for x, y in PARAMS.pulley_90t_bolt_points():
        ux, uy = x / math.hypot(x, y), y / math.hypot(x, y)
        for s, r_cut in ((-seat + 0.5, r_bore), (-0.5, r_bore), (1.0, r_hole), (hub / 2.0, r_hole), (hub - 1.0, r_hole)):
            def at(r, s=s, x=x, y=y, ux=ux, uy=uy):
                p = (ws * Location((x + r * ux, y + r * uy, s))).position
                return p.X, p.Y, p.Z
            assert not is_inside(pulley, *at(0.0)) and not is_inside(pulley, *at(r_cut - 0.1)), (joint, x, y, s)
            assert is_inside(pulley, *at(r_cut + 0.2)), (joint, x, y, s)           # the counterbore / the hole, no bigger
    assert interference(built.placed(screws_key), pulley) < 1e-3, joint                # the heads clear in their counterbores
    nuts = built.placed(nuts_key)
    press = _press(nut_af, depth)
    assert 0.9 * press <= interference(nuts, host) <= press + 0.5, joint
    # the heads' ring (the hole circle +/- the head's radius, the head's height off the floors) against every part of
    # the joint's parent link (the modules' bodies there - the drive's rotor, the roll shaft - are far from the pulleys)
    r, head = PARAMS.GT2_PULLEY_90T_BOLT_R, PARAMS.M4_SHCS
    ring = Pos(0.0, 0.0, -head.head_h) * (Cylinder(r + head.head_dia / 2.0, head.head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
                                          - Cylinder(r - head.head_dia / 2.0, head.head_h, align=(Align.CENTER, Align.CENTER, Align.MIN)))
    ring = ring.moved(ws)
    for key in F.LINKS[F.JOINT_BY_NAME[joint].parent]:
        if ":" not in key:
            assert interference(ring, built.placed(key)) < 1.0, (joint, key)


def test_the_fork_bolts_reach_their_nuts():
    """The arithmetic of the fork's three sets (lib/mounts.py FORK_MOUNTS), in the drive's frame: the hub's 4 screws on
    its arm-mount pattern, their heads' bearing faces HEAD_SEAT inside the hub leg's outer face, pointing down the drive's
    axis into the hub - their tips 0.5 past the captive nuts' far faces, 1.0 inside the pockets; the foot's 2 at
    motor_head_seat out from the motor leg's outer face (the sleeve's end), pointing up the axis into the disc - 2.0 past
    their nuts; the sleeve's 3 in the ring's middle (sleeve_bolt_z), pointing in from the floors of the ring's
    counterbores (fork_sleeve_seat_r) at sleeve_bolt_deg - their tips flush with the nuts in the lugs. Each set rides with
    shoulder_link, the stator's link; each nut set is hosted on its screws."""
    f, sh, nut = YAW_COUPLER.fork, DEFAULT_CONFIG.shell, PARAMS.M4_NUT
    for kind, (screws_key, nuts_key, host, _) in FORK.items():
        screws, nuts = mounts.BY_KEY[screws_key], mounts.BY_KEY[nuts_key]
        assert (screws.host, nuts.host, screws.link, nuts.link) == (host, screws_key, "shoulder_link", "shoulder_link"), kind
        assert screws.joint == nuts.joint == "shoulder_pitch" and F.JOINT_BY_NAME["shoulder_pitch"].parent == "shoulder_link"
        assert {screws_key, nuts_key} <= set(F.LINKS["shoulder_link"]), kind
    frames = {k: mounts.BY_KEY[k].frame for k in ("fork_hub_screws#1", "fork_foot_screws#1", "fork_sleeve_screws#1")}
    assert frames == {"fork_hub_screws#1": fork_hub_screw_frame(YAW_COUPLER), "fork_foot_screws#1": fork_foot_screw_frame(YAW_COUPLER),
                      "fork_sleeve_screws#1": fork_sleeve_screw_frame(YAW_COUPLER)}
    assert mounts.BY_KEY["fork_hub_nuts#1"].frame == ((0.0, 0.0, fork_hub_nut_z(YAW_COUPLER)), (0.0, 0.0, 0.0))
    assert mounts.BY_KEY["fork_foot_nuts#1"].frame == ((0.0, 0.0, fork_foot_nut_z(YAW_COUPLER)), (0.0, 0.0, 0.0))
    assert mounts.BY_KEY["fork_sleeve_nuts#1"].frame == ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert f.hub_screw_len - (fork_hub_nut_z(YAW_COUPLER) + nut.h) == pytest.approx(0.5)           # 0.5 past the nuts ...
    assert sh.hub_nut_depth - nut.h - 0.5 == pytest.approx(1.0)                                     # ... 1.0 inside the pockets
    assert f.motor_screw_len - (fork_foot_nut_z(YAW_COUPLER) + nut.h) == pytest.approx(2.0)         # 2.0 past them
    assert fork_sleeve_seat_r(YAW_COUPLER) - f.sleeve_screw_len == pytest.approx(fork_sleeve_nut_r(YAW_COUPLER) - nut.h)  # flush
    assert DEFAULT_CONFIG.housing.bolt_nut_thickness == nut.h

    drive, S = _world("cycloidal_drive#1"), stack_positions(DEFAULT_CONFIG)

    def in_drive(key: str) -> tuple[Location, Vector, Vector]:
        rel = drive.inverse() * _world(key)
        return rel, _dir(rel), _dir(rel, (1.0, 0.0, 0.0))

    def xy(points, rel: Location | None = None) -> set[tuple[float, float]]:
        """The points (in rel's frame, if given) in the drive's XY, to 1e-4 (+ 0.0: no -0.0)."""
        moved = points if rel is None else [((rel * Location((x, y, 0.0))).position.X, (rel * Location((x, y, 0.0))).position.Y)
                                             for x, y in points]
        return {(round(x, 4) + 0.0, round(y, 4) + 0.0) for x, y in moved}

    rel, z, _ = in_drive("fork_hub_screws#1")                       # down the axis, on the hub's arm-mount pattern
    assert tuple(z) == pytest.approx((0.0, 0.0, -1.0), abs=1e-9)
    assert rel.position.Z == pytest.approx(S["hub_top"] + sh.yoke_leg - HEAD_SEAT)
    assert xy(fork_hub_screw_points(), rel) == xy(arm_mount_points())
    assert rel.position.Z - f.hub_screw_len == pytest.approx(S["z_hub"] + sh.hub_nut_depth - nut.h - 0.5)   # past the nut
    rel, z, _ = in_drive("fork_foot_screws#1")                      # up the axis, motor_bolt_z either side, motor_bolt_y high
    assert tuple(z) == pytest.approx((0.0, 0.0, 1.0), abs=1e-9)
    assert rel.position.Z == pytest.approx(sleeve_end(DEFAULT_CONFIG) - f.motor_head_seat)
    assert xy(fork_foot_screw_points(), rel) == xy([(sz * f.motor_bolt_z, f.motor_bolt_y - f.axis_y) for sz in (-1.0, 1.0)])
    rel, z, x = in_drive("fork_sleeve_screws#1")                    # the drive's own axes, in the ring's middle
    assert tuple(z) == pytest.approx((0.0, 0.0, 1.0), abs=1e-9) and tuple(x) == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)
    assert tuple(rel.position) == pytest.approx((0.0, 0.0, sleeve_bolt_z(DEFAULT_CONFIG)), abs=1e-6)
    assert fork_sleeve_bolt_deg() == sh.sleeve_bolt_deg


@pytest.mark.slow
@pytest.mark.parametrize("kind", list(FORK))
def test_the_fork_bolts_hold_the_drive(kind):
    """The fork's screws and nuts in place: the hub's heads on the floors of the hub leg's counterbores and their nuts on
    the floors of the hub's pockets (a slip fit: HousingParams.bolt_nut_pocket_af); the foot's heads on the floors of the
    foot's counterbores and their nuts on the outer walls of the disc's slots (NUT_SLOT over the nut); the sleeve's heads
    on the floors of the ring's counterbores - beside the slot, the ring under each head's rim - and their nuts on the floors of the lugs' pockets,
    pressed in by exactly the designed press (ShellParams.sleeve_nut_af). No screw runs into its host or into what its
    nuts sit in; the nuts touch nothing but their seats (the rest: test_motors_and_boards_clear_their_neighbours)."""
    screws_key, nuts_key, host_key, seat_key = FORK[kind]
    ws, wn = _world(screws_key), _world(nuts_key)
    host, screws, nuts = built.placed(host_key), built.placed(screws_key), built.placed(nuts_key)
    seat = built.placed(seat_key) if seat_key in P.OCCURRENCES else _drive_part(seat_key)
    assert interference(screws, host) < 1e-3 and interference(screws, seat) < 1e-3, kind
    if kind != "sleeve":
        z = _dir(ws).normalized()
        assert _on_plane(host, ws.position, z, -1), kind                # the counterbores' floors, facing the heads
        assert _on_plane(seat, wn.position, z, 1), kind                 # the nuts' seats, facing them
        assert interference(nuts, seat) < 1e-3, kind                    # a slip fit
        return
    axis = _dir(ws).normalized()
    for deg in fork_sleeve_bolt_deg():
        u = (math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0.0)
        inward = _dir(ws, (-u[0], -u[1], 0.0)).normalized()
        seat_r = fork_sleeve_seat_r(YAW_COUPLER)
        head = (ws * Location((seat_r * u[0], seat_r * u[1], 0.0))).position
        rim = head + axis * (PARAMS.M4_SHCS.head_dia / 2.0 - 0.3)      # past the slot's end (sleeve_slot_len / 2)
        assert is_inside(host, *(rim + inward * 0.1)) and not is_inside(host, *(rim - inward * 0.1)), deg
        assert any(is_inside(s, *(rim - inward * 0.1)) for s in screws.solids()), deg
        nut_face = (ws * Location((fork_sleeve_nut_r() * u[0], fork_sleeve_nut_r() * u[1], 0.0))).position
        assert _on_plane(seat, nut_face, inward, 1), deg               # the pocket's floor, facing the nut
    press = _press(DEFAULT_CONFIG.shell.sleeve_nut_af, PARAMS.M4_NUT.h, PARAMS.CYCLOIDAL_SLEEVE_BOLT_COUNT)
    assert 0.9 * press <= interference(nuts, seat) <= press + 0.5


def _faces_on(shape, origin: Vector, z: Vector) -> list[tuple[int, float, float]]:
    """The planar faces of `shape` in the plane through `origin` normal to z: (the normal's sign along z, the smallest
    and largest radius of their circular edges about the axis through origin along z)."""
    found = []
    for f in shape.faces().filter_by(GeomType.PLANE):
        n = f.normal_at()
        if abs(abs(n.dot(z)) - 1.0) > 1e-6 or abs((f.center() - origin).dot(z)) > 1e-3:
            continue
        radii = [e.radius for e in f.edges() if e.geom_type == GeomType.CIRCLE
                 and ((e.arc_center - origin) - z * (e.arc_center - origin).dot(z)).length < 1e-3]
        if radii:
            found.append((round(n.dot(z)), min(radii), max(radii)))
    return found


@pytest.mark.slow
@pytest.mark.parametrize("joint", list(STACKS))
def test_bearing_stacks(joint):
    """Each belt joint's pair: both bearings on the lip that splits the housing's bore (the lip bears on the outer
    rings only), the coupler's shoulder down on the upper inner ring, the 90T's ring under the lower inner
    ring, the coupler's stub on through the lip to the pulley, which bolts flat onto its end - a solid joint that
    clamps both inner rings - and the coupler clear of the housing (the bearings and the pulley against everything
    else: test_motors_and_boards_clear_their_neighbours). The base's differs: j1_coupler stands on the thrust bearing
    instead of a shoulder (NO_SHOULDER, test_thrust_bearing_carries_j1_coupler) - its upper inner ring stays free, and
    the 90T's ring under the lower one is what holds the coupler down on the thrust stack."""
    up, lo, host_key, coupler_key, pulley_key = STACKS[joint]
    host = built.placed(host_key)
    wu, wl = _world(up), _world(lo)
    z = _dir(wu).normalized()
    width = Location((0.0, 0.0, BEARING_6806_WIDTH))
    inner_r, lip_r = BEARING_6806_SHOULDER_DIA / 2.0, math.inf
    for station, sign in ((wu.position, 1), ((wl * width).position, -1)):      # the lip's two faces
        faces = [f for f in _faces_on(host, station, z) if f[0] == sign]
        assert faces, (joint, sign)
        lip_r = min(lip_r, min(r0 for _, r0, _ in faces))
    assert lip_r > inner_r + 1.0, (joint, lip_r)                                # the lip clears the inner rings
    coupler = _roll_part(coupler_key) if coupler_key == "elbow_flange" else built.placed(coupler_key)
    pulley = built.placed(pulley_key)
    shoulder = [f for f in _faces_on(coupler, (wu * width).position, z) if f[0] == -1]
    if joint in NO_SHOULDER:
        assert not shoulder, (joint, shoulder)                                  # nothing on the upper bearing's top
    else:
        assert shoulder and max(r1 for _, _, r1 in shoulder) <= inner_r + 1e-6, (joint, shoulder)     # the inner ring only
    ring = [f for f in _faces_on(pulley, wl.position, z) if f[0] == 1]
    assert ring and max(r1 for _, _, r1 in ring) < lip_r, (joint, ring)                               # clear of the outer ring
    assert min(r0 for _, r0, _ in ring) < inner_r, (joint, ring)                                      # on the inner ring
    # the pulley bolts flat onto the stub's end, in the plane of the lip's lower face (the lower bearing's top)
    plane = (wl * width).position
    stub_end = [f for f in _faces_on(coupler, plane, z) if f[0] == -1]
    hub_end = [f for f in _faces_on(pulley, plane, z) if f[0] == 1]
    assert stub_end and hub_end, (joint, stub_end, hub_end)
    contact = (max(min(r0 for _, r0, _ in stub_end), min(r0 for _, r0, _ in hub_end)),
               min(max(r1 for _, _, r1 in stub_end), max(r1 for _, _, r1 in hub_end)))
    assert contact[1] - contact[0] > 5.0, (joint, contact)                                            # a real annulus
    assert interference(coupler, host) < 1.0, joint


@pytest.mark.slow
def test_thrust_bearing_carries_j1_coupler():
    """base_yaw's axial load: the lower washer on the floor of the base's groove, the needle cage on it, the upper washer
    on the cage and the seat of j1_coupler's plate (j1_coupler_plate) down on that - face to face up the axis, each contact the washers' whole annulus -;
    the stack THRUST_CLEAR inside the coupler's recess and RING_CLEAR round the base's seat ring (inside its bore) and
    inside the groove's wall; the coupler nowhere nearer the base than its rim's RIM_CLEAR over the top face (it turns on
    the stack, not on the base's face). No overlap: the stack against the base, the coupler and the 6806 pair is in
    test_motors_and_boards_clear_their_neighbours, the base against the coupler is RIM_CLEAR apart."""
    lower, cage, upper = (built.placed(k) for k in THRUST)
    base, coupler = (built.placed(k) for k in ("base_tower#1", "j1_coupler_plate#1"))   # the groove, the ring: the tower's
    w = _world(THRUST[0])
    z = _dir(w).normalized()
    assert abs(z.dot(Vector(*F.JOINT_BY_NAME["base_yaw"].axis_w)) - 1.0) < 1e-6
    heights = (0.0, THRUST_WASHER_WIDTH, THRUST_WASHER_WIDTH + THRUST_CAGE_WIDTH, 2.0 * THRUST_WASHER_WIDTH + THRUST_CAGE_WIDTH)
    for h, below, above in zip(heights, (base, lower, cage, upper), (lower, cage, upper, coupler), strict=True):
        plane = (w * Location((0.0, 0.0, h))).position
        down = [f for f in _faces_on(above, plane, z) if f[0] == -1]
        up = [f for f in _faces_on(below, plane, z) if f[0] == 1]
        assert down and up, h
        contact = (max(min(r0 for _, r0, _ in down), min(r0 for _, r0, _ in up)),
                   min(max(r1 for _, _, r1 in down), max(r1 for _, _, r1 in up)))
        assert contact[0] <= THRUST_BORE / 2.0 + 1e-6 and contact[1] >= THRUST_OD / 2.0 - 1e-6, (h, contact)
    assert base.distance_to(cage) == pytest.approx(RING_CLEAR, abs=1e-3)        # round the ring, inside the groove
    assert coupler.distance_to(cage) == pytest.approx(THRUST_CLEAR, abs=1e-3)   # inside the recess
    assert base.distance_to(coupler) == pytest.approx(RIM_CLEAR, abs=1e-3)      # the rim over the top face
