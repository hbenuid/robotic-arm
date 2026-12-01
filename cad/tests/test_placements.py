"""reference/placements.json integrity and its coverage by the assembly tables, and the design's link-length
shifts of its records and the forearm's turn (lib/placements.py SHIFTS, TURNS) (no geometry)."""
import math
from dataclasses import replace

import pytest
from build123d import Location

import lib.forearm.params as FOREARM
import lib.upper_arm.params as UPPER_ARM
import lib.wrist.params as WRIST
import lib.yaw_coupler.params as YAW
from assemblies import arm, cycloidal_drive, forearm_roll_drive, gripper, wrist_roll_drive
from lib import placements as P
from lib import reference as R
from lib.upper_arm.layout import arm_slide
from lib.wrist.layout import stack_positions
from lib.yaw_coupler.params import CAPTURE_FACE_X
from robot import frames as RF


def _matrix(loc: Location):
    t = loc.wrapped.Transformation()
    return [[t.Value(i, j) for j in (1, 2, 3, 4)] for i in (1, 2, 3)]


def _close(a, b, tol=1e-6):
    return all(math.isclose(x, y, abs_tol=tol) for ra, rb in zip(a, b, strict=True) for x, y in zip(ra, rb, strict=True))


def test_record_counts_match_expected():
    parts_ = P.keys(kind="part", retired=True)
    assert len(parts_) == P.DATA["expected"]["leaf_occurrences"] == 97      # 11 SolidWorks + 86 mounted (j3_coupler#1 / #2, the two 90Ts, the pancake and its 20T retired, still records)
    modules = ["cycloidal_drive#1", "forearm_roll_drive#1", "wrist_roll_drive#1", "gripper#1"]
    assert P.keys(kind="module") == P.keys(kind="module", designed=True) == P.DATA["designed_modules"] == modules
    assert sum(P.OCCURRENCES[k]["solids"] for k in parts_) == P.DATA["expected"]["solids"] == 235  # 23 + the base motor mount (1 + 4 + 4) + j1_coupler's plate (1 + 4 + 4) + j2_link's wall bracket (1 + 3 + 3) + its motor leg + its fork's screws and nuts (2 x (4 + 2 + 3)) + (7 + 13) + 2 x (2 + 13) + the elbow gearbox (1) + its 20T (3) + its 4 M4 + the elbow, wrist and base_yaw motors' 3 x 4 screws + 6 bearings + 3 thrust + 3 pulleys + 6 x 4 pulley bolts + the base_yaw and wrist motors' 20Ts (2 x 3) + 3 belts + the three belts' tensioners (3 x 4) + the base_yaw home sensor (the KY-003's 3 + the bracket + 4 x 2 fasteners + the magnet) + the wrist flange + the shoulder_pitch home sensor (the KY-003's 3 + the tray + 2 x 2 fasteners + the magnet) + the elbow_pitch home sensor (the KY-003's 3 + the clip + 2 x 2 fasteners + the magnet) + the wrist_pitch home sensor (the KY-003's 3 + the clip + 2 x 2 fasteners + the magnet)
    assert len(P.keys(kind="part", mounted=False, retired=True)) == 11
    assert P.RETIRED == ("j3_coupler#1", "j3_coupler#2", "gt2_pulley_90t#1", "gt2_pulley_90t#2", "nema17_pancake#1",
                         "gt2_pulley_20t#1")
    assert set(P.RETIRED) <= set(P.OCCURRENCES)
    assert len(P.keys(kind="part")) == 97 - len(P.RETIRED)


def test_mounted_records_follow_lib_mounts():
    """The mounts (lib/mounts.py: the base's motor mount + its bolts, motors + boards, bearings, the driven pulleys, their
    bolts) are part records written by
    tools/reference/mount_placements.py:
    parent None, rel == world = host world * the declared frame, the `mount` block naming the declaration."""
    from lib import mounts
    from lib.datum import to_location

    keys = P.keys(kind="part", mounted=True)
    assert keys == mounts.keys() == [
        "base_motor_mount#1", "base_motor_mount_screws#1", "base_motor_mount_nuts#1", "j1_motor_leg#1",
        "j1_coupler_plate#1", "coupler_plate_screws#1", "coupler_plate_nuts#1", "j2_wall_bracket#1", "wall_bracket_screws#1",
        "wall_bracket_nuts#1",
        "fork_hub_screws#1", "fork_hub_nuts#1", "fork_foot_screws#1", "fork_foot_nuts#1", "fork_sleeve_screws#1",
        "fork_sleeve_nuts#1", "nema17_48mm#1", "mks_servo42d#1", "eg17_g5_gearbox#1", "nema17_40mm#2", "mks_servo42d#2", "nema17_40mm#3",
        "mks_servo42d#3", "gt2_pulley_20t_8mm#1", "gt2_pulley_20t#3", "gt2_pulley_20t#4", "elbow_gearbox_screws#1", "elbow_motor_screws#1",
        "wrist_motor_screws#1", "yaw_motor_screws#1", *(f"bearing_6806#{n}" for n in range(1, 7)), "washer_as6590#1", "bearing_axk6590#1", "washer_as6590#2",
        "gt2_pulley_90t#3", "gt2_pulley_90t_wrist#1", "gt2_pulley_120t#1", "wrist_flange#1",
        "elbow_pulley_screws#1", "elbow_pulley_nuts#1", "wrist_pulley_screws#1", "wrist_pulley_nuts#1",
        "yaw_pulley_screws#1", "yaw_pulley_nuts#1", "yaw_belt#1", "elbow_belt#1", "wrist_belt#1",
        "gt2_idler_20t#1", "elbow_idler_spacer#1", "elbow_idler_screw#1", "elbow_idler_nut#1",
        "gt2_idler_20t#2", "yaw_idler_spacer#1", "yaw_idler_screw#1", "yaw_idler_nut#1",
        "gt2_idler_20t#3", "wrist_idler_spacer#1", "wrist_idler_screw#1", "wrist_idler_nut#1",
        "ky003_hall_sensor#1", "yaw_home_bracket#1", "yaw_home_screws#1", "yaw_home_nuts#1", "yaw_home_board_screws#1",
        "yaw_home_board_nuts#1", "yaw_home_magnet#1",
        "ky003_hall_sensor#2", "shoulder_home_tray#1", "shoulder_home_board_screws#1", "shoulder_home_board_nuts#1",
        "shoulder_home_magnet#1",
        "ky003_hall_sensor#3", "elbow_home_clip#1", "elbow_home_board_screws#1", "elbow_home_board_nuts#1",
        "elbow_home_magnet#1",
        "ky003_hall_sensor#4", "wrist_home_clip#1", "wrist_home_board_screws#1", "wrist_home_board_nuts#1",
        "wrist_home_magnet#1"]
    assert P.keys(mounted=True) == P.DATA["mounted"] == mounts.keys() + mounts.module_keys()
    for key in keys:
        o, m = P.OCCURRENCES[key], mounts.BY_KEY[key]
        assert (o["kind"], o["parent"], o["path"], o["part"]) == ("part", None, None, m.part)
        assert (o["mount"]["host"], o["mount"]["link"], o["mount"]["joint"], o["mount"]["source"]) == (m.host, m.link, m.joint, "lib/mounts.py")
        assert o["mount"]["frame_in_host"] == {"position": list(m.frame[0]), "rotation_xyz_deg": list(m.frame[1])}
        assert o["rel"] == o["world"]
        host_world = P.location(m.host, "world")           # a SolidWorks record, or a mount declared before what it hosts
        assert _close(_matrix(host_world * to_location(m.frame)), _matrix(P.location(key, "world")), tol=1e-4), key
        assert o["solids"] > 0 and o["solid_volume"] > 0 and len(o["world_bbox_min"]) == 3


def test_mounted_module_record_follows_lib_mounts():
    """A designed module the capture never placed (lib/mounts.py MODULE_MOUNTS): a module record with a `mount`
    block, listed under designed_modules AND mounted, rel == world = host world (before its TURNS: the module keeps its
    pose - after them for a `turned` one, beyond the turned link) * the declared frame, no totals (its own EXPECTED is the
    lock), and its +Z on its joint's axis."""
    from lib import mounts
    from lib.datum import to_location
    from robot import frames as F

    assert mounts.module_keys() == ["forearm_roll_drive#1", "wrist_roll_drive#1", "gripper#1"]
    assert [mounts.MODULES_BY_KEY[k].turned for k in mounts.module_keys()] == [False, True, True]
    for key in mounts.module_keys():
        o, m = P.OCCURRENCES[key], mounts.MODULES_BY_KEY[key]
        assert (o["kind"], o["designed"], o["parent"], o["path"], o["part"], o["source"]) == ("module", True, None, None, m.module, f"assemblies/{m.module}.py")
        assert (o["mount"]["host"], o["mount"]["joint"], o["mount"]["source"]) == (m.host, m.joint, "lib/mounts.py") and "link" not in o["mount"]
        assert o["mount"]["frame_in_host"] == {"position": list(m.frame[0]), "rotation_xyz_deg": list(m.frame[1])}
        assert o["rel"] == o["world"] and "solids" not in o and "solid_volume" not in o
        world = P.location(key, "world")
        assert _close(_matrix(P.location(m.host, "world", turned=m.turned) * to_location(m.frame)), _matrix(world), tol=1e-4), key
        joint = F.JOINT_BY_NAME[m.joint]
        z = (world * Location((0.0, 0.0, 1.0))).position - world.position
        assert abs(abs(z.dot(Location((0, 0, 0)).position + __import__("build123d").Vector(*joint.axis_w))) - 1.0) < 1e-6
        assert key in P.DATA["designed_modules"] and key in P.DATA["mounted"]


def test_keys_unique_and_parts_known():
    keys = [o["key"] for o in P.DATA["occurrences"]]
    assert len(keys) == len(set(keys))
    for o in P.DATA["occurrences"]:
        assert o["part"] in (set(R.CUSTOM) | set(R.COTS) | set(R.NO_REFERENCE) | set(R.NATIVE) | set(R.MEASURED) | set(R.MODULES)
                             | set(R.DESIGNED_MODULES) | set(R.RETIRED_PRODUCTS)), o["key"]
        assert o["key"] == f"{o['part']}#{o['key'].rsplit('#', 1)[1]}"
        if o["parent"] is not None:
            assert o["parent"] in P.OCCURRENCES and P.OCCURRENCES[o["parent"]]["kind"] == "module"


def test_rotation_convention_round_trips():
    """Location(position, rotation_xyz_deg) must reproduce the stored 3x4 matrix."""
    for o in P.DATA["occurrences"]:
        for frame in ("rel", "world"):
            assert _close(_matrix(P.to_location(o[frame])), o[frame]["matrix_3x4"]), f"{o['key']} {frame}"


def _check_world_equals_parent_world_times_rel():
    for key, o in P.OCCURRENCES.items():
        parent_world = P.location(o["parent"], "world") if o["parent"] else Location()
        # 1e-4 mm/unitless: the JSON stores 6-decimal positions/angles, and a ~1e-6 deg
        # rounding over a ~100 mm lever arm shows up at the 1e-6 level.
        assert _close(_matrix(parent_world * P.location(key, "rel")), _matrix(P.location(key, "world")), tol=1e-4), key


def test_world_equals_parent_world_times_rel():
    _check_world_equals_parent_world_times_rel()


# --- the link-length shifts (lib/placements.py SHIFTS) ---------------------------------------------------------------
def _position_in(anchor: str, key: str, *, turned: bool = True) -> tuple:
    """`key`'s world origin in `anchor`'s part frame (both with SHIFTS applied, and TURNS unless `turned=False`)."""
    return tuple((P.location(anchor, "world", turned=turned).inverse() * P.location(key, "world", turned=turned)).position)


def _near(a, b, tol=1e-3) -> bool:
    return all(math.isclose(x, y, abs_tol=tol) for x, y in zip(a, b, strict=True))


def _capture_records(*links: str) -> set:
    """The top-level capture records the links' occurrences come from: a gripper part is its module's; the mounted
    records and the designed modules' bodies are not capture records."""
    out = set()
    for link in links:
        for key in RF.LINKS[link]:
            if ":" in key or "mount" in P.OCCURRENCES[key]:
                continue
            out.add(P.OCCURRENCES[key]["parent"] or key)
    return out


def _j2_y_in_j1() -> tuple:
    """j2_link's +Y in j1_link's part frame (the raw records: the shifts only translate)."""
    rel = P.to_location(P.OCCURRENCES["j1_link#1"]["world"]).inverse() * P.to_location(P.OCCURRENCES["j2_link#1"]["world"])
    return tuple((rel * Location((0.0, 1.0, 0.0))).position - rel.position)


def _check_links_carry_what_lies_beyond(elbow_x: float, wrist_x: float, end_d: tuple, across: float = 0.0,
                                        offset: float = 0.0, drop: float = 0.0, inset: float = 0.0, pitch: float = 0.0):
    """j2_link#1 (whose capture origin is on the elbow axis) sits at (elbow_x, 10 + across - inset, 0) in j1_link's
    frame (its -Y is N toward the upper arm, j2_link's -Z: the roll drive's elbow inset), plus `offset` along its own +Y
    (the forearm across the elbow axis: the roll drive's elbow offset); j3_coupler#2 (on the wrist_pitch axis) at
    (wrist_x, 0, 42 + drop) in j2_link's (the wrist dropped along its axis with the web); wrist_link#1 `pitch` along its
    own +Z from its capture pose over j3_coupler#2 (the wrist flange's inset toward the forearm); what lies beyond the
    wrist roll (the gripper on the wrist roll drive's axis) keeps its capture pose in the wrist body's frame but for +
    end_d. (j2_link#1 before its turn - a turn about its own roll axis: test_the_forearm_turns_about_its_roll_axis.)"""
    y2 = _j2_y_in_j1()
    assert _near(_position_in("j1_link#1", "j2_link#1", turned=False),
                 tuple(a + offset * b for a, b in zip((elbow_x, 10.0 + across - inset, 0.0), y2, strict=True)))
    assert _near(_position_in("j2_link#1", "j3_coupler#2"), (wrist_x, 0.0, 42.0 + drop))
    wrist_raw = P.to_location(P.OCCURRENCES["wrist_link#1"]["world"])
    coupler = tuple((wrist_raw.inverse() * P.to_location(P.OCCURRENCES["j3_coupler#2"]["world"])).position)
    assert _near(_position_in("wrist_link#1", "j3_coupler#2"), (coupler[0], coupler[1], coupler[2] - pitch))
    for key in P.SHIFTS[2].moves:
        raw = tuple((wrist_raw.inverse() * P.to_location(P.OCCURRENCES[key]["world"])).position)
        assert _near(_position_in("wrist_link#1", key), tuple(r + d for r, d in zip(raw, end_d, strict=True))), key


def _wrist_end_d() -> tuple:
    """What the wrist roll drive's shift moves the gripper by in the wrist body's frame: along it to the roll pulley's
    face, across it to R', off its plate to R' (lib/placements.py SHIFTS)."""
    s = P.SHIFTS[2]
    return (s.along_x, s.across_y, s.normal_z)


def test_shift_axes_are_their_anchors_x_y_and_z():
    for s in P.SHIFTS:
        m = P.OCCURRENCES[s.anchor]["world"]["matrix_3x4"]
        for col, used, axis in ((0, True, s.axis_w), (1, s.across_y, s.across_w), (2, s.normal_z, s.normal_w)):
            if used:
                v = [row[col] for row in m]
                assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(v, axis, strict=True)), (s.link, col)


def test_shifts_move_the_capture_records_beyond_each_link():
    upper_arm, forearm, wrist, yoke, roll, flange = P.SHIFTS
    assert (upper_arm.anchor, forearm.anchor, wrist.anchor, yoke.anchor, roll.anchor, flange.anchor) == (
        "j1_link#1", "j2_link#1", "wrist_link#1", "j1_coupler#1", "j2_link#1", "wrist_link#1")
    assert set(upper_arm.moves) == _capture_records("elbow_link", "forearm_link", "wrist_pitch_link", "wrist_roll_link",
                                                    "jaw_a_link", "jaw_b_link") | set(P.RETIRED)
    retired_wrist = {"nema17_pancake#1", "gt2_pulley_20t#1"}   # the wrist roll drive carries both now
    assert set(forearm.moves) == _capture_records("wrist_pitch_link", "wrist_roll_link", "jaw_a_link", "jaw_b_link") | {
        "gt2_pulley_90t#2", "j3_coupler#2"} | retired_wrist
    assert set(wrist.moves) == _capture_records("wrist_roll_link", "jaw_a_link", "jaw_b_link") | retired_wrist == retired_wrist
    assert all(P.OCCURRENCES[key]["parent"] is None for key in upper_arm.moves)
    assert (upper_arm.along_x, forearm.along_x) == (UPPER_ARM.DEFAULT.slab.elbow_x - UPPER_ARM.LEGACY.slab.elbow_x,
                                                    FOREARM.DEFAULT.web.wrist_x - FOREARM.LEGACY.web.wrist_x)
    # the wrist roll drive: the SolidWorks gripper's connector from its capture station (its plate's hub-side face,
    # P._CONNECTOR_CAPTURE_X - measured on its record, which went with that gripper: skipped) to the roll pulley's face
    # plus the hub it once stood on (held: P._CONNECTOR_SHIFT_STATION), across to R' and off the plate - along / across /
    # normal to wrist_link
    d = WRIST.DEFAULT.roll
    assert (wrist.link, wrist.along_x, wrist.across_y, wrist.normal_z) == (
        "wrist_roll_drive",
        WRIST.DEFAULT.plate.pitch_x + stack_positions(WRIST.DEFAULT)["z_face"] + P._CONNECTOR_SHIFT_STATION - P._CONNECTOR_CAPTURE_X,
        d.side * d.centre_distance, WRIST.DEFAULT.plate.thickness - d.axis_h - WRIST.LEGACY.end_face.axis_z)
    # the upper arm's elbow end also slides across it (its +Y, N) with the arm rising off the drive's shell
    assert (upper_arm.across_y, forearm.across_y) == (arm_slide(UPPER_ARM.DEFAULT) - arm_slide(UPPER_ARM.LEGACY), 0.0)
    # the wrist drops along its axis with the web, toward the belt side (j2_link's -Z)
    assert forearm.normal_z == FOREARM.DEFAULT.web.z0 - FOREARM.LEGACY.web.z0 == -FOREARM.WEB_DROP < 0.0
    assert all(s.normal_z == 0.0 for s in P.SHIFTS if s not in (wrist, forearm, roll, flange))
    # the yoke holds the drive with the middle of its discs on the base_yaw axis: the drive, the upper arm and all beyond
    # move along its +X (N) from where the capture had them
    assert set(yoke.moves) == {"cycloidal_drive#1", "j1_link#1"} | set(upper_arm.moves) and yoke.across_y == 0.0
    assert yoke.along_x == YAW.DEFAULT.fork.face_x - CAPTURE_FACE_X == -7.5
    # the roll drive's elbow offset: the forearm and all beyond it across along j2_link's +Y; the elbow's own records
    # (the retired j3_coupler#1 / gt2_pulley_90t#1 its 90T and bolts are hosted on) stay
    assert set(roll.moves) == set(forearm.moves) | {"j2_link#1"} and roll.along_x == 0.0
    assert not {"j3_coupler#1", "gt2_pulley_90t#1"} & set(roll.moves)
    assert roll.across_y == FOREARM.DEFAULT.elbow_offset - FOREARM.LEGACY.elbow_offset == FOREARM.DEFAULT.drive.centre_distance
    # ... and its elbow inset: they move along j2_link's -Z (N), toward the upper arm - the roll frame nearer j1_link's top
    assert roll.normal_w == forearm.normal_w and roll.normal_z == -(FOREARM.DEFAULT.elbow_inset - FOREARM.LEGACY.elbow_inset)
    assert roll.normal_z == -FOREARM.ELBOW_INSET < 0.0
    # the wrist flange: wrist_link and what lies beyond the wrist roll along wrist_link's +Z, toward the forearm; the
    # wrist pitch's own records (j3_coupler#2, the retired 90T the wrist 90T is hosted on) stay
    assert set(flange.moves) == {"wrist_link#1"} | retired_wrist and (flange.along_x, flange.across_y) == (0.0, 0.0)
    assert not {"j3_coupler#2", "gt2_pulley_90t#2"} & set(flange.moves) and flange.normal_w == wrist.normal_w
    assert flange.normal_z == WRIST.DEFAULT.pitch_inset - WRIST.LEGACY.pitch_inset == WRIST.PITCH_INSET > 0.0


def test_the_forearm_turns_about_its_roll_axis():
    """lib/placements.py TURNS: j2_link#1 and every record beyond it (the roll drive's SHIFTS list) turn roll_turn_deg
    about j2_link's roll axis (y 0, z axis_z along its +X), after the shifts. They keep their poses relative to each
    other; the elbow's records and the roll drive (a ModuleMount, placed on its host before the turn) stay; robot/frames.py's
    point and direction helpers agree with the records."""
    (turn,) = [t for t in P.TURNS if t.link == "j2_link"]
    assert (turn.link, turn.anchor, set(turn.moves)) == ("j2_link", "j2_link#1", set(P.SHIFTS[4].moves))
    assert turn.deg == FOREARM.DEFAULT.roll_turn_deg - FOREARM.LEGACY.roll_turn_deg == 180.0
    assert turn.point == (0.0, 0.0, FOREARM.DEFAULT.roll_end.axis_z) and turn.axis == (1.0, 0.0, 0.0)
    m = P.OCCURRENCES[turn.anchor]["world"]["matrix_3x4"]
    for col, v in ((0, turn.axis_w), (1, turn.across_w)):
        assert all(math.isclose(row[col], a, abs_tol=1e-9) for row, a in zip(m, v, strict=True)), col
    # in j2_link#1's frame before the turn, the turned frame is half a turn about (y 0, z axis_z) along X
    before = P.location("j2_link#1", "world", turned=False)
    want = Location((0.0, 0.0, 2.0 * turn.point[2]), (180.0, 0.0, 0.0))
    assert _close(_matrix(before.inverse() * P.location("j2_link#1", "world")), _matrix(want), tol=1e-6)
    for key in turn.moves:
        assert P.is_turned(key)
        rel_after = P.location("j2_link#1", "world").inverse() * P.location(key, "world")
        rel_before = before.inverse() * P.location(key, "world", turned=False)
        assert _close(_matrix(rel_after), _matrix(rel_before), tol=1e-6), key
    # the wrist pitch axis' coupler: (wrist_x, 0, 42 - WEB_DROP) in the turned frame, z mirrored about the roll axis in
    # the other
    wx, zc = FOREARM.DEFAULT.web.wrist_x, 42.0 - FOREARM.WEB_DROP
    assert _near(_position_in("j2_link#1", "j3_coupler#2"), (wx, 0.0, zc))
    assert _near(tuple((before.inverse() * P.location("j3_coupler#2", "world")).position), (wx, 0.0, 2.0 * turn.point[2] - zc))
    for key in ("j1_link#1", "j3_coupler#1", "gt2_pulley_90t#1", "forearm_roll_drive#1"):
        assert not P.is_turned(key)
        assert _close(_matrix(P.location(key, "world")), _matrix(P.location(key, "world", turned=False)), tol=1e-12), key
    o, raw = P.location("j3_coupler#2", "world"), P.OCCURRENCES["j3_coupler#2"]["world"]
    assert _near(P.shifted("j3_coupler#2", tuple(raw["position"])), tuple(o.position), tol=1e-6)
    x = tuple((o * Location((1.0, 0.0, 0.0))).position - o.position)
    assert _near(P.turned("j3_coupler#2", tuple(row[0] for row in raw["matrix_3x4"])), x, tol=1e-6)


def test_the_base_meets_the_coupler_flat_to_flat():
    """lib/placements.py TURNS: base#1 alone (the base_link's mounted records follow it: mount_placements.py) turns
    lib/datum.py BASE_TURN_DEG about the base_yaw axis, so at zero j1_coupler sits a whole number of facets round from it
    - its faceted disc's flats on the base's (lib/style.py SIDES both) -; base_link's frame turns with the base, so the base
    keeps its pose in it, the arm's pitch axes lie along its Y and the arm extends along its X (lib/datum.py BASE_FORWARD)."""
    from lib import datum
    from lib.base.params import DEFAULT as BASE
    from lib.style import SIDES

    (turn,) = [t for t in P.TURNS if t.link == "base"]
    assert (turn.anchor, turn.moves, turn.point, turn.axis) == ("base#1", ("base#1",), (0.0, 0.0, 0.0), datum.U)
    m = P.OCCURRENCES["base#1"]["world"]["matrix_3x4"]
    for col, v in ((0, turn.axis_w), (1, turn.across_w)):
        assert all(math.isclose(row[col], a, abs_tol=1e-9) for row, a in zip(m, v, strict=True)), col
    assert BASE.shell.sides == YAW.DEFAULT.disc.sides == SIDES
    # the capture's coupler yaw, and the turn: what is left of it past a whole number of facets
    assert tuple(P.OCCURRENCES["j1_coupler#1"]["world"]["rotation_xyz_deg"]) == (0.0, datum.CAPTURE_YAW_DEG, 0.0)
    assert turn.deg == datum.BASE_TURN_DEG == pytest.approx(3.694455, abs=1e-6)
    rel = P.location("base#1", "world").inverse() * P.location("j1_coupler#1", "world")
    rx, yaw, rz = tuple(rel.orientation)
    assert rx == pytest.approx(0.0, abs=1e-9) and rz == pytest.approx(0.0, abs=1e-9)
    assert yaw / (360.0 / SIDES) == pytest.approx(round(yaw / (360.0 / SIDES)), abs=1e-6)
    for key in ("j1_coupler#1", "cycloidal_drive#1", "j1_link#1"):                     # the arm above keeps its pose
        assert not P.is_turned(key)
    # base_link's frame turned with the base: the base where it was in B; X_B the base's -X turned, square to N
    b = datum.base_frame()
    unturned = datum.frame((0.0, datum.BASE_BOTTOM_Y, 0.0), datum.U, (-1.0, 0.0, 0.0))   # B had the base turned not
    assert _close(_matrix(b.inverse() * P.location("base#1", "world")), _matrix(unturned.inverse()), tol=1e-9)
    drive_axis = tuple(row[0] for row in P.OCCURRENCES["j1_coupler#1"]["world"]["matrix_3x4"])   # its +X: the pitch axes
    assert abs(sum(a * c for a, c in zip(datum.BASE_FORWARD, drive_axis, strict=True))) < 1e-8
    assert datum.BASE_FORWARD[0] < -0.99 and datum.BASE_FORWARD[1] == 0.0


def test_the_links_carry_what_lies_beyond_them():
    _check_links_carry_what_lies_beyond(UPPER_ARM.DEFAULT.slab.elbow_x, FOREARM.DEFAULT.web.wrist_x, _wrist_end_d(),
                                        arm_slide(UPPER_ARM.DEFAULT), FOREARM.DEFAULT.elbow_offset, -FOREARM.WEB_DROP,
                                        FOREARM.DEFAULT.elbow_inset, WRIST.DEFAULT.pitch_inset)


def test_shifted_links_keep_the_records_consistent(monkeypatch):
    """Shorter links (any lengths), a slid elbow end and a wrist roll axis moved off the plate: each moves what lies
    beyond it, a module's children follow it, the rest stays."""
    along = {"j1_link": -40.0, "j2_link": 40.0, "wrist_roll_drive": -20.0, "j1_coupler": P.SHIFTS[3].along_x,   # the yoke's kept
             "forearm_roll_drive": 0.0, "wrist_flange": 0.0}
    across = {"j1_link": 25.0, "j2_link": 0.0, "wrist_roll_drive": 15.0, "j1_coupler": 0.0, "forearm_roll_drive": 30.0,
              "wrist_flange": 0.0}
    normal = {"j1_link": 0.0, "j2_link": -5.0, "wrist_roll_drive": -10.0, "j1_coupler": 0.0, "forearm_roll_drive": -3.0,
              "wrist_flange": 7.0}
    before = {key: P.location(key, "world") for key in ("base#1", "j1_link#1", "cycloidal_drive#1")}
    monkeypatch.setattr(P, "SHIFTS", tuple(replace(s, along_x=along[s.link], across_y=across[s.link], normal_z=normal[s.link])
                                           for s in P.SHIFTS))
    _check_links_carry_what_lies_beyond(UPPER_ARM.LEGACY.slab.elbow_x - 40.0, FOREARM.LEGACY.web.wrist_x + 40.0, (-20.0, 15.0, -10.0),
                                        25.0, 30.0, -5.0, 3.0, 7.0)
    _check_world_equals_parent_world_times_rel()
    for key, loc in before.items():
        assert _close(_matrix(P.location(key, "world")), _matrix(loc), tol=1e-9), key


def test_assembly_tables_claim_every_part_key_exactly_once():
    used = [key for _, _, key in arm.OCCURRENCES if key not in arm.MODULE_KEYS]
    assert sorted(used) == sorted(P.keys(kind="part"))
    assert not set(P.RETIRED) & set(used), "a retired occurrence is back in a table"
    assert [key for _, _, key in arm.OCCURRENCES if key in arm.MODULE_KEYS] == ["cycloidal_drive#1", "forearm_roll_drive#1", "wrist_roll_drive#1", "gripper#1"]
    assert all(P.OCCURRENCES[key]["parent"] is None for _, _, key in arm.OCCURRENCES)
    for name, _, key in arm.OCCURRENCES:
        assert P.OCCURRENCES[key]["part"] == name, f"{key} is not a {name} occurrence"


def test_duplicate_parts_have_unique_labels():
    for rows in (arm.OCCURRENCES, gripper.OCCURRENCES, cycloidal_drive.OCCURRENCES, forearm_roll_drive.OCCURRENCES,
                 wrist_roll_drive.OCCURRENCES):
        labels = [name if role is None else f"{name}:{role}" for name, role, _ in rows]
        assert len(labels) == len(set(labels)), f"duplicate labels: {labels}"


def test_designed_module_records_the_cycloidal_drive():
    """The drive's SolidWorks node is a designed module: pose from SolidWorks (verbatim the
    former skipped[0]), contents from assemblies/cycloidal_drive.py."""
    o = P.OCCURRENCES["cycloidal_drive#1"]
    assert o["kind"] == "module" and o["designed"] is True and o["parent"] is None and o["path"] == "1.3"
    assert o["part"] == "cycloidal_drive" and o["label_in_monolith"] == "New_cyloidal_assembly"
    assert o["source"] == "assemblies/cycloidal_drive.py"
    assert o["world"]["position"] == [1.844381, 85.010435, 31.446506]
    assert o["world"]["rotation_xyz_deg"] == [-180.0, -3.694455, 180.0]
    assert o["rel"] == o["world"]
    sw = o["solidworks"]
    assert (sw["leaves"], sw["solids"], sw["solid_volume"]) == (15, 38, 674390.543)
    assert sw["world_bbox_min"] == [-71.78, 15.01, -35.683] and sw["world_bbox_size"] == [143.382, 140.0, 116.393]
    assert "solids" not in o and "solid_volume" not in o     # totals come from the module build, not SolidWorks
    assert "cycloidal_drive" not in {s["label"] for s in P.DATA["skipped"]}


def test_skipped_nodes_are_the_dropped_products():
    """A SolidWorks node the design dropped (lib/reference.py SKIPPED_PRODUCTS - the link caps since 2026-09-25, the
    SolidWorks gripper since 2026-11-07) is no occurrence: its pose stays under `skipped`
    (tools/reference/mount_placements.py's merge mode moved them there, as an extraction would write them - the
    gripper whole, its 19 parts its leaves)."""
    skipped = P.DATA["skipped"]
    assert [s["label"] for s in skipped] == ["brack_for_hand_cmap", "Gripper_Mechanism_Gripper_Mechanism", "cap_1_joint_2_8726",
                                             "cap_of_joint_2_piece_2_8526", "first_joint_cap_8726"]
    assert [s["path"] for s in skipped] == ["1.11", "1.14", "1.15", "1.16", "1.17"]
    assert [(s["leaves"], s["solids"]) for s in skipped] == [(1, 1), (19, 23), (1, 1), (1, 1), (1, 1)]
    assert all(s["reason"] == R.SKIPPED_LABELS[s["label"]] for s in skipped)
    assert not {o["label_in_monolith"] for o in P.DATA["occurrences"]} & set(R.SKIPPED_LABELS)
    for s in skipped:
        assert _close(_matrix(P.to_location(s["rel"])), s["rel"]["matrix_3x4"]) and s["rel"] == s["world"]   # top-level nodes
