"""tools/bom.py - the print list and the buy list come from the assembly tables and the one make/buy
label (parts.bought(): COTS = True). Fast: metadata only, no geometry, no CAD kernel."""
import parts
from assemblies import arm, cycloidal_drive, forearm_roll_drive, gripper, wrist_roll_drive
from lib import reference as R
from lib.cycloidal import DEFAULT_CONFIG as CFG
from lib.params import LAYER_H, LAYER_H_FINE
from tools import bom


def test_every_part_is_counted_once_per_occurrence():
    counts = bom.part_counts()
    leaves = (len(arm.OCCURRENCES) - len(arm.MODULES) + len(gripper.OCCURRENCES) + len(cycloidal_drive.OCCURRENCES)
              + len(forearm_roll_drive.OCCURRENCES) + len(wrist_roll_drive.OCCURRENCES))
    assert sum(counts.values()) == leaves == 172
    assert set(counts) == set(parts.names()) - set(parts.unplaced()), "a part under parts/ that no assembly places (or the reverse)"
    assert not set(counts) & set(parts.unplaced()), "a placed part still declares UNPLACED - drop it (and its EXTRAS row)"
    assert sum(bom.part_counts("gripper").values()) == len(gripper.OCCURRENCES)
    assert sum(bom.part_counts("cycloidal_drive").values()) == len(cycloidal_drive.OCCURRENCES)
    assert sum(bom.part_counts("forearm_roll_drive").values()) == len(forearm_roll_drive.OCCURRENCES)
    assert sum(bom.part_counts("wrist_roll_drive").values()) == len(wrist_roll_drive.OCCURRENCES)


def test_the_two_lists_partition_the_parts_by_the_cots_flag():
    printed, bought = bom.print_rows(), bom.buy_rows()
    assert {r["part"] for r in printed} | {r["part"] for r in bought} == set(parts.names()) - set(parts.unplaced())
    assert not {r["part"] for r in printed} & {r["part"] for r in bought}
    assert {r["part"] for r in bought} == (set(R.COTS) | {n for n in R.NO_REFERENCE if parts.bought(n)}) - set(parts.unplaced())
    assert (len(printed), sum(r["qty"] for r in printed)) == (43, 45)
    assert (len(bought), sum(bom.part_counts()[r["part"]] for r in bought)) == (94, 127)
    assert {r["state"] for r in printed} <= {"wrapper", "parametric", "designed", "native", "measured", "no reference"}
    assert {r["part"] for r in printed if r["state"] == "no reference"} == {n for n in R.NO_REFERENCE if not parts.bought(n)}
    assert {r["part"] for r in printed if r["state"] == "designed"} == set(R.DESIGNED) - set(parts.unplaced())
    assert {r["part"] for r in printed if r["state"] == "native"} == set(R.NATIVE)


def test_the_print_list_gives_each_part_its_layer_height():
    """Every printed part prints at LAYER_H but the gears, the cycloidal discs and the timing pulleys, whose modules
    declare FINE_LAYERS: at LAYER_H_FINE (parts/AGENTS.md "Printed vs. bought"). Only a printed part declares it."""
    fine = {n for n in parts.names() if parts.fine_layers(n)}
    assert fine == {"gripper_pinion", "gripper_rack", "cycloidal_disc_1", "cycloidal_disc_2", "gt2_pulley_90t",
                    "gt2_pulley_90t_wrist", "gt2_pulley_120t", "forearm_roll_pulley", "wrist_roll_pulley"}
    assert not [n for n in fine if parts.bought(n)], "a purchased part declares FINE_LAYERS"
    layers = {r["part"]: r["layer_mm"] for r in bom.print_rows()}
    assert {n for n, h in layers.items() if h == LAYER_H_FINE} == fine
    assert {n for n, h in layers.items() if h == LAYER_H} == set(layers) - fine
    assert LAYER_H_FINE < LAYER_H


def test_drive_buy_list_matches_the_drive_config():
    pieces = {r["part"]: r["pieces"] for r in bom.buy_rows("cycloidal_drive")}
    assert set(pieces) == set(R.CYCLOIDAL_COTS) | {"mks_servo42d"}   # the kit's board rides the drive motor (parts/joints/)
    assert pieces == {
        "bearing_6003": 2, "bearing_6814": CFG.bearings.out_qty, "bearing_625": 1, "nema17_48mm": 1, "mks_servo42d": 1,
        "cycloidal_ring_pins": CFG.gear.num_ring_pins, "cycloidal_output_pins": CFG.disc.output_pin_count,
        "cycloidal_shaft_support_pin": 1, "cycloidal_motor_bolts": 4,
        "cycloidal_housing_bolts": CFG.housing.bolt_count, "cycloidal_housing_nuts": CFG.housing.bolt_count,
    }
    assert {r["part"] for r in bom.print_rows("cycloidal_drive")} == set(R.DESIGNED) | {"cycloidal_shell_ring"}
    assert [r["part"] for r in bom.buy_rows("cycloidal_drive") if r["geometry"] == "vendor"] == ["bearing_625", "mks_servo42d", "nema17_48mm"]


def test_roll_drive_lists_follow_its_rows():
    pieces = {r["part"]: r["pieces"] for r in bom.buy_rows("forearm_roll_drive")}
    assert pieces == {"bearing_6806": 2, "nema17_40mm": 1, "mks_servo42d": 1, "gt2_pulley_20t": 1, "forearm_roll_belt": 1,
                      "roll_motor_screws": 4,                                              # the motor's 4x M3 into the plate
                      "roll_clamp_screws": 4, "roll_clamp_nuts": 4,                        # the rotor clamp, through the wall
                      "gt2_idler_20t": 1, "roll_idler_screw": 1, "roll_idler_nut": 1,   # the belt's tensioner
                      "roll_back_magnets": 8,                                              # the back panel's 4 pairs
                      "ky003_hall_sensor": 1, "roll_home_magnet": 1,                       # the home sensor behind the shaft
                      "roll_home_board_screws": 2, "roll_home_board_nuts": 2}
    assert parts.load("roll_clamp_screws").PURCHASE_SPEC.startswith("M4 x 50 socket head cap screw")
    assert parts.load("roll_back_magnets").PURCHASE_SPEC == "3 x 2 mm N52 NdFeB disc magnet"
    states = {r["part"]: r["state"] for r in bom.print_rows("forearm_roll_drive")}
    assert states == {"forearm_roll_block": "native", "elbow_flange": "no reference", "forearm_roll_shaft": "native",
                      "forearm_roll_pulley": "no reference", "forearm_roll_back_panel": "no reference",
                      "roll_home_carrier": "no reference", "roll_idler_spacer": "no reference"}
    assert set(R.NATIVE) - {"base_motor_mount"} == {"forearm_roll_block", "forearm_roll_shaft"}
    assert [r["geometry"] for r in bom.buy_rows("forearm_roll_drive") if r["part"] == "bearing_6806"] == ["envelope"]
    # every fastener of the drive is modelled - the motor's, the rotor clamp's, the forearm wall's: no EXTRAS row
    assert not [spec for owner, spec, _, _ in bom.EXTRAS if owner == "forearm_roll_drive"]


def test_wrist_roll_drive_lists_follow_its_rows():
    pieces = {r["part"]: r["pieces"] for r in bom.buy_rows("wrist_roll_drive")}
    assert pieces == {"bearing_6806": 2, "nema17_pancake": 1, "mks_servo42d": 1, "gt2_pulley_20t": 1, "wrist_roll_belt": 1,   # no idler yet
                      "wrist_roll_motor_screws": 4,                                                 # the pancake's 4x M3 into the plate
                      "wrist_roll_clamp_screws": 4, "wrist_roll_clamp_nuts": 4,                     # the rotor clamp
                      "wrist_roll_connector_screws": 4, "wrist_roll_connector_nuts": 4,             # the gripper's connector on its face
                      "wrist_back_magnets": 8,                                                      # the back panel's 4 pairs
                      "ky003_hall_sensor": 1, "wrist_roll_home_magnet": 1,                          # the home sensor beside the pulley
                      "wrist_roll_home_board_screws": 2, "wrist_roll_home_board_nuts": 2}
    assert parts.load("wrist_back_magnets").PURCHASE_SPEC == "3 x 2 mm N52 NdFeB disc magnet"
    for part, spec in (("wrist_roll_motor_screws", "M3 x 8"), ("wrist_roll_clamp_screws", "M3 x 35"),
                       ("wrist_roll_connector_screws", "M3 x 10")):
        assert parts.load(part).PURCHASE_SPEC == f"{spec} socket head cap screw (ISO 4762)", part
    states = {r["part"]: r["state"] for r in bom.print_rows("wrist_roll_drive")}
    assert states == {"wrist_roll_pulley": "no reference", "wrist_roll_shaft": "no reference",   # its frame is wrist_link
                      "wrist_back_panel": "no reference", "wrist_roll_home_fin": "no reference"}
    # every fastener of the drive is modelled: no EXTRAS row
    assert not [spec for owner, spec, _, _ in bom.EXTRAS if owner == "wrist_roll_drive"]


def test_gripper_lists_follow_its_rows():
    """The servo, each rack's 2 M3 + nuts on both racks, the tab screws' and the cage's 4 M3 + nuts, and the servo's own
    horn screw (in its bag: on the list with its note); its printed parts; every fastener modelled - no EXTRAS row."""
    pieces = {r["part"]: r["pieces"] for r in bom.buy_rows("gripper")}
    assert pieces == {"mg996r_servo": 1, "gripper_rack_screws": 4, "gripper_rack_nuts": 4, "gripper_tab_screws": 4,
                      "gripper_tab_nuts": 4, "gripper_cage_screws": 4, "gripper_cage_nuts": 4, "gripper_horn_screw": 1}
    for part, spec in (("gripper_rack_screws", "M3 x 15"), ("gripper_tab_screws", "M3 x 12"), ("gripper_cage_screws", "M3 x 8")):
        assert parts.load(part).PURCHASE_SPEC == f"{spec} socket head cap screw (ISO 4762)", part
    assert "nothing to buy" in parts.load("gripper_horn_screw").PURCHASE_NOTE
    states = {r["part"]: r["state"] for r in bom.print_rows("gripper")}
    assert states == {"gripper_j3_connector": "parametric", "gripper_cage": "no reference", "gripper_base": "measured",
                      "gripper_pinion": "measured", "gripper_rack": "measured", "gripper_jaw": "measured"}
    assert not bom.extra_rows("gripper")


def test_the_belt_joints_take_a_6806_pair_each():
    """base_yaw, elbow_pitch, wrist_pitch: two 6806-2RS each (lib/mounts.py BEARING_MOUNTS), and the forearm and the
    wrist roll's pairs (assemblies/forearm_roll_drive.py, wrist_roll_drive.py), no vendor model."""
    row = next(r for r in bom.buy_rows() if r["part"] == "bearing_6806")
    assert (row["pieces"], row["geometry"]) == (10, "envelope")
    assert row["order"].startswith("6806-2RS (61806)") and row["order"].endswith("30 x 42 x 7")


def test_the_driven_pulleys_take_their_m4_screws_and_nuts():
    """Each belt joint's driven pulley (the elbow's and the wrist's 90T, the base_yaw 120T) is clamped by 4x M4 + nuts
    (lib/mounts.py FASTENER_MOUNTS): modelled pattern parts on the
    buy list, no vendor model - no longer EXTRAS rows."""
    rows = {r["part"]: r for r in bom.buy_rows() if r["part"].endswith(("_pulley_screws", "_pulley_nuts"))}
    assert set(rows) == {"elbow_pulley_screws", "elbow_pulley_nuts", "wrist_pulley_screws", "wrist_pulley_nuts",
                         "yaw_pulley_screws", "yaw_pulley_nuts"}
    assert all((r["pieces"], r["geometry"]) == (4, "envelope") for r in rows.values())
    assert rows["elbow_pulley_screws"]["order"].startswith("M4 x 35 socket head cap screw")   # on through the elbow flange
    assert rows["wrist_pulley_screws"]["order"] == rows["elbow_pulley_screws"]["order"]   # the elbow's, uncut: its own 90T
    assert rows["yaw_pulley_screws"]["order"].startswith("M4 x 30 socket head cap screw")
    assert all(rows[n]["order"] == "M4 hex nut (ISO 4032)" for n in ("elbow_pulley_nuts", "wrist_pulley_nuts", "yaw_pulley_nuts"))
    driven = {r["part"]: r["qty"] for r in bom.print_rows() if r["part"] in ("gt2_pulley_90t", "gt2_pulley_90t_wrist", "gt2_pulley_120t")}
    assert driven == {"gt2_pulley_90t": 1, "gt2_pulley_90t_wrist": 1, "gt2_pulley_120t": 1}
    assert sum(driven.values()) == len(rows) // 2   # a pulley per bolted joint
    assert not any("M4" in spec for owner, spec, _, _ in bom.EXTRAS if owner == "forearm_roll_drive")


def test_the_base_motor_mount_takes_its_m4_screws_and_nuts():
    """The base's bolt-on motor mount is held to the base by 4x M4 SHCS + nuts (lib/mounts.py BASE_MOUNTS): the mount
    on the print list (native), the screws and nuts on the buy list, no vendor model - no EXTRAS row."""
    assert [r["state"] for r in bom.print_rows() if r["part"] == "base_motor_mount"] == ["native"]
    rows = {r["part"]: r for r in bom.buy_rows() if r["part"].startswith("base_motor_mount_")}
    assert set(rows) == {"base_motor_mount_screws", "base_motor_mount_nuts"}
    assert all((r["pieces"], r["geometry"]) == (4, "envelope") for r in rows.values())
    assert rows["base_motor_mount_screws"]["order"].startswith("M4 x 12 socket head cap screw (ISO 4762)")
    assert rows["base_motor_mount_nuts"]["order"].startswith("M4 hex nut (ISO 4032)")


def test_the_motors_take_their_m3_screws():
    """The elbow motor is held on its gearbox's input plate by 4x M3 x 8 (lib/mounts.py MOTOR_SCREW_MOUNTS: the 4 that ship
    with the gearbox), the gearbox down on the web across j1_link's motor hole by 4x M4 x 12; the wrist-pitch motor on
    j2_link's web by the drive motor's screw 2 mm longer (the web flush with the slab's underside), the roll motor on the
    roll frame's thinner plate by M3 x 8 (the roll drive's row), the base_yaw motor under the motor mount's plate and its
    pad by M3 x 8 too; each an order line of its own: a modelled pattern part on the buy list, no vendor model - no
    EXTRAS row."""
    for part, spec in (("elbow_motor_screws", "M3 x 8"), ("elbow_gearbox_screws", "M4 x 12"), ("wrist_motor_screws", "M3 x 12"),
                       ("roll_motor_screws", "M3 x 8"), ("yaw_motor_screws", "M3 x 8"), ("wrist_roll_motor_screws", "M3 x 8")):
        rows = [r for r in bom.buy_rows() if r["part"] == part]
        assert [(r["pieces"], r["geometry"]) for r in rows] == [(4, "envelope")], part
        assert rows[0]["order"].startswith(f"{spec} socket head cap screw (ISO 4762)"), part
    drive = [r for r in bom.buy_rows("cycloidal_drive") if r["part"] == "cycloidal_motor_bolts"]
    assert [r["order"].split(" - ")[0] for r in drive] == ["M3 x 10 socket head cap screw (ISO 4762)"]
    assert not any(spec.startswith("M3") and ("elbow motor" in spec or "wrist-pitch motor" in spec or "wrist motor" in spec)
                   for owner, spec, _, _ in bom.EXTRAS if owner is None)


def test_the_fork_takes_its_m4_screws_and_nuts():
    """The drive is held in j1_coupler's fork by M4 SHCS + nuts (lib/mounts.py FORK_MOUNTS): the hub's 4 to the hub leg,
    the motor leg's foot's 2 to the disc, its ring's 3 to the sleeve - modelled pattern parts of the arm on the buy list,
    no vendor model - no longer EXTRAS rows (the drive's own list keeps none of them either)."""
    rows = {r["part"]: r for r in bom.buy_rows() if r["part"].startswith("fork_")}
    assert {n: (r["pieces"], r["geometry"]) for n, r in rows.items()} == {
        "fork_hub_screws": (4, "envelope"), "fork_hub_nuts": (4, "envelope"), "fork_foot_screws": (2, "envelope"),
        "fork_foot_nuts": (2, "envelope"), "fork_sleeve_screws": (3, "envelope"), "fork_sleeve_nuts": (3, "envelope")}
    for kind, length in (("hub", 30), ("foot", 8), ("sleeve", 16)):
        assert rows[f"fork_{kind}_screws"]["order"].startswith(f"M4 x {length} socket head cap screw (ISO 4762)")
        assert rows[f"fork_{kind}_nuts"]["order"].startswith("M4 hex nut (ISO 4032)")
    assert not any(r["part"].startswith("fork_") for r in bom.buy_rows("cycloidal_drive"))
    assert not any("M4" in spec for _, spec, _, _ in bom.EXTRAS)


def test_extras_are_well_formed_and_scoped_to_a_module():
    assert bom.EXTRAS, "the grease is purchased but not modelled - keep it listed"
    for owner, spec, pieces, why in bom.EXTRAS:
        assert owner is None or owner in arm.MODULES
        assert isinstance(spec, str) and spec.strip() and isinstance(why, str) and why.strip()
        assert isinstance(pieces, int) and pieces >= 1
    assert len(bom.extra_rows()) == len(bom.EXTRAS)
    assert all(r["module"] == "cycloidal_drive" for r in bom.extra_rows("cycloidal_drive"))
    assert not bom.extra_rows("gripper")   # its screws and nuts modelled (tests/gripper/test_fasteners.py)


def test_cli_prints_the_three_lists(capsys):
    assert bom.main(["--module", "cycloidal_drive", "--md"]) == 0
    out = capsys.readouterr().out
    assert "## PRINT - 6 parts" in out and "## BUY - 11 parts, 49 pieces" in out and "## BUY, NOT MODELLED" in out
