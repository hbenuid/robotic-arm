"""Locks on lib/params.py - add one whenever a shared dimension is introduced."""
import json
import math
import pathlib

from lib import params as p

MANIFEST = json.loads((pathlib.Path(__file__).resolve().parent.parent / "reference" / "manifest.json").read_text())["parts"]


def test_units():
    assert p.IN == 25.4
    assert 0 < p.NUDGE < 0.1


def test_gt2_belt_drive():
    assert p.GT2_PITCH == 2.0
    assert (p.GT2_PULLEY_90T_TEETH, p.GT2_PULLEY_20T_TEETH) == (90, 20)
    assert math.isclose(p.GT2_RATIO, 4.5)
    assert p.GT2_PULLEY_120T_TEETH == 120 and math.isclose(p.BASE_YAW_RATIO, 6.0)   # the base_yaw belt: 120T on the 20T
    # the elbow: its motor's 5:1 gearbox, then the belt - a 90T on the 20T on the gearbox's shaft
    assert p.EG17_G5.ratio == 5.0 and math.isclose(p.ELBOW_RATIO, p.EG17_G5.ratio * p.GT2_RATIO) and math.isclose(p.ELBOW_RATIO, 22.5)
    assert math.isclose(p.GT2_PULLEY_90T_PITCH_DIA, 90 * 2 / math.pi)
    # the printed 90T pulley's outer diameter must sit just under its pitch diameter + tooth
    assert p.GT2_PULLEY_90T_PITCH_DIA < MANIFEST["gt2_pulley_90t"]["bbox_size"][0] < p.GT2_PULLEY_90T_PITCH_DIA + 3


def test_gt2_groove():
    # the tooth form (lib/pulley/teeth.py): the fillet smallest, the blend between the bottom and the flank it joins, the
    # flank's centre on the land a fifth of the pitch angle across the groove's centreline (0.8 deg on the 90T), the
    # bottom as deep as the belt's tooth
    assert p.GT2_TIP_R < p.GT2_GROOVE_R < p.GT2_BLEND_R < p.GT2_FLANK_R
    assert p.GT2_FLANK_ANGLE == 360.0 / 5.0
    assert math.isclose(p.flank_offset(90), p.pulley_od(90) / 2.0 * math.sin(math.radians(0.8)))
    assert p.GT2_GROOVE_R < p.GT2_TOOTH_DEPTH < 2.0 * p.GT2_GROOVE_R


def test_gt2_idler():
    # the seller's drawing (lib/belts.py); the belt runs in the channel, on the seat, under the flanges' rims
    assert (p.GT2_IDLER_BORE, p.GT2_IDLER_SEAT_DIA, p.GT2_IDLER_FLANGE_DIA) == (5.0, 12.1, 18.0)
    assert (p.GT2_IDLER_CHANNEL_W, p.GT2_IDLER_WIDTH) == (7.0, 9.0)
    assert p.GT2_BELT_W < p.GT2_IDLER_CHANNEL_W < p.GT2_IDLER_WIDTH
    assert p.GT2_IDLER_BORE < p.GT2_IDLER_SEAT_DIA < p.GT2_IDLER_FLANGE_DIA
    size = MANIFEST["gt2_idler_20t"]["bbox_size"]
    for got, want in zip(size, (p.GT2_IDLER_FLANGE_DIA, p.GT2_IDLER_FLANGE_DIA, p.GT2_IDLER_WIDTH), strict=True):
        assert math.isclose(got, want, abs_tol=0.05)


def test_pancake_envelope_tracks_reference():
    size = MANIFEST["nema17_pancake"]["bbox_size"]
    assert math.isclose(p.PANCAKE_BODY_W, size[0], abs_tol=0.05)
    assert math.isclose(p.PANCAKE_BODY_D, size[1], abs_tol=0.05)
    assert math.isclose(p.PANCAKE_BODY_H, size[2], abs_tol=0.05)
    assert p.PANCAKE_BODY_W < p.NEMA17_FACE + 0.5
    assert p.PANCAKE_MASS_G > 0


def test_belt_motor_and_mks_board_track_reference():
    """The 40 mm kit motor + its MKS SERVO42D board (parts/joints/): envelopes at the split vendor files' bboxes,
    the stack behind a mounting face, and the mounts the SolidWorks links carry (lib/mounts.py)."""
    from lib.datum import BASE_BOTTOM_Y

    motor, board = MANIFEST["nema17_40mm"], MANIFEST["mks_servo42d"]
    assert motor["bbox_size"] == [p.NEMA17_40_BODY_W, p.NEMA17_40_BODY_W + p.NEMA17_40_CONNECTOR_D,
                                  p.NEMA17_40_BODY_LEN + p.NEMA17_40_REAR_STUB_LEN + 22.0]
    assert motor["bbox_min"] == [-p.NEMA17_40_BODY_W / 2, -(p.NEMA17_40_BODY_W / 2 + p.NEMA17_40_CONNECTOR_D),
                                 -(p.NEMA17_40_BODY_LEN + p.NEMA17_40_REAR_STUB_LEN)]
    assert p.NEMA17_40_CONNECTOR_Z0 == -p.NEMA17_40_BODY_LEN and p.NEMA17_40_CONNECTOR_Z0 < p.NEMA17_40_CONNECTOR_Z1 < 0
    assert board["bbox_size"] == [p.MKS_SERVO42D_W, p.MKS_SERVO42D_W, p.MKS_SERVO42D_STACK + p.MKS_SERVO42D_SCREW_REACH]
    assert board["bbox_min"] == [-p.MKS_SERVO42D_W / 2, -p.MKS_SERVO42D_W / 2, -p.MKS_SERVO42D_STACK]
    assert math.isclose(p.MKS_SERVO42D_STACK, 14.1) and p.MKS_SERVO42D_SCREW_REACH < p.NEMA17_40_BODY_LEN
    assert p.NEMA17_40_MASS_G > 0 and p.MKS_SERVO42D_MASS_G > 0
    # the base_yaw motor is the 48 mm one, hanging under the motor mount's 5 mm plate: motor + board (62.1) end
    # BASE_MOTOR_TABLE_CLEAR above the base's bottom face - the face sits under them
    stack = p.CYCLOIDAL_MOTOR_BODY_LEN + p.MKS_SERVO42D_STACK                 # 62.1
    assert math.isclose((p.BASE_MOTOR_PATTERN_CENTRE[1] - stack) - BASE_BOTTOM_Y, p.BASE_MOTOR_TABLE_CLEAR, abs_tol=0.05)
    assert p.BASE_MOTOR_TABLE_CLEAR > 0.0
    # the wrist_pitch motor on round holes WRIST_MOTOR_CENTRES from the wrist, nearer than the stock wrist belt's own
    # centre distance - its idler takes up the rest (tests/forearm/test_wrist_idler.py) -, its body clear of the forearm
    # roll's flange wall's screw heads and of the wrist boss (its connector sideways)
    from lib.belts import GT2_PULLEY_20T_TEETH, GT2_PULLEY_90T_TEETH, STANDARD_2GT_LENGTHS, closed_belt_length
    from lib.forearm import DEFAULT as FOREARM
    wrist_x, boss_r = FOREARM.web.wrist_x, FOREARM.boss.dia / 2.0
    assert FOREARM.slide_range is None and FOREARM.slot is None and FOREARM.holes is not None
    assert p.J2_MOTOR_X == wrist_x + p.WRIST_MOTOR_CENTRES and p.WRIST_MOTOR_CENTRES == 80.0
    assert closed_belt_length(p.WRIST_MOTOR_CENTRES, GT2_PULLEY_90T_TEETH, GT2_PULLEY_20T_TEETH) < p.WRIST_BELT_LENGTH
    # every belt is a stock length (lib/belts.py STANDARD_2GT_LENGTHS: what the belts are bought as)
    from lib.base.params import YAW_BELT
    for belt in (YAW_BELT, p.ELBOW_BELT_LENGTH, p.FOREARM_ROLL_BELT_LENGTH, p.WRIST_BELT_LENGTH):
        assert belt in STANDARD_2GT_LENGTHS, belt
    # the body FOREARM_MOTOR_WALL_CLEAR or more off the wall screws' heads, clear of the boss
    assert p.J2_MOTOR_X + p.NEMA17_40_BODY_W / 2 + p.M4_SHCS.head_h + p.FOREARM_MOTOR_WALL_CLEAR <= p.FOREARM_WALL_X[0] + 1e-9
    assert p.WRIST_BELT_LENGTH == 280
    assert p.J2_MOTOR_X - p.NEMA17_40_BODY_W / 2 >= wrist_x + boss_r
    assert p.FOREARM_WALL_X[0] < p.FOREARM_WALL_X[1] < 0 and p.FOREARM_ROLL_AXIS_Z == 42.0 - 17.0
    assert p.J2_MOTOR_WEB_FACE_Z > 0 and p.J1_MOTOR_PAD_FACE_Y == 16.5   # the elbow motor's face: the web across its hole
    assert math.isclose(p.J1_ARM_SLIDE, 29.5)                            # the slab's underside on the shell's hub end
    lo, hi = p.ELBOW_PITCH_LIMITS_DEG
    assert lo == -47.0 and hi == 144.0                                   # the roll frame comes within 1 mm of the elbow motor's board past
    #                                                                      the lower; the wrist motor's board's plug room reaches the base past the upper
    assert 0.0 < p.ELBOW_GRIPPER_FREE_DEG < hi                           # the gripper can reach the upper arm only past it
    assert p.WRIST_PITCH_LIMITS_DEG == (-150.0, 36.5)                    # the gripper on the wrist's outer side: the long range bends it down;
    #                                                                      the upper keeps the back panel 1 mm off the wrist motor's board
    assert p.ELBOW_ROLL_OFFSET == 74.0 and p.FOREARM_ROLL_BELT_LENGTH == 280   # the elbow offset: the roll drive's centre distance, its stock belt round its idler
    assert closed_belt_length(p.ELBOW_ROLL_OFFSET, GT2_PULLEY_90T_TEETH, GT2_PULLEY_20T_TEETH) < p.FOREARM_ROLL_BELT_LENGTH
    assert p.FOREARM_ROLL_MOTOR_XY == (0.0, -p.ELBOW_ROLL_OFFSET)                                      # the roll motor on the elbow axis



def test_servo57d_finished_motor_tracks_reference():
    """The NEMA 23 + MKS SERVO57D finished motor (parts/joints/mks_servo57d_76mm): its envelope at the trimmed vendor
    file's bbox - the square off the shaft's axis by the export's offset, the board behind the body, the shaft in front
    of the mounting face - and a NEMA 23 interface that holds together (tools/reference/trim_mks_servo57d.py checks
    each value on the export's faces)."""
    entry = MANIFEST["mks_servo57d_76mm"]
    (dx, dy), w = p.MKS_SERVO57D_BODY_OFFSET, p.MKS_SERVO57D_W
    want_min = [dx - w / 2, dy - w / 2, -(p.MKS_SERVO57D_BODY_LEN + p.MKS_SERVO57D_STACK)]
    want_size = [w, w, p.MKS_SERVO57D_BODY_LEN + p.MKS_SERVO57D_STACK + p.MKS_SERVO57D_SHAFT_LEN]
    for got, want in zip(entry["bbox_min"] + entry["bbox_size"], want_min + want_size, strict=True):
        assert math.isclose(got, want, abs_tol=0.001)
    assert math.hypot(dx, dy) < 0.1                                           # modelling slop, not a design offset
    assert p.MKS_SERVO57D_SHAFT_FLAT < p.MKS_SERVO57D_SHAFT_DIA < p.MKS_SERVO57D_PILOT_DIA < p.MKS_SERVO57D_BOLT_SP
    assert p.MKS_SERVO57D_BOLT_SP / 2 + p.MKS_SERVO57D_BOLT_DIA / 2 < w / 2   # the holes inside the flange
    assert p.MKS_SERVO57D_PILOT_H < p.MKS_SERVO57D_SHAFT_LEN - p.MKS_SERVO57D_SHAFT_FLAT_LEN   # the flat clear of the pilot
    assert p.MKS_SERVO57D_MASS_G > 0


def test_mg996r_fits_its_reference_envelope():
    size = sorted(MANIFEST["mg996r_servo"]["bbox_size"])
    assert p.MG996R_BODY_W <= size[0] + 0.5
    assert p.MG996R_BODY_L <= size[1] + 0.5
    assert p.MG996R_TAB_L <= size[2] + 1.5
    assert p.MG996R_MASS_G > 0


def test_ky003_hall_sensor_matches_the_listings():
    """The KY-003 module (lib/sensors.py, parts/joints/ky003_hall_sensor): the chip + the board + the pins along X and
    the pins' tails + the board + the header's housing along Z make the listings' 29 x 15 x 7 module, which the
    accepted reference is; the three leads fit the chip and clear the mounting holes, the pins fit the housing, the
    hall element sits inside the chip's body."""
    length = p.KY003_LEAD_OUT + p.A3144_BODY_H + p.KY003_BOARD_L + p.KY003_PIN_OUT
    height = p.KY003_PIN_TAIL + p.KY003_BOARD_T + p.KY003_HEADER_H
    for got, listed in zip((length, p.KY003_BOARD_W, height), (29.0, 15.0, 7.0), strict=True):
        assert abs(got - listed) <= 0.5
    size = MANIFEST["ky003_hall_sensor"]["bbox_size"]
    assert all(math.isclose(a, b, abs_tol=1e-3) for a, b in zip(size, (length, p.KY003_BOARD_W, height), strict=True))
    lead_edge = (p.KY003_PINS - 1) / 2 * p.A3144_LEAD_PITCH + p.A3144_LEAD_W / 2
    assert lead_edge < p.A3144_BODY_W / 2
    assert lead_edge < p.KY003_BOARD_W / 2 - p.KY003_HOLE_INSET - p.KY003_HOLE_DIA / 2    # the leads pass between the holes
    assert (p.KY003_PINS - 1) * p.KY003_PIN_PITCH + p.KY003_PIN_W < p.KY003_PINS * p.KY003_PIN_PITCH
    x, y, z = p.ky003_hall_point()
    assert -(p.KY003_LEAD_OUT + p.A3144_BODY_H) < x < -p.KY003_LEAD_OUT and abs(y) < 1e-9
    assert p.KY003_BOARD_T < z < p.KY003_BOARD_T + p.A3144_BODY_T
    assert p.KY003_MASS_G > 0


# --- cycloidal drive interface (lib/cycloidal re-exported through lib/params.py) --------------------
def test_cycloidal_interface():
    from lib.cycloidal import DEFAULT_CONFIG, LEGACY_CONFIG

    # the shell turns (ShellParams): the ring pins' count, the port's lobes
    assert p.CYCLOIDAL_RATIO == 21 and LEGACY_CONFIG.ratio == 20 and DEFAULT_CONFIG.shell is not None
    assert p.CYCLOIDAL_HOUSING_OD == 129.2
    assert p.CYCLOIDAL_STACK_DEPTH == 61.0 and p.CYCLOIDAL_SHELL_ENDS_Z == (-13.0, 61.0)
    assert p.CYCLOIDAL_ARM_ZONE_Z == (9.0, 39.0)    # the plates' inner faces: the middle of the discs (24) between
    assert p.CYCLOIDAL_MOTOR_BODY_LEN == 48.0
    assert p.CYCLOIDAL_HUB_OD == 70.55
    assert p.CYCLOIDAL_HUB_PROUD == 1.5 and p.CYCLOIDAL_HUB_FACE_Z == 62.5 and p.CYCLOIDAL_SLEEVE_END_Z == -26.5
    assert p.CYCLOIDAL_SLEEVE_BOLT_COUNT == 3
    assert (p.CYCLOIDAL_HUB_BOLT_CIRCLE, p.CYCLOIDAL_HUB_BOLT_COUNT) == (50.0, 4)
    assert (p.CYCLOIDAL_HUB_BOLT_ANGLE_OFFSET_DEG, p.CYCLOIDAL_HUB_BOLT_DIA) == (45.0, 4.0)
    assert (p.CYCLOIDAL_SHELL_BOLT_CIRCLE, p.CYCLOIDAL_SHELL_BOLT_COUNT) == (117.0, 6)
    assert p.ELBOW_BELT_LENGTH == 280


def test_cycloidal_config_agrees_with_nema17_constants():
    from lib.cycloidal import DEFAULT_CONFIG as cfg

    assert cfg.motor.body_width == p.NEMA17_FACE
    assert cfg.motor.bolt_pattern_square == p.NEMA17_BOLT_SP
    assert cfg.motor.pilot_dia == p.NEMA17_PILOT_DIA
    assert cfg.motor.shaft_dia == p.NEMA17_SHAFT_DIA


def test_cycloidal_stack_positions():
    """The module layout (assemblies/cycloidal_drive.py) - the drive repo's assembly.py numbers for the gear stack, the
    turning shell's mirrored ends: the 6814s (the hub's past its flange, the other behind the motor plate), the ring
    pins across both pin rings, the bolts end to end, the hub to the yoke's leg."""
    from lib.cycloidal import DEFAULT_CONFIG, stack_positions

    got = stack_positions(DEFAULT_CONFIG)
    expected = {
        "x_disc1": 1.5, "x_disc2": -1.5, "z_motor_plate": 0.0, "z_shell_ring": 0.0, "z_motor": 0.0, "z_mks_board": -48.0,
        "z_eccentric_shaft": 0.0, "z_ring_gear_body": 9.0, "z_disc1": 13.0, "z_disc2": 25.0, "z_6814_1": 48.0, "z_6814_2": -10.0,
        "z_hub": 39.0, "z_625": 39.0, "z_ring_pins": 4.0, "z_output_pins": 4.0, "z_support_pin": 24.0,
        "z_motor_bolts": -5.0, "z_housing_bolts": -13.0, "z_housing_nuts": 57.3, "hub_top": 62.5,
    }
    assert got.keys() == expected.keys()
    for key, value in expected.items():
        assert math.isclose(got[key], value, abs_tol=1e-9), key


def test_cycloidal_derived_numbers():
    from lib.cycloidal import DEFAULT_CONFIG as cfg
    from lib.cycloidal import LEGACY_CONFIG as port
    from lib.cycloidal import (
        hex_circumdiameter,
        hub_flange,
        hub_height,
        motor_bolt_counterbore_depth,
        ring_pin_engagement,
        ring_pin_hole_depth,
        ring_pin_hole_dia,
    )

    assert port.stack_up.bore_zone == 28.0 and port.stack_up.ring_gear_body_height == 51.0
    assert cfg.stack_up.bore_zone == 39.0              # the turning shell's: the gear's 26 + the clearance + the hub's flange
    assert cfg.stack_up.ring_gear_body_height == 52.0   # the turning shell's body (j1_link's): the motor plate's face to the hub end
    assert hub_flange(cfg) == 9.0 and hub_flange(port) == 0.0
    assert math.isclose(cfg.housing.lip_bore_dia, 86.15)
    assert math.isclose(cfg.shaft.bridge_flange_od, 23.15) and math.isclose(port.shaft.bridge_flange_od, 23.10)
    assert math.isclose(ring_pin_hole_dia(cfg), 4.20)
    assert ring_pin_engagement(cfg) == 5.0 and ring_pin_engagement(port) == 3.5 and ring_pin_hole_depth(port) == 31.5
    assert motor_bolt_counterbore_depth(cfg) == 3.0
    assert hub_height(cfg) == 23.5 and hub_height(port) == 28.0   # the flange, the 6814's grip, the lip, onto the yoke
    assert math.isclose(hex_circumdiameter(7.2), 8.3138, abs_tol=1e-3)
    assert cfg.gear.disc2_phase_deg == -9.0


def test_cycloidal_steel_masses_track_volumes():
    assert math.isclose(p.CYCLOIDAL_RING_PINS_MASS_G, 82.9, abs_tol=0.1)    # 21x 4 x 40
    assert math.isclose(p.CYCLOIDAL_OUTPUT_PINS_MASS_G, 17.8, abs_tol=0.1)
    assert math.isclose(p.CYCLOIDAL_SUPPORT_PIN_MASS_G, 3.1, abs_tol=0.1)
    assert math.isclose(p.CYCLOIDAL_HOUSING_BOLTS_MASS_G, 48.7, abs_tol=0.1)   # 6x M4 x 70
    assert math.isclose(p.CYCLOIDAL_HOUSING_NUTS_MASS_G, 6.4, abs_tol=0.1)
    assert math.isclose(p.CYCLOIDAL_MOTOR_BOLTS_MASS_G, 4.3, abs_tol=0.1)
    for mass in (p.CYCLOIDAL_MOTOR_MASS_G, p.BEARING_6003_MASS_G, p.BEARING_6814_MASS_G, p.BEARING_625_MASS_G):
        assert mass > 0


def test_cycloidal_dead_params_gone():
    from lib.cycloidal import DEFAULT_CONFIG as cfg

    for group, name in (
        (cfg.profile, "spline_tolerance"), (cfg.tolerances, "bearing_inner_shaft_sub"),
        (cfg.tolerances, "sliding_clearance_add"), (cfg.housing, "wall_thickness"),
        (cfg.housing, "motor_plate_wall"), (cfg.bearings, "ecc_qty"), (cfg.bearings, "inp_qty"),
    ):
        assert not hasattr(group, name), name


def test_the_elbow_flange_repeats_the_retired_coupler():
    """The forearm roll drive's elbow flange (its own part on the block) took the elbow coupler's place
    (lib/coupler/params.py, the part retired): it repeats the coupler's stub, its journal (carried up: the post) and the 90T's bolt circle at the elbow, and DEFAULT's
    inner-ring shoulder and longer stub - DEFAULT adds exactly those two things to the SolidWorks part. The stub is
    the 0.20 journal's measured press (lib/bearings.py BEARING_6806_JOURNAL), where the coupler's was the bore."""
    from dataclasses import replace

    from lib.coupler import DEFAULT as COUPLER
    from lib.coupler import LEGACY
    from lib.forearm import DEFAULT as FOREARM

    d = FOREARM.drive
    assert (d.post_dia, d.pulley_bolt_r) == (LEGACY.journal_dia, LEGACY.pulley_bolt_r) and LEGACY.stub_dia == p.BEARING_6806_BORE
    assert d.stub_dia == p.BEARING_6806_JOURNAL
    assert LEGACY.step is None and COUPLER.step is not None and COUPLER.step[0] == d.step_dia
    assert math.isclose(d.step_x[1] - d.step_x[0], COUPLER.step[1] - COUPLER.journal_y1, abs_tol=1e-9)
    assert math.isclose(d.stub_x[1] - d.stub_x[0], COUPLER.stub_y1 - COUPLER.step[1], abs_tol=1e-9)
    assert replace(COUPLER, step=None, stub_y1=LEGACY.stub_y1) == LEGACY
    assert COUPLER.stub_y1 == LEGACY.stub_y1 + p.PULLEY_SEAT_SHIFT


def test_the_6806_pair_fits_every_belt_joint_bore():
    """lib/bearings.py against the three bores it goes in (base_yaw, elbow_pitch, wrist_pitch) and the stubs in it:
    every seat takes the OD and is at least a bearing deep each side of the lip, every lip clears the inner rings,
    every stub is a 0.20 journal's measured press in it (the retired coupler's was the bore) and every shoulder bears on
    the inner ring only."""
    from lib.base import DEFAULT as BASE
    from lib.coupler import DEFAULT as COUPLER
    from lib.forearm import DEFAULT as FOREARM
    from lib.upper_arm import DEFAULT as UPPER_ARM
    from lib.yaw_coupler import DEFAULT as YAW_COUPLER

    bore, od, width, shoulder = p.BEARING_6806_BORE, p.BEARING_6806_OD, p.BEARING_6806_WIDTH, p.BEARING_6806_SHOULDER_DIA
    assert bore < shoulder < od and p.BEARING_6806_MASS_G > 0
    assert COUPLER.stub_dia == bore and FOREARM.drive.stub_dia == YAW_COUPLER.hub.stub_dia == p.BEARING_6806_JOURNAL > bore
    assert COUPLER.step is not None and COUPLER.step[0] == FOREARM.drive.step_dia == shoulder
    e, w, b, c = UPPER_ARM.elbow, FOREARM.web, FOREARM.boss, BASE.bore
    seats = [(e.bore_dia, e.lip_y[1], e.recess_y), (e.seat_dia, e.y0, e.lip_y[0]),              # j1_link: upper, lower
             (b.seat_dia, b.lip_z[1], b.seat_z1), (b.seat_dia, w.z0, b.lip_z[0]),               # j2_link
             (c.upper_dia, c.lip_y[1], BASE.cap.ring_top_y), (c.lower_dia, BASE.cap.boss_y0, c.lip_y[0])]   # base
    for dia, lo, hi in seats:
        assert dia >= od and hi - lo >= width - 1e-9, (dia, lo, hi)   # the base's lower seat exactly a bearing deep
    for lip in (e.lip_dia, b.lip_dia, c.lip_dia):
        assert shoulder + 2.0 < lip < od


def test_the_base_stands_on_the_couplers_cone_and_a_foot():
    """lib/base/params.py: j1_coupler's disc and the base's walls are one cone (BASE_R, BASE_DRAFT - the coupler
    imports them from the base); the foot's numbers (FootParams; tests/base/test_foot.py measures the build)."""
    from lib.base import DEFAULT as BASE
    from lib.base import LEGACY
    from lib.base import params as B
    from lib.yaw_coupler import params as Y

    assert (Y.BASE_R, Y.BASE_DRAFT) == (B.BASE_R, B.BASE_DRAFT) == (58.0, 12.0 / 63.0)
    assert BASE.shell.draft == B.BASE_DRAFT and math.isclose(BASE.shell.r, 58.07619, abs_tol=1e-6)
    assert LEGACY.shell.draft == 0.0 and LEGACY.foot is None
    f = BASE.foot
    assert (f.r, f.t, f.flare_r, f.flare_h, f.hole_r, f.spot_dia, f.side_hole_x) == (100.0, 6.0, 95.5, 24.0, 92.5, 11.0, 43.0)
    assert f.hole_dia == p.M5_CLEAR and f.hole_deg == (112.5, 157.5, 202.5, 247.5)
