"""Single source of truth for the shared dimensions of the robotic-arm CAD.

Every constant carries a provenance tag (one tag may head a block) or is derived from tagged ones:
  [MEASURE]   verify with calipers on real hardware
  [DATASHEET] manufacturer spec sheet
  [DESIGN]    our chosen value (free to tune)
  [REFERENCE] read off the SolidWorks reference geometry (reference/*.step, see
              reference/manifest.json) - replace with a designed value when the
              part is converted to parametric build123d
  [ESTIMATE]  placeholder until measured / looked up

Units: millimetres and grams. Datum: the SolidWorks capture frame of reference/placements.json
- **+Y is up** (the J1 axis), the arm extends toward -X, Z is the pitch-axis direction. Each part
keeps its SolidWorks part-file frame until it is converted (see AGENTS.md). The URDF's REP-103
base frame (Z up, X forward) is lib/datum.py base_frame() (robot/frames.py builds the kinematics on
it); assemblies/arm.py EMITS the arm in that frame (arm_from_w() - cad's viewer and snapshots are
Z-up), the placements themselves stay in the capture frame. `lib/` never imports `parts/`.
"""
import math

# --- Units / print globals ----------------------------------------------------
# IN and NUDGE are defined in lib/units.py (a leaf module: lib/cycloidal/ needs NUDGE and this
# module imports lib/cycloidal/params.py below - it must not import back up) and re-exported here.
from lib.units import IN, NUDGE  # noqa: F401

PETG_DENSITY = 1.27e-3  # [DESIGN] g/mm^3 - printed-part mass estimates
LAYER_H = 0.20          # [DESIGN] mm - the layer height every printed part prints at (tools/bom.py's print list) ...
LAYER_H_FINE = 0.16     # [DESIGN] mm - ... but a gear, a cycloidal disc or a timing pulley, whose module declares
#                         FINE_LAYERS = True (parts.fine_layers()): smoother tooth and lobe flanks. A seat printed
#                         upright gains little from it - its diameter lies in the layer plane (parts/AGENTS.md
#                         "Printed vs. bought")

# --- Fasteners - lib/fasteners.py (a leaf: the sizes, the clearance holes, the plain screw / nut builders) ----
from lib.fasteners import (  # noqa: E402, F401
    M2_CLEAR, M2_NUT, M2_SHCS, M3_CLEAR, M3_NUT, M3_PAN, M3_PITCH, M3_SHCS, M4_CLEAR, M4_NUT, M4_PITCH, M4_SHCS,
    M5_CLEAR, M5_NUT, M5_PITCH, M5_SHCS, nut_volume, pan_volume, shcs_volume,
)

# --- Belt drive (GT2) - lib/belts.py (a leaf: lib/forearm/ imports it directly) ------------------
from lib.belts import (  # noqa: E402, F401
    GT2_BELT_BACK, GT2_BELT_MASS_G_PER_M, GT2_BELT_THICKNESS, GT2_BELT_W, GT2_BLEND_R, GT2_FLANK_ANGLE, GT2_FLANK_R, GT2_GROOVE_R, GT2_IDLER_BORE, GT2_IDLER_CHANNEL_W,
    GT2_IDLER_FLANGE_DIA, GT2_IDLER_SEAT_DIA, GT2_IDLER_WIDTH, GT2_PITCH, GT2_PLD,
    GT2_PULLEY_20T_TEETH, GT2_PULLEY_90T_BOLT_R, GT2_PULLEY_90T_FACE_Y, GT2_PULLEY_90T_HEAD_SEAT, GT2_PULLEY_90T_PITCH_DIA, GT2_PULLEY_90T_WRIST_HEAD_SEAT,
    GT2_PULLEY_90T_TEETH, GT2_PULLEY_120T_TEETH, GT2_RATIO, GT2_TIP_R, GT2_TOOTH_DEPTH, STANDARD_2GT_LENGTHS, flank_offset, pulley_90t_bolt_points,
    pulley_od,
)
# --- The belt joints' bearings + the base_yaw thrust bearing - lib/bearings.py (a leaf: lib/base/, lib/coupler/, lib/forearm/, lib/yaw_coupler/ import it)
from lib.bearings import (  # noqa: E402, F401
    BEARING_6806_BORE, BEARING_6806_JOURNAL, BEARING_6806_JOURNAL_FINE, BEARING_6806_MASS_G, BEARING_6806_OD, BEARING_6806_SHOULDER_DIA,
    BEARING_6806_WIDTH, PULLEY_SEAT_SHIFT, THRUST_BORE, THRUST_CAGE_MASS_G, THRUST_CAGE_WIDTH, THRUST_OD, THRUST_STACK,
    THRUST_WASHER_MASS_G, THRUST_WASHER_WIDTH,
)

# --- Gripper hardware ---------------------------------------------------------
# MG996R standard servo (parts/gripper/mg996r_servo). [DATASHEET] TowerPro MG996R; verify on the unit in hand.
MG996R_BODY_L = 40.7            # [DATASHEET] body length (along the mounting tabs)
MG996R_BODY_W = 19.7            # [DATASHEET] body width
MG996R_BODY_H = 42.9            # [DATASHEET] body height incl. output boss, excl. horn
MG996R_TAB_L = 54.5             # [DATASHEET] overall length over the mounting tabs
MG996R_MOUNT_HOLE_SP = 49.5     # [DATASHEET] mounting-hole spacing along the tabs
MG996R_MOUNT_HOLE_SP_W = 10.0   # [DATASHEET] mounting-hole spacing across the tabs
MG996R_MASS_G = 55.0            # [DATASHEET]

# --- Motors - lib/motors.py (a leaf: the NEMA 17 interface, the pancake, the 40 mm kit motor + its MKS
# SERVO42D board, the NEMA 23 + SERVO57D finished motor; lib/forearm/ imports it directly) -----------------
from lib.motors import (  # noqa: E402, F401
    EG17_G5, EG17_G5_MASS_G, GearboxParams, MKS_PLUG_ROOM, MKS_SERVO42D_BOARD_STACK, MKS_SERVO42D_HEADERS, MKS_SERVO42D_MASS_G, MKS_SERVO42D_SCREW_REACH,
    MKS_SERVO42D_STACK, MKS_SERVO42D_STANDOFF, MKS_SERVO42D_W,
    MKS_SERVO57D_BODY_LEN, MKS_SERVO57D_BODY_OFFSET, MKS_SERVO57D_BOLT_DIA, MKS_SERVO57D_BOLT_SP, MKS_SERVO57D_MASS_G,
    MKS_SERVO57D_PILOT_DIA, MKS_SERVO57D_PILOT_H, MKS_SERVO57D_SHAFT_DIA, MKS_SERVO57D_SHAFT_FLAT, MKS_SERVO57D_SHAFT_FLAT_LEN,
    MKS_SERVO57D_SHAFT_LEN, MKS_SERVO57D_STACK, MKS_SERVO57D_W,
    MOTOR_40, NEMA17_40_BODY_LEN, NEMA17_40_BODY_W, NEMA17_40_CONNECTOR_D, NEMA17_40_CONNECTOR_W,
    NEMA17_40_CONNECTOR_Z0, NEMA17_40_CONNECTOR_Z1, NEMA17_40_MASS_G, NEMA17_40_REAR_STUB_DIA, NEMA17_40_REAR_STUB_LEN,
    NEMA17_BOLT_SP, NEMA17_FACE, NEMA17_PILOT_DIA, NEMA17_SHAFT_DIA, PANCAKE_BODY_D, PANCAKE_BODY_H, PANCAKE_BODY_W,
    PANCAKE_MASS_G,
)

# --- Sensors - lib/sensors.py (a leaf: the KY-003 hall module, the joints' endstop / home sensor) -----------------
from lib.sensors import (  # noqa: E402, F401
    A3144_BODY_H, A3144_BODY_T, A3144_BODY_W, A3144_HALL_DEPTH, A3144_LEAD_PITCH, A3144_LEAD_T, A3144_LEAD_W,
    KY003_BOARD_L, KY003_BOARD_T, KY003_BOARD_W, KY003_HEADER_H, KY003_HOLE_DIA, KY003_HOLE_INSET, KY003_LEAD_BEND_X,
    KY003_LEAD_OUT, KY003_LEAD_TAIL, KY003_MASS_G, KY003_PIN_OUT, KY003_PIN_PITCH, KY003_PIN_TAIL, KY003_PIN_W,
    KY003_PINS, A3144_OPERATE_MT, HOME_MAGNET_DIA, HOME_MAGNET_T, NDFEB_N52_BR_T, disc_magnet_bz,
    ky003_hall_point, switch_half_width,
)

# The mounts (host-part frames, mm): where the pads sit in the SolidWorks links. base_yaw takes the 48 mm motor
# (parts/cycloidal/nema17_48mm, the drive's), elbow_pitch / wrist_pitch the 40 mm one. The base is parametric
# (lib/base/params.py BaseConfig - a leaf like the links'): its motor seat - on the base's bolt-on motor mount
# (parts/base/base_motor_mount), in the base's part frame - comes from its DEFAULT configuration.
from lib.base.params import BOARD_CLEAR as _BOARD_CLEAR  # noqa: E402
from lib.base.params import DEFAULT as _BASE  # noqa: E402
from lib.base.layout import motor_face_y as _motor_face_y  # noqa: E402
from lib.base.layout import motor_screw_y as _motor_screw_y  # noqa: E402

BASE_MOTOR_PATTERN_CENTRE = (_BASE.motor.centre[0], _motor_face_y(_BASE), _BASE.motor.centre[1])   # (122.0, -46.9, 0.084) [DESIGN] the motor mount: 4x M3 on 31 x 31 down through the 5 mm plate and its 2 mm pad (round holes, counterbored from the top), on the pad's -Y face; x YAW_MOTOR_X, the belt's idler taking up the rest
BASE_MOTOR_TABLE_CLEAR = _BOARD_CLEAR   # [DESIGN] 3.0 - the 48 mm motor + board (48 + 14.1 under the pad) end this far
#                                          ABOVE the base's bottom face (lib/base/params.py: the face sits under them)
YAW_MOTOR_SCREW_Y = _motor_screw_y(_BASE)   # -42.9 the base_yaw motor's 4x M3 (parts/base/yaw_motor_screws): the heads' bearing
#                                             faces, the counterbores' floor head_h under the plate's top (MotorParams.holes)
YAW_MOTOR_SCREW_LEN = round(YAW_MOTOR_SCREW_Y - BASE_MOTOR_PATTERN_CENTRE[1] + _BASE.motor.holes.thread, 6)   # 8 under the head:
#                                             the plate and its pad under the heads and the thread in the motor
BASE_YAW_RATIO = GT2_PULLEY_120T_TEETH / GT2_PULLEY_20T_TEETH   # 6:1 [DESIGN] the base_yaw belt: the 120T (parts/base/gt2_pulley_120t) on the 48 mm motor's 20T
# j1_link and j2_link are parametric (lib/upper_arm/params.py UpperArmConfig, lib/forearm/params.py ForearmConfig -
# leaves like lib/cycloidal/params.py): the motors' pad faces and j2_link's slide come from their DEFAULT configurations.
from lib.upper_arm.layout import arm_slide as _arm_slide  # noqa: E402
from lib.upper_arm.params import DEFAULT as _UPPER_ARM  # noqa: E402
from lib.upper_arm.params import ELBOW_BELT as _ELBOW_BELT  # noqa: E402

J1_ARM_SLIDE = _arm_slide(_UPPER_ARM)              # 29.5 [DESIGN] j1_link: the plate - its elbow end, the arm's slab - slid along +Y (N), its
#                                                    underside onto the shell's hub end (ArmParams)
J1_MOTOR_PAD_FACE_Y = _UPPER_ARM.arm.y_outer       # 16.5 [DESIGN] j1_link: the elbow gearbox's output face, on the web across the motor's hole
#                                                    through the slab (the -N side; ArmParams), the gearbox and the motor on it on +N down the
#                                                    hole, the gearbox's shaft -N; the web's holes about the pad's axis
J1_GEARBOX_SCREW_THREAD = 5.0                      # [DESIGN] the gearbox's 4x M4 (parts/joints/elbow_gearbox_screws) this far into its tapped
#                                                    holes (EG17_G5.bolt_depth deep) ...
J1_GEARBOX_SCREW_LEN = _UPPER_ARM.arm.web_t + J1_GEARBOX_SCREW_THREAD   # 12 ... under the head, through the web (ArmParams.web_t)
J1_MOTOR_SCREW_THREAD = 4.0                        # [DESIGN] how far the drive's rule puts a motor's M3 into its tapped holes
#                                                    (bolt_hole_depth - motor_bolt_thread_margin); the wrist and roll motors' screws keep it
J1_MOTOR_SCREW_LEN = 8.0                           # [DESIGN] the elbow motor's 4x M3 (parts/joints/elbow_motor_screws) under the head: from
#                                                    the gearbox's input plate (EG17_G5.plate_t) into the motor's tapped holes, 3.3 of
#                                                    thread in them - the stock length under the drive's rule's 8.7
J1_MOTOR_20T_HUB_Z = 7.75                          # [DESIGN] the elbow's 20T (lib/mounts.py gt2_pulley_20t_8mm#1): its hub face this far out
#                                                    along the gearbox's shaft from its output face - in the web's bore -, its tooth band
#                                                    (RollDriveParams.t20_hub on) level with the elbow 90T's (tests/test_mounts.py)
ELBOW_BELT_LENGTH = _ELBOW_BELT                    # 280-2GT [DESIGN] the elbow belt (20T on j1_link's motor, 90T at the elbow), round its
#                                                    idler (lib/upper_arm/params.py ElbowIdlerParams)
ELBOW_RATIO = EG17_G5.ratio * GT2_PULLEY_90T_TEETH / GT2_PULLEY_20T_TEETH   # 22.5:1 [DESIGN] two stages: the gearbox on the elbow motor
#                                                    (parts/joints/eg17_g5_gearbox, 5:1), then the elbow belt - the 90T (parts/joints/
#                                                    gt2_pulley_90t) on the 20T on the gearbox's shaft (4.5:1)
from lib.forearm.params import DEFAULT as _FOREARM  # noqa: E402

J2_MOTOR_WEB_FACE_Z = _FOREARM.web.z1              # 6 [DESIGN] j2_link: the web's +Z face (WEB_DROP under the SolidWorks part's 19); the
#                                                    motor bolts through its round holes
WRIST_MOTOR_CENTRES = _FOREARM.motor_x - _FOREARM.web.wrist_x   # 80 [DESIGN] the wrist-pitch motor's axis from the wrist pivot
J2_MOTOR_X = _FOREARM.motor_x                      # -85 [DESIGN] that axis in j2_link's frame (lib/forearm/params.py WRIST_MOTOR_CENTRES)
J2_MOTOR_SCREW_LEN = _FOREARM.web.thickness - _FOREARM.holes.screw.head_h + _FOREARM.holes.thread   # 12 the wrist motor's 4x M3
#                                                    (parts/joints/wrist_motor_screws) under the head: the web under the heads (their
#                                                    counterbores head_h deep - MotorHoleParams) and the thread in the motor
WRIST_BELT_LENGTH = _FOREARM.roll_end.wrist_belt   # 280-2GT [DESIGN] the wrist-pitch belt (90T at the wrist, 20T on the motor), round its
#                                                    idler (lib/forearm/params.py IdlerParams)
J2_BELT_Z = _FOREARM.roll_end.wrist_belt_z         # -12.7 the wrist belt's mid-plane in j2_link's frame (the wrist 90T's band, dropped
#                                                    with the web and the wrist: lib/forearm/params.py WEB_DROP)
# The motors' 20T pulleys (the vendor 20T: its tooth band t20_hub from its hub face) on their shafts, their bands level
# with the driven pulleys' - each belt's plane (lib/mounts.py MOTOR_PULLEY_MOUNTS, tests/test_mounts.py):
from lib.base.params import YAW_BELT_Y  # noqa: E402

J1_BELT_Y = round(J1_MOTOR_PAD_FACE_Y - J1_MOTOR_20T_HUB_Z - _FOREARM.drive.t20_hub, 6)        # -2.2 the elbow belt's plane in j1_link's frame
# The elbow belt's tensioner (lib/upper_arm/params.py ElbowIdlerParams): its stations along N in j1_link's frame
J1_SLAB_UNDERSIDE_Y = round(_UPPER_ARM.elbow.y0 + J1_ARM_SLIDE, 6)                   # 5.5 the slab's underside, the face j1_link prints on
J1_IDLER_Y = round(J1_BELT_Y - GT2_IDLER_WIDTH / 2.0, 6)                             # -6.7 the idler's lower face (level with the belt): the screw's head
J1_IDLER_SPACER_H = round(J1_SLAB_UNDERSIDE_Y - J1_IDLER_Y - GT2_IDLER_WIDTH, 6)     # 3.2 the spacer, the idler's upper face to the underside
J1_IDLER_LEDGE_Y = round(J1_SLAB_UNDERSIDE_Y + _UPPER_ARM.idler.floor, 6)            # 12.0 the nut's seat, the floor of its slot
J2_MOTOR_20T_HUB_Z = round(J2_MOTOR_WEB_FACE_Z - J2_BELT_Z - _FOREARM.drive.t20_hub, 6)        # 7.75 the wrist motor's 20T, from its face
BASE_MOTOR_20T_HUB_Z = round(YAW_BELT_Y - BASE_MOTOR_PATTERN_CENTRE[1] - _FOREARM.drive.t20_hub, 6)   # 4.85 the base_yaw motor's 20T, from its face
# The base_yaw belt's tensioner (lib/base/params.py YawIdlerParams): its stations along Y in the base's frame
from lib.base.layout import yaw_idler_spacer_h as _yaw_idler_spacer_h  # noqa: E402
from lib.base.layout import yaw_idler_y as _yaw_idler_y  # noqa: E402

YAW_IDLER_Y = round(_yaw_idler_y(_BASE), 6)                   # -29.1 the idler's lower face (level with the belt): the spacer's land
YAW_IDLER_SPACER_H = round(_yaw_idler_spacer_h(_BASE), 6)     # 4.3 the spacer, the mount's plate's top to the idler's lower face
YAW_IDLER_NUT_Y = _BASE.plate.y[0]                            # -38.4 the nut's seat: the plate's underside, between the rails
# The forearm roll (lib/forearm/params.py RollEndParams; the rotor's wall on j2_link, the elbow block + shaft in M3):
FOREARM_ROLL_AXIS_Z = _FOREARM.roll_end.axis_z     # 25 [REFERENCE] the roll axis' N-station in j2_link's frame = the wrist centre's (42 - 17)
FOREARM_ROLL_TURN_DEG = _FOREARM.roll_turn_deg     # 180 [DESIGN] the forearm + all beyond it turned about the roll axis from the capture
#                                                    (lib/placements.py TURNS): the wrist-pitch motor on the upper arm's side of it
FOREARM_WALL_X = _FOREARM.roll_end.wall_x          # (-56, -44.75) [DESIGN] the flange wall: wrist face .. elbow face (44.75 from the elbow axis)
FOREARM_WALL_OD = _FOREARM.roll_end.wall_od        # 60 [DESIGN] the flange wall's round outline about the roll axis (on a foot as wide as the web)
FOREARM_MOTOR_WALL_CLEAR = _FOREARM.roll_end.motor_wall_clear   # 1.5 [DESIGN] the wrist motor's body to the wall screws' heads at the slots' wall end
FOREARM_ROLL_BELT_LENGTH = _FOREARM.drive.roll_belt          # 280-2GT [DESIGN] the roll belt (90T ring on the shaft, 20T on the motor, round its idler)
FOREARM_ROLL_MOTOR_XY = (0.0, _FOREARM.drive.motor_y)        # (0, -74) [DESIGN] the roll motor's axis in the module frame: on the elbow axis, the drive's centre distance under the roll axis
ROLL_MOTOR_SCREW_LEN = (_FOREARM.drive.pad_t - _FOREARM.drive.motor_holes.screw.head_h
                        + _FOREARM.drive.motor_holes.thread)   # 8 the roll motor's 4x M3 (parts/joints/roll_motor_screws) under the head: the
#                                                              plate under the heads (their counterbores head_h deep - RollDriveParams pad_t) and the thread in the motor
ELBOW_ROLL_OFFSET = _FOREARM.elbow_offset                    # 74 [DESIGN] the roll axis' distance from the elbow axis (along j2_link's +Y): the roll drive's
#                                                              centre distance (the stock belt round its idler), the roll motor on the elbow axis - the arm's
#                                                              elbow offset (lib/placements.py SHIFTS)
FOREARM_ROLL_RATIO = _FOREARM.drive.ring_teeth / GT2_PULLEY_20T_TEETH   # 4.5:1 [DESIGN] like the other belt joints
# The wrist roll (lib/wrist/params.py WristRollParams; assemblies/wrist_roll_drive.py, docs/wrist_roll.md): the pancake ON
# the wrist-pitch axis, on wrist_link's plate, belted to the roll axis beside it - the forearm roll's pattern
from lib.wrist.params import DEFAULT as _WRIST  # noqa: E402
from lib.gripper.params import DEFAULT as _GRIPPER  # noqa: E402

WRIST_ROLL_BELT_LENGTH = _WRIST.roll.belt           # 158-2GT [DESIGN] the wrist roll belt (the 20T on the pancake, the 40T band on the pulley)
WRIST_ROLL_RATIO = _WRIST.roll.ring_teeth / GT2_PULLEY_20T_TEETH   # 2:1 [DESIGN] motor turns per output turn
WRIST_ROLL_OFFSET = _WRIST.roll.centre_distance     # 48.58 [DESIGN] the roll axis' distance from the pitch axis (along wrist_link's -Y, the
#                                                     outer side: WristRollParams.side): the stock belt's centre distance, the pancake on the
#                                                     pitch axis at its slots' middle - the arm's wrist offset (lib/placements.py SHIFTS; the
#                                                     wrist is no longer spherical)
WRIST_ROLL_AXIS_H = _WRIST.roll.axis_h              # 27 [DESIGN] the roll axis (and the pancake's) over the plate's coupler face: 44 mm off the
#                                                     SolidWorks roll axis (EndFaceParams.axis_z 22, the other side of the plate)

# --- Cycloidal drive (lib/cycloidal/, assemblies/cycloidal_drive.py, docs/cycloidal_drive.md) -----
# The drive's own dimensions live in lib/cycloidal/params.py (DriveConfig, ported from the
# cycloidal_drive repo). These are the interface values the rest of the arm needs, re-exported
# from that config so every number exists exactly once. Drive frame: Z = motor axis, z=0 = the
# motor-plate outer face, +Z toward the output hub; it sits in the arm at placements.json
# "cycloidal_drive#1" and IS the robot's shoulder_pitch joint. Its shell turns (ShellParams): the j1_coupler yoke holds
# the hub and the motor plate's sleeve (robot/frames.py: shoulder_link), j1_link rises off the shell's middle, printed
# with its body (upper_arm_link).
from lib.cycloidal.layout import arm_zone as _arm_zone  # noqa: E402
from lib.cycloidal.layout import shell_ends as _shell_ends  # noqa: E402
from lib.cycloidal.layout import sleeve_end as _sleeve_end  # noqa: E402
from lib.cycloidal.params import DEFAULT_CONFIG as _DRIVE  # noqa: E402

CYCLOIDAL_RATIO = _DRIVE.ratio                                    # 21:1 [DESIGN] the 21 ring pins, the carrier held; the output (the shell) turns with the motor.
#   software/control/src/robotic_arm/config.py's shoulder_pitch carries gear_ratio 1 / 21 (tests/test_robot.py checks);
#   which CAN id its board has is unconfirmed.
CYCLOIDAL_HOUSING_OD = _DRIVE.housing.od                          # 129.2 [DESIGN] the pillar tips; lib/cycloidal/params.py RING_INSET, LUG_WALL
CYCLOIDAL_STACK_DEPTH = _DRIVE.stack_up.total_housing_depth       # 61 [DESIGN] motor-plate outer face -> the shell's hub end
CYCLOIDAL_SHELL_ENDS_Z = _shell_ends(_DRIVE)                      # (-13, 61) [DESIGN] the turning shell's two ends: a lip past each 6814
CYCLOIDAL_ARM_ZONE_Z = _arm_zone(_DRIVE)                          # (9, 39) [DESIGN] the gear's stretch between the two plates: the turning shell's body from its start
CYCLOIDAL_MOTOR_BODY_LEN = _DRIVE.motor.body_length               # 48 [DATASHEET] NEMA 17 body behind the plate (-Z)
CYCLOIDAL_HUB_OD = _DRIVE.output_hub.od                           # 70.55 [MEASURE]
CYCLOIDAL_HUB_PROUD = _DRIVE.output_hub.proud_above_housing       # 1 [DESIGN] hub face past the shell's hub end: on the yoke's leg
CYCLOIDAL_HUB_FACE_Z = CYCLOIDAL_STACK_DEPTH + CYCLOIDAL_HUB_PROUD   # 62 [DESIGN] the hub's face on the yoke's hub-side leg
CYCLOIDAL_SLEEVE_END_Z = _sleeve_end(_DRIVE)                      # -26 [DESIGN] the motor plate's sleeve's end on the yoke's motor-side leg
CYCLOIDAL_SLEEVE_BOLT_COUNT = len(_DRIVE.shell.sleeve_bolt_deg)   # 3 [DESIGN] the yoke's motor leg's radial M4s into nuts in the sleeve's lugs
CYCLOIDAL_HUB_BOLT_CIRCLE = _DRIVE.output_hub.arm_mount_bolt_circle_dia       # 50 [DESIGN] the hub's bolts into the yoke's leg ...
CYCLOIDAL_HUB_BOLT_COUNT = _DRIVE.output_hub.arm_mount_bolt_count             # ... 4x M4 into captive nuts in the hub
CYCLOIDAL_HUB_BOLT_ANGLE_OFFSET_DEG = _DRIVE.output_hub.arm_mount_angle_offset_deg # 45 (between the output pins)
CYCLOIDAL_HUB_BOLT_DIA = _DRIVE.housing.bolt_dia                  # 4 (M4)
CYCLOIDAL_SHELL_BOLT_CIRCLE = _DRIVE.housing.bolt_circle_dia      # 117 [DESIGN] the housing bolts, through the shell end to end ...
CYCLOIDAL_SHELL_BOLT_COUNT = _DRIVE.housing.bolt_count            # ... 6x M4, their nuts in its body (j1_link's)

# Purchased parts of the drive (parts/cycloidal/bearing_*.py, nema17_48mm, cycloidal_*_pins/bolts/nuts).
STEEL_DENSITY = 7.85e-3          # [DATASHEET] g/mm^3 - dowel pins, bolts, nuts
CYCLOIDAL_MOTOR_MASS_G = 400.0   # [DATASHEET] 48 mm-body NEMA 17 (17HS19-2004S1 class); verify on the unit in hand
BEARING_6003_MASS_G = 39.0       # [DATASHEET] 6003-2RS 17x35x10
BEARING_6814_MASS_G = 110.0      # [DATASHEET] 6814-2RS (61814) 70x90x10; verify
BEARING_625_MASS_G = 5.0         # [DATASHEET] 625-2RS 5x16x5


def _cyl_vol(radius, height):
    return math.pi * radius * radius * height


def _hex_vol(across_flats, height):
    r = across_flats / math.cos(math.radians(30)) / 2.0      # circumradius
    return 1.5 * math.sqrt(3) * r * r * height


# [ESTIMATE] simplified-geometry volumes x steel density (the parts are plain cylinders / hex prisms)
CYCLOIDAL_RING_PINS_MASS_G = STEEL_DENSITY * _DRIVE.gear.num_ring_pins * _cyl_vol(_DRIVE.gear.ring_pin_radius, _DRIVE.gear.ring_pin_length)            # 82.9, 21x 4 x 40
CYCLOIDAL_OUTPUT_PINS_MASS_G = STEEL_DENSITY * _DRIVE.disc.output_pin_count * _cyl_vol(_DRIVE.disc.output_pin_dia / 2, _DRIVE.disc.output_pin_length)   # 17.8, 4x
CYCLOIDAL_SUPPORT_PIN_MASS_G = STEEL_DENSITY * _cyl_vol(_DRIVE.shaft.support_pin_dia / 2, _DRIVE.shaft.support_pin_length)                             # 3.1
CYCLOIDAL_HOUSING_BOLTS_MASS_G = STEEL_DENSITY * _DRIVE.housing.bolt_count * (
    _cyl_vol(_DRIVE.housing.bolt_head_dia / 2, _DRIVE.housing.bolt_head_height) + _cyl_vol(_DRIVE.housing.bolt_dia / 2, _DRIVE.housing.bolt_length))    # 48.7, 6x M4x70
CYCLOIDAL_HOUSING_NUTS_MASS_G = STEEL_DENSITY * _DRIVE.housing.bolt_count * _hex_vol(_DRIVE.housing.bolt_nut_af, _DRIVE.housing.bolt_nut_thickness)     # 6.4, 6x M4
CYCLOIDAL_MOTOR_BOLTS_MASS_G = STEEL_DENSITY * 4 * (
    _cyl_vol(_DRIVE.motor.bolt_dia / 2, _DRIVE.motor.motor_bolt_thread_length) + _cyl_vol(_DRIVE.motor.motor_bolt_head_dia / 2, _DRIVE.motor.motor_bolt_head_height))   # 4.3, 4x M3x10

# The pulley bolts of the elbow's and the wrist's 90T and the base_yaw 120T (parts/joints/{elbow,wrist}_pulley_{screws,nuts},
# parts/base/yaw_pulley_{screws,nuts}): the same estimate over their modelled geometry (lib/fasteners.py: the socket and
# the nut's bore taken out)
from lib.yaw_coupler.params import DEFAULT as _YAW_COUPLER  # noqa: E402

_PULLEY_BOLTS = len(pulley_90t_bolt_points())
ELBOW_PULLEY_SCREWS_MASS_G = STEEL_DENSITY * _PULLEY_BOLTS * shcs_volume(M4_SHCS, _FOREARM.drive.pulley_screw_len)   # 18.2, 4x M4x35
WRIST_PULLEY_SCREWS_MASS_G = STEEL_DENSITY * _PULLEY_BOLTS * shcs_volume(M4_SHCS, _WRIST.flange.pulley_screw_len)    # 18.2, 4x M4x35
YAW_PULLEY_SCREWS_MASS_G = STEEL_DENSITY * _PULLEY_BOLTS * shcs_volume(M4_SHCS, _YAW_COUPLER.hub.pulley_screw_len)   # 16.2, 4x M4x30
PULLEY_NUTS_MASS_G = STEEL_DENSITY * _PULLEY_BOLTS * nut_volume(M4_NUT)                                              # 3.0, 4x M4 (each joint)
# the wrist belt's tensioner's axle and its nut (parts/joints/wrist_idler_{screw,nut}; lib/forearm/params.py IdlerParams), likewise
WRIST_IDLER_SCREW_MASS_G = STEEL_DENSITY * shcs_volume(_FOREARM.idler.screw, _FOREARM.idler.screw_len)   # 5.0, M5x20
WRIST_IDLER_NUT_MASS_G = STEEL_DENSITY * nut_volume(_FOREARM.idler.nut)                                   # 1.3, M5
# the split forearm's lap screws and nuts, the wall bracket onto j2_link (parts/joints/wall_bracket_{screws,nuts};
# lib/forearm/params.py WallSplitParams)
_LAP_BOLTS = len(_FOREARM.split.screw_points)
WALL_BRACKET_SCREWS_MASS_G = STEEL_DENSITY * _LAP_BOLTS * shcs_volume(_FOREARM.split.screw, _FOREARM.split.screw_len)   # 2.8, 3x M3x8
WALL_BRACKET_NUTS_MASS_G = STEEL_DENSITY * _LAP_BOLTS * nut_volume(_FOREARM.split.nut)                                   # 1.1, 3x M3
# the roll belt's tensioner's axle and its nut (parts/joints/roll_idler_{screw,nut}; lib/forearm/params.py RollIdlerParams)
ROLL_IDLER_SCREW_MASS_G = STEEL_DENSITY * shcs_volume(_FOREARM.drive.idler.screw, _FOREARM.drive.idler.screw_len)   # 5.0, M5x20
ROLL_IDLER_NUT_MASS_G = STEEL_DENSITY * nut_volume(_FOREARM.drive.idler.nut)                                       # 1.3, M5
# the elbow belt's tensioner's axle and its nut (parts/joints/elbow_idler_{screw,nut}; lib/upper_arm/params.py ElbowIdlerParams)
ELBOW_IDLER_SCREW_MASS_G = STEEL_DENSITY * shcs_volume(_UPPER_ARM.idler.screw, _UPPER_ARM.idler.screw_len)   # 5.8, M5x25
ELBOW_IDLER_NUT_MASS_G = STEEL_DENSITY * nut_volume(_UPPER_ARM.idler.nut)                                    # 1.3, M5
# the base_yaw belt's tensioner's axle and its nut (parts/base/yaw_idler_{screw,nut}; lib/base/params.py YawIdlerParams)
YAW_IDLER_SCREW_MASS_G = STEEL_DENSITY * shcs_volume(_BASE.idler.screw, _BASE.idler.screw_len)   # 5.8, M5x25
YAW_IDLER_NUT_MASS_G = STEEL_DENSITY * nut_volume(_BASE.idler.nut)                              # 1.3, M5

# The base motor mount's screws and nuts (parts/base/base_motor_mount_{screws,nuts}): the same estimate
from lib.base.layout import joint_bolt_points as _joint_bolt_points  # noqa: E402
from lib.base.layout import tower_bolt_points as _tower_bolt_points  # noqa: E402

_JOINT_BOLTS = len(_joint_bolt_points(_BASE))
BASE_MOUNT_SCREWS_MASS_G = STEEL_DENSITY * _JOINT_BOLTS * shcs_volume(_BASE.joint.screw, _BASE.joint.screw_len)   # 10.7, 4x M4x16
BASE_MOUNT_NUTS_MASS_G = STEEL_DENSITY * _JOINT_BOLTS * nut_volume(_BASE.joint.nut)                              # 3.0, 4x M4
# The base's tower's bolts and nuts (parts/base/base_tower_{bolts,nuts}; lib/base/params.py TowerSplitParams): the same estimate
_TOWER_BOLTS = len(_tower_bolt_points(_BASE))
BASE_TOWER_BOLTS_MASS_G = STEEL_DENSITY * _TOWER_BOLTS * shcs_volume(_BASE.split.bolt, _BASE.split.bolt_len)   # 28.3, 7x M4x30
BASE_TOWER_NUTS_MASS_G = STEEL_DENSITY * _TOWER_BOLTS * nut_volume(_BASE.split.nut)                          # 5.3, 7x M4

# The elbow gearbox's screws (parts/joints/elbow_gearbox_screws) and the elbow motor's (parts/joints/elbow_motor_screws,
# the 4 M3 on the NEMA 17 square through the gearbox's input plate): the same estimate
from lib.upper_arm.layout import pad_holes as _pad_holes  # noqa: E402

ELBOW_GEARBOX_SCREWS_MASS_G = STEEL_DENSITY * len(_pad_holes(_UPPER_ARM)) * shcs_volume(_UPPER_ARM.arm.seat_screw, J1_GEARBOX_SCREW_LEN)   # 4x M4x12
ELBOW_MOTOR_SCREWS_MASS_G = STEEL_DENSITY * 4 * shcs_volume(M3_SHCS, J1_MOTOR_SCREW_LEN)   # 4x M3x8
# the wrist motor's (parts/joints/wrist_motor_screws), likewise
from lib.forearm.layout import motor_hole_points as _motor_hole_points  # noqa: E402

WRIST_MOTOR_SCREWS_MASS_G = STEEL_DENSITY * len(_motor_hole_points(_FOREARM)) * shcs_volume(_FOREARM.holes.screw, J2_MOTOR_SCREW_LEN)   # 4.7, 4x M3x12
# the roll motor's (parts/joints/roll_motor_screws), likewise
from lib.forearm.layout import pad_bolt_points as _roll_motor_points  # noqa: E402

ROLL_MOTOR_SCREWS_MASS_G = (STEEL_DENSITY * len(_roll_motor_points(_FOREARM))
                            * shcs_volume(_FOREARM.drive.motor_holes.screw, ROLL_MOTOR_SCREW_LEN))   # 3.8, 4x M3x8
# the roll rotor's clamp - through the forearm wall, the pulley and the shaft (parts/joints/roll_clamp_{screws,nuts};
# lib/forearm/params.py RollDriveParams clamp_*), likewise
from lib.forearm.layout import clamp_points as _roll_clamp_points  # noqa: E402

_ROLL_CLAMP = len(_roll_clamp_points(_FOREARM))
ROLL_CLAMP_SCREWS_MASS_G = STEEL_DENSITY * _ROLL_CLAMP * shcs_volume(_FOREARM.drive.clamp_screw, _FOREARM.drive.clamp_screw_len)   # 24.1, 4x M4x50
ROLL_CLAMP_NUTS_MASS_G = STEEL_DENSITY * _ROLL_CLAMP * nut_volume(_FOREARM.drive.clamp_nut)                                    # 3.0, 4x M4
# the wrist roll's: the pancake's M3 (parts/wrist/wrist_roll_motor_screws) and the rotor's M4 + nuts
# (parts/wrist/wrist_roll_clamp_{screws,nuts}; lib/wrist/params.py WristRollParams), likewise
from lib.wrist.layout import clamp_points as _wrist_clamp_points  # noqa: E402
from lib.wrist.layout import pad_bolt_points as _wrist_pad_points  # noqa: E402

_WRIST_CLAMP = len(_wrist_clamp_points(_WRIST))
WRIST_ROLL_MOTOR_SCREWS_MASS_G = (STEEL_DENSITY * len(_wrist_pad_points(_WRIST))
                                  * shcs_volume(_WRIST.roll.pad_screw, _WRIST.roll.pad_screw_len))                        # 3.8, 4x M3x8
WRIST_ROLL_CLAMP_SCREWS_MASS_G = STEEL_DENSITY * _WRIST_CLAMP * shcs_volume(_WRIST.roll.clamp_screw, _WRIST.roll.clamp_screw_len)   # 18.2, 4x M4x35
WRIST_ROLL_CLAMP_NUTS_MASS_G = STEEL_DENSITY * _WRIST_CLAMP * nut_volume(_WRIST.roll.nut)                                      # 3.0, 4x M4
# the gripper's (parts/gripper/gripper_{rack,tab,cage}_{screws,nuts}, gripper_horn_screw; lib/gripper/params.py
# FastenerParams), likewise - a rack's set is one occurrence each (one per jaw: its 2 screws, its 2 nuts)
from lib.gripper.layout import cage_screw_points as _gripper_cage_points  # noqa: E402
from lib.gripper.layout import rack_screw_points as _gripper_rack_points  # noqa: E402
from lib.gripper.layout import tab_screw_points as _gripper_tab_points  # noqa: E402

_GF = _GRIPPER.fasteners
_G_RACK, _G_TAB, _G_CAGE = len(_gripper_rack_points(_GRIPPER)), len(_gripper_tab_points(_GRIPPER)), len(_gripper_cage_points(_GRIPPER))
GRIPPER_RACK_SCREWS_MASS_G = STEEL_DENSITY * _G_RACK * shcs_volume(_GF.screw, _GF.rack_len)   # 2.7, 2x M3x15 (each jaw)
GRIPPER_RACK_NUTS_MASS_G = STEEL_DENSITY * _G_RACK * nut_volume(_GF.nut)                      # 0.7, 2x M3 (each jaw)
GRIPPER_TAB_SCREWS_MASS_G = STEEL_DENSITY * _G_TAB * shcs_volume(_GF.screw, _GF.tab_len)      # 4.7, 4x M3x12
GRIPPER_TAB_NUTS_MASS_G = STEEL_DENSITY * _G_TAB * nut_volume(_GF.nut)                        # 1.4, 4x M3
GRIPPER_CAGE_SCREWS_MASS_G = STEEL_DENSITY * _G_CAGE * shcs_volume(_GF.screw, _GF.cage_len)   # 3.4, 4x M3x6
GRIPPER_CAGE_NUTS_MASS_G = STEEL_DENSITY * _G_CAGE * nut_volume(_GF.nut)                      # 1.4, 4x M3
GRIPPER_HORN_SCREW_MASS_G = STEEL_DENSITY * pan_volume(_GF.horn, _GF.horn_len)                # 0.8, M3x6 pan head
# the roll frame's back panel's magnets (parts/joints/roll_back_magnets; lib/forearm/params.py BackPanelParams): plain
# discs, a pair at each point, x NdFeB's density
NDFEB_DENSITY = 7.5e-3   # [DATASHEET] g/mm^3 - sintered NdFeB magnets
_BACK = _FOREARM.drive.back
ROLL_BACK_MAGNETS_MASS_G = NDFEB_DENSITY * 2 * len(_BACK.magnet_points) * _cyl_vol(_BACK.magnet_dia / 2.0, _BACK.magnet_t)   # 0.85, 8x 3 x 2
# the wrist frame's back panel's magnets (parts/wrist/wrist_back_magnets; lib/wrist/params.py WristBackPanelParams), likewise
_WBACK = _WRIST.roll.back
WRIST_BACK_MAGNETS_MASS_G = NDFEB_DENSITY * 2 * len(_WBACK.magnet_points) * _cyl_vol(_WBACK.magnet_dia / 2.0, _WBACK.magnet_t)   # 0.85, 8x 3 x 2
# the base_yaw home magnet (parts/base/yaw_home_magnet; lib/sensors.py HOME_MAGNET_*): one plain disc, likewise
YAW_HOME_MAGNET_MASS_G = NDFEB_DENSITY * _cyl_vol(HOME_MAGNET_DIA / 2.0, HOME_MAGNET_T)   # 0.42, Ø6 x 2
# the base_yaw home sensor's bracket's fasteners (parts/base/yaw_home_{screws,nuts,board_screws,board_nuts};
# lib/base/params.py YawHomeParams), steel as above
_HOME = _BASE.home
YAW_HOME_SCREWS_MASS_G = STEEL_DENSITY * len(_HOME.screw_points) * shcs_volume(_HOME.screw, _HOME.screw_len)              # 2.1, 2x M3x10
YAW_HOME_NUTS_MASS_G = STEEL_DENSITY * len(_HOME.screw_points) * nut_volume(_HOME.nut)                                    # 0.7, 2x M3
YAW_HOME_BOARD_SCREWS_MASS_G = STEEL_DENSITY * 2 * shcs_volume(_HOME.board_screw, _HOME.board_screw_len)                  # 0.7, 2x M2x8
YAW_HOME_BOARD_NUTS_MASS_G = STEEL_DENSITY * 2 * nut_volume(_HOME.board_nut)                                              # 0.3, 2x M2
# the shoulder_pitch home sensor's (lib/yaw_coupler/params.py HomeTrayParams): its magnet glued on a pillar of the drive's
# shell (parts/base/shoulder_home_magnet, the same disc) and the board's M2s and nuts on the tray, likewise
_SHOME = _YAW_COUPLER.home
SHOULDER_HOME_MAGNET_MASS_G = NDFEB_DENSITY * _cyl_vol(HOME_MAGNET_DIA / 2.0, HOME_MAGNET_T)                               # 0.42, Ø6 x 2
SHOULDER_HOME_BOARD_SCREWS_MASS_G = STEEL_DENSITY * 2 * shcs_volume(_SHOME.board_screw, _SHOME.board_screw_len)            # 0.5, 2x M2x6
SHOULDER_HOME_BOARD_NUTS_MASS_G = STEEL_DENSITY * 2 * nut_volume(_SHOME.board_nut)                                         # 0.3, 2x M2
# the elbow_pitch home sensor's (lib/upper_arm/params.py ElbowHomeParams): its magnet glued on the elbow 90T's outer face
# (parts/joints/elbow_home_magnet, the same disc) and the board's M2s and nuts on the clip, likewise
_EHOME = _UPPER_ARM.home
ELBOW_HOME_MAGNET_MASS_G = NDFEB_DENSITY * _cyl_vol(_EHOME.magnet_dia / 2.0, _EHOME.magnet_t)                               # 0.42, Ø6 x 2
ELBOW_HOME_BOARD_SCREWS_MASS_G = STEEL_DENSITY * 2 * shcs_volume(_EHOME.board_screw, _EHOME.board_screw_len)               # 0.5, 2x M2x6
ELBOW_HOME_BOARD_NUTS_MASS_G = STEEL_DENSITY * 2 * nut_volume(_EHOME.board_nut)                                            # 0.3, 2x M2
# the wrist_pitch home sensor's (lib/forearm/params.py WristHomeParams): its magnet glued on the wrist 90T's outer face
# (parts/joints/wrist_home_magnet, the same disc) and the board's M2s and nuts on the clip, likewise
_WHOME = _FOREARM.home
WRIST_HOME_MAGNET_MASS_G = NDFEB_DENSITY * _cyl_vol(_WHOME.magnet_dia / 2.0, _WHOME.magnet_t)                               # 0.42, Ø6 x 2
WRIST_HOME_BOARD_SCREWS_MASS_G = STEEL_DENSITY * 2 * shcs_volume(_WHOME.board_screw, _WHOME.board_screw_len)               # 0.5, 2x M2x6
WRIST_HOME_BOARD_NUTS_MASS_G = STEEL_DENSITY * 2 * nut_volume(_WHOME.board_nut)                                            # 0.3, 2x M2
# the forearm_roll home sensor's (lib/forearm/params.py RollHomeParams): its magnet pressed into the roll shaft's rear face
# (parts/joints/roll_home_magnet, the same disc) and the board's M2s and nuts on the carrier, likewise
_RHOME = _FOREARM.drive.home
ROLL_HOME_MAGNET_MASS_G = NDFEB_DENSITY * _cyl_vol(_RHOME.magnet_dia / 2.0, _RHOME.magnet_t)                                # 0.42, Ø6 x 2
ROLL_HOME_BOARD_SCREWS_MASS_G = STEEL_DENSITY * 2 * shcs_volume(_RHOME.board_screw, _RHOME.board_screw_len)                # 0.5, 2x M2x6
ROLL_HOME_BOARD_NUTS_MASS_G = STEEL_DENSITY * 2 * nut_volume(_RHOME.board_nut)                                             # 0.3, 2x M2
# the wrist_roll home sensor's (lib/wrist/params.py WristRollHomeParams): its magnet glued on the roll pulley face's rim
# (parts/wrist/wrist_roll_home_magnet, the same disc) and the board's M2s and nuts on its fin, likewise
_WRHOME = _WRIST.roll.home
WRIST_ROLL_HOME_MAGNET_MASS_G = NDFEB_DENSITY * _cyl_vol(_WRHOME.magnet_dia / 2.0, _WRHOME.magnet_t)                        # 0.42, Ø6 x 2
WRIST_ROLL_HOME_BOARD_SCREWS_MASS_G = STEEL_DENSITY * 2 * shcs_volume(_WRHOME.board_screw, _WRHOME.board_screw_len)        # 0.5, 2x M2x4
WRIST_ROLL_HOME_BOARD_NUTS_MASS_G = STEEL_DENSITY * 2 * nut_volume(_WRHOME.board_nut)                                      # 0.3, 2x M2
# the base_yaw motor's (parts/base/yaw_motor_screws), likewise
from lib.base.layout import motor_holes as _base_motor_holes  # noqa: E402

YAW_MOTOR_SCREWS_MASS_G = (STEEL_DENSITY * len(_base_motor_holes(_BASE))
                           * shcs_volume(_BASE.motor.holes.screw, YAW_MOTOR_SCREW_LEN))   # 3.8, 4x M3x8

# The j1_coupler fork's screws and nuts (parts/base/fork_{hub,foot,sleeve}_{screws,nuts}; lib/yaw_coupler/params.py
# ForkParams): the same estimate - the hub's to the hub leg, the motor leg's foot's to the disc, its ring's to the sleeve
from lib.yaw_coupler.layout import fork_motor_bolts as _fork_motor_bolts  # noqa: E402

_FORK, _FORK_FOOT_BOLTS = _YAW_COUPLER.fork, len(_fork_motor_bolts(_YAW_COUPLER))
FORK_HUB_SCREWS_MASS_G = STEEL_DENSITY * CYCLOIDAL_HUB_BOLT_COUNT * shcs_volume(M4_SHCS, _FORK.hub_screw_len)          # 16.2, 4x M4x30
FORK_HUB_NUTS_MASS_G = STEEL_DENSITY * CYCLOIDAL_HUB_BOLT_COUNT * nut_volume(M4_NUT)                                   # 3.0, 4x M4
FORK_FOOT_SCREWS_MASS_G = STEEL_DENSITY * _FORK_FOOT_BOLTS * shcs_volume(M4_SHCS, _FORK.motor_screw_len)               # 3.7, 2x M4x8
FORK_FOOT_NUTS_MASS_G = STEEL_DENSITY * _FORK_FOOT_BOLTS * nut_volume(M4_NUT)                                          # 1.5, 2x M4
FORK_SLEEVE_SCREWS_MASS_G = STEEL_DENSITY * CYCLOIDAL_SLEEVE_BOLT_COUNT * shcs_volume(M4_SHCS, _FORK.sleeve_screw_len)   # 8.0, 3x M4x16
FORK_SLEEVE_NUTS_MASS_G = STEEL_DENSITY * CYCLOIDAL_SLEEVE_BOLT_COUNT * nut_volume(M4_NUT)                             # 2.3, 3x M4
# The split coupler's 4 screws + nuts that hold j1_coupler on j1_coupler_plate (lib/yaw_coupler/params.py SplitParams)
from lib.yaw_coupler.layout import split_screw_points as _split_screw_points  # noqa: E402

_SPLIT, _SPLIT_BOLTS = _YAW_COUPLER.split, len(_split_screw_points(_YAW_COUPLER))
COUPLER_PLATE_SCREWS_MASS_G = STEEL_DENSITY * _SPLIT_BOLTS * shcs_volume(M4_SHCS, _SPLIT.screw_len)                     # 10.7, 4x M4x16
COUPLER_PLATE_NUTS_MASS_G = STEEL_DENSITY * _SPLIT_BOLTS * nut_volume(M4_NUT)                                          # 3.0, 4x M4

# --- Robot description (robot/frames.py, robot/arm.urdf) --------------------------------------
# The [ESTIMATE] joint limits and the actuator ratings are PLACEHOLDERS until measured on the hardware (the [DESIGN]
# limits are set by the sweeps and, for the rolls, the cables through them); the URDF and SDF are checked against these by
# tools/robot/derive.py --check.
# Which way is +: a joint's + is its motor turning clockwise seen from the motor's shaft end (the user's choice). Every
# drive turns its output the way its motor turns (robot/AGENTS.md), so where a motor's shaft points along its joint's
# design axis (robot/frames.py axis_w) - base_yaw's (up), forearm_roll's (toward the wrist), wrist_roll's (toward the
# tool) - its CW turns the joint about -axis_w: those joints turn about -axis_w (the URDF's axis "0 0 -1"), and their
# home angles below are the design's own (the magnet's and the chip's angles in their modules, which stay) negated. The
# other three motors' shafts point against their axes. tests/test_robot.py checks each shaft against its axis.
JOINT_DIRECTION = {"base_yaw": -1, "shoulder_pitch": 1, "elbow_pitch": 1, "forearm_roll": -1, "wrist_pitch": 1,
                   "wrist_roll": -1}
BASE_YAW_LIMIT_DEG = 175.0        # [ESTIMATE] symmetric +/- range; j1_coupler (carrying the drive's stator) turns on the base
# base_yaw's home: the angle where the magnet in the 120T's outer face (lib/pulley/params.py YAW_MAGNET_DEG) stands over
# the KY-003's chip under it (lib/base/params.py YawHomeParams) - the middle of the switch's zone, its edge toward - is
# where homing (turning toward +) stops; the zone runs on past the + end and stops short of the - end, 10 deg on round
# the circle (tests/base/test_yaw_home.py). The design's own angle (yaw_magnet_deg - chip_deg, -170.45) negated:
# JOINT_DIRECTION. The software homes there (robot/AGENTS.md).
from lib.yaw_coupler.layout import yaw_magnet_deg as _yaw_magnet_deg  # noqa: E402

BASE_YAW_HOME_DEG = JOINT_DIRECTION["base_yaw"] * round(_yaw_magnet_deg(_YAW_COUPLER) - _BASE.home.chip_deg, 6)   # 170.45
# the 21:1 cycloidal drive (CYCLOIDAL_RATIO) between j1_coupler and j1_link: (lower, upper); the upper - the arm pitched
# down in front - stops 2.5 deg before the upper arm, rising off the drive's middle, reaches j1_coupler's disc (69.5 deg;
# inside its 1 mm running gap from 68.6 - tests/test_sweeps.py), the lower is an [ESTIMATE] (the upper arm reaches the
# fork at -154, the forearm stays off the base and the shoulder to -140 at any elbow)
SHOULDER_PITCH_LIMITS_DEG = (-120.0, 67.0)   # [DESIGN]
# shoulder_pitch's home: where the magnet glued on the drive's shell pillar (lib/yaw_coupler/params.py HomeTrayParams)
# stands over the KY-003's chip on its tray in the coupler's pocket - the middle of the switch's zone, which runs on past
# the lower end (the edge toward + is where homing, turning toward -, stops: tests/base/test_shoulder_home.py). The
# software homes on that edge (robot/AGENTS.md).
SHOULDER_PITCH_HOME_DEG = _YAW_COUPLER.home.home_deg   # -118
# the elbow belt (ELBOW_RATIO): (lower, upper). The lower - the forearm lifted back - kept where the old roll housing set
# it: the roll drive's frame (its rear line, from its octagonal end about the elbow axis up to its tower ELBOW_ROLL_OFFSET
# over it) is 8.4 mm off the elbow motor, which stands on the same side of the upper arm, there and comes within 1 mm of
# it at -58.0 deg - its back panel nearer: 4.75 off the motor's gearbox there, 1 mm at -52.5 (docs/open_issues.md, the
# elbow's limits) - the forearm, the wrist and the gripper stay 1 mm off the upper arm at any roll and wrist pitch there
# (tests/test_sweeps.py); how far past it the arm keeps clear is not swept (docs/open_issues.md). The upper - the
# forearm folded - is set by the arm's own parts, not by the gripper (the elbow's
# range over the other joints'): 2 deg short of where the wrist-pitch motor's board, folded back with the shoulder at its
# upper limit, puts its side plug's room (MKS_PLUG_ROOM) into the base (clear at 145, 55 mm^3 at 146); the wrist body
# (wrist_link, round the wrist roll's pancake) stays 1 mm or more off the base and j1_coupler to 150 at any forearm roll
# and wrist pitch (touching them by 153, the forearm rolled 90); the gripper keeps 1 mm up to ELBOW_GRIPPER_FREE_DEG
# (tests/test_sweeps.py). SHOULDER_PITCH_LIMITS_DEG was swept over this range
ELBOW_PITCH_LIMITS_DEG = (-47.0, 144.0)   # [DESIGN]
# elbow_pitch's home: where the magnet glued on the elbow 90T's outer face (lib/upper_arm/params.py ElbowHomeParams)
# stands over the KY-003's chip on its clip over the slab's end - the middle of the switch's zone, which runs on past the
# lower end (the edge toward + is where homing, turning toward -, stops: tests/upper_arm/test_elbow_home.py). The
# software homes on that edge (robot/AGENTS.md).
ELBOW_PITCH_HOME_DEG = _UPPER_ARM.home.home_deg   # -41
# folded past this, the gripper - the wrist bent down, the forearm rolled - can reach the upper arm (j1_link: 1 mm or more
# off it at 94 at any forearm roll and wrist pitch, the shoulder level; touching it by 97, the wrist at -150, the forearm
# at 0); within the elbow's range a planner keeps it clear there (docs/open_issues.md)
ELBOW_GRIPPER_FREE_DEG = 92.0   # [DESIGN]
# the GT2 belt at wrist_link: (lower, upper) - the gripper's side of the pitch axis (WristRollParams.side: the outer)
# puts the long range bending the gripper down. The lower: not the gripper's any more - the rack & pinion gripper keeps
# 24.2 mm off the forearm and over 50 off the upper arm (the elbow at 0) here, 15.0 / 16.4 at -170 (the forearm roll at
# 0, at any gripper roll); nothing is swept past it. The upper: the wrist roll drive's back panel, standing
# WristBackPanelParams.proud out of the frame's rear, meets the wrist-pitch motor's MKS board on the forearm - 1.03 mm at
# +36.5, touching by +38 (the user's pick: the panel's height over the 1.5 deg; the frame's tower alone kept 3 mm or more
# at +38); tests/test_sweeps.py, docs/open_issues.md
WRIST_PITCH_LIMITS_DEG = (-150.0, 36.5)   # [DESIGN]
# wrist_pitch's home: where the magnet glued on the wrist 90T's outer face (lib/forearm/params.py WristHomeParams) stands
# over the KY-003's chip on its clip over the forearm's wrist end - the middle of the switch's zone, which runs on past
# the lower end (the edge toward + is where homing, turning toward -, stops: tests/forearm/test_wrist_home.py); the upper
# end leaves the wrist's back panel only 1.03 mm from the wrist motor's board. The software homes on that edge
# (robot/AGENTS.md).
WRIST_PITCH_HOME_DEG = _FOREARM.home.home_deg   # -144
# the forearm roll: in software only - no printed hard stop, the shaft turns free all the way round (tests/test_sweeps.py);
# short of a half turn either way, which keeps the cables through the rotor's bore from winding
FOREARM_ROLL_LIMIT_DEG = 166.0    # [DESIGN]
# forearm_roll's home: where the magnet pressed into the roll shaft's rear face (lib/forearm/params.py RollHomeParams)
# stands over the KY-003's chip on its carrier in the frame's bay - the middle of the switch's zone, which runs on past
# the upper end (the edge toward - is where homing, turning toward +, stops: tests/forearm/test_roll_home.py). The
# design's own angle (RollHomeParams.home_deg, -162.5) negated: JOINT_DIRECTION.
FOREARM_ROLL_HOME_DEG = JOINT_DIRECTION["forearm_roll"] * _FOREARM.drive.home.home_deg   # 162.5
# the wrist roll: in software only - no printed hard stop, the shaft turns free all the way round (tests/test_sweeps.py);
# short of a half turn either way, which keeps the gripper servo's cable through the rotor from winding
WRIST_ROLL_LIMIT_DEG = 166.0      # [DESIGN] the pancake through 2 : 1 (not CAN-driven yet)
# wrist_roll's home: where the magnet glued on the roll pulley face's rim (lib/wrist/params.py WristRollHomeParams)
# stands over the KY-003's chip on its fin beside the face - the middle of the switch's zone, which runs on past the
# upper end (the edge toward - is where homing, turning toward +, stops: tests/wrist/test_roll_home.py). The design's
# own angle (WristRollHomeParams.home_deg, -165) negated: JOINT_DIRECTION.
WRIST_ROLL_HOME_DEG = JOINT_DIRECTION["wrist_roll"] * _WRIST.roll.home.home_deg   # 165
JAW_TRAVEL_MM = _GRIPPER.layout.travel_x   # [DESIGN] 10.5: each jaw's +/- travel from zero (the racks centred, the jaws
#                                 23 apart) - the racks' posts stop at the slots' ends at 10.84 opening, 10.86 closing
#                                 (lib/gripper/params.py LayoutParams)
ARM_JOINT_EFFORT_NM = 5.0       # [ESTIMATE] MKS SERVO42D through the reductions
ARM_JOINT_VELOCITY_RAD_S = 1.0  # [ESTIMATE]
WRIST_EFFORT_NM = 1.0           # [ESTIMATE] the wrist roll: the pancake through WRIST_ROLL_RATIO
WRIST_VELOCITY_RAD_S = 2.0      # [ESTIMATE]
JAW_EFFORT_N = 20.0             # [ESTIMATE] MG996R through the pinion (its stall torque would give some 60 N a jaw)
JAW_VELOCITY_M_S = 0.05         # [ESTIMATE]
