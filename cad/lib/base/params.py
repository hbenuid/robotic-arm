"""BaseConfig - every dimension of the base (the arm's foot and the base_yaw housing), in its part frame.

Frame (= the SolidWorks part frame of base, which placements.json places at identity: the capture frame W): origin on
the base_yaw axis, +Y up the axis (the bottom face - the arm's mounting face - at y = shell.y0, lib/datum.py
BASE_BOTTOM_Y), the round half toward -X, the motor end toward +X. Every feature is a prism or a bore along Y.

The body: a D-shaped wall (a half round of r on -X, straight sides out to the flat +X end) from the bottom face up
to the motor plate; above the plate only the round half and the straight sides' stubs (out to where the inside of a
side meets the outer round) carry on up to the cap; the cap (a disc of r plus those stubs, a 45 degree chamfer
under it) holds the base_yaw bearing bore in a boss below and on top a seat ring in an annular groove - the base_yaw
thrust bearing (lib/bearings.py THRUST_*) lies in the groove, centred on the ring, under j1_coupler. The 48 mm motor
(lib/mounts.py nema17_48mm#1) bolts to the plate's underside, its shaft up through the plate's window. DEFAULT
stiffens the tower over the plate (TowerParams): the sides carried on up to the cap, the inside straight up from the
plate, chamfered into the cap's underside, the cap thicker - and prints it apart from the base (TowerSplitParams): cut
at the plate's top, bolted down by 7 M4 into nuts in a band under the plate.

Two configurations: LEGACY reproduces the SolidWorks reference (the part's REFERENCE_BUILD -
tests/test_reference_match.py); DEFAULT is what the parts build: the bearing bore sized for the 6806-2RS pair, the seat
ring sized for the thrust bearing's bore, and the +X lobe cut off at a joint face (JointParams): in its place a
bolt-on motor mount (MountParams, parts/base/base_motor_mount) - the base's D carried on to a round end, its foot round
it -, its motor seat on round holes YAW_MOTOR_X out and the belt's tensioner on its plate (YawIdlerParams); the walls
j1_coupler's cone carried on down (ShellParams.r / draft: BASE_R, BASE_DRAFT) onto a Ø200 foot - a flange, a straight
chamfer up the wall, screw holes (FootParams); a band of slits through both parts' walls (SlitParams); a tapered key
on each of the base's joint posts in a pocket in the mount's (KeyParams), which line the two up; the base printed in
two parts, its tower bolted on (TowerSplitParams), the frame round the window between each part's joint posts; the
base_yaw home sensor's bracket under the motor plate (YawHomeParams) modelled, not placed.

Every number below was measured on the reference 2026-09-25 (vertex / face census; tests/base/test_base.py
re-checks the builds against it): [REFERENCE] unless tagged. Units mm, degrees where named *_deg (in the XZ plane,
from +X toward +Z). Frozen dataclasses; variants via dataclasses.replace.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

from lib.bearings import BEARING_6806_WIDTH, THRUST_BORE
from lib.cycloidal.params import DEFAULT_CONFIG as _DRIVE
from lib.fasteners import (
    M2_CLEAR,
    M2_NUT,
    M2_SHCS,
    M3_CLEAR,
    M3_NUT,
    M3_SHCS,
    M4_CLEAR,
    M4_CLEAR_UPRIGHT,
    M4_NUT,
    M4_NUT_SIDE_PRESS_AF,
    M4_NUT_UPRIGHT_PRESS_AF,
    M4_SHCS,
    M5_CLEAR,
    M5_NUT,
    M5_SHCS,
    NutSize,
    ShcsSize,
)
from lib.forearm.params import LEGACY as _FOREARM
from lib.forearm.params import MotorHoleParams
from lib.motors import MKS_SERVO42D_STACK
from lib.pulley.params import YAW, YAW_MAGNET_R
from lib.style import SIDES


@dataclass(frozen=True)
class ShellParams:
    """The D-shaped wall: the round half's outer radius r at the cap's top face (= the straight sides' half width),
    `wall` thick (along the horizontal), the flat +X end at x1; full height up to the plate's top face, the round half
    and the sides' stubs on up to the cap. With a `draft` the wall leans out going down - its radius r + draft * the
    depth under the cap's top face, inside and out: the round half a cone, the sides planes. A notch through the +X end
    at the bottom (the base_yaw motor's cable)."""

    r: float = 53.33946
    wall: float = 5.0
    x1: float = 114.838755
    y0: float = -100.9             # the bottom face
    notch_half_z: float = 15.0
    notch_y1: float = -72.996154   # the notch: from the bottom face up to here
    draft: float = 0.0             # dr / dy, outward going down (0: the SolidWorks base's vertical walls)
    sides: int | None = None       # [DESIGN] faceted (DEFAULT: lib/style.py SIDES): the round half, the motor mount's end
    #                                and the foot's a regular polygon, its flats r (the foot's: FootParams.r) off the axis,
    #                                the sides' planes two of them; None: round (the SolidWorks base)


@dataclass(frozen=True)
class CapParams:
    """The cap: its underside flat inside a 45 degree chamfer that starts on the wall's inside at chamfer_y0 (with a
    TowerParams - DEFAULT - no chamfer: the tower's inside runs straight up to the underside), the top
    face with an annular groove round a raised seat ring (the thrust bearing's washers and cage in the groove, centred on
    the ring; j1_coupler stands on them), the bearing boss under the
    underside, an r 0.5 round on the groove's outer edge, the ring's top edge and both ends of the bore."""

    chamfer_y0: float = -24.4
    underside_y: float = -14.4
    top_y: float = -5.492748
    groove_r: tuple = (32.55, 45.1)
    groove_y0: float = -8.492748
    ring_top_y: float = -5.092748
    boss_r: float = 31.735297
    boss_y0: float = -22.4
    fillet: float = 0.5


@dataclass(frozen=True)
class TowerParams:
    """[DESIGN] The tower over the motor plate, stiffened (DEFAULT; None: the SolidWorks tower - the round half and the
    sides' stubs up to the cap, a 45 degree chamfer under it, open over the plate between the stubs). Scratch FEA of the
    base under a tip load on the cap (the yaw stack clamped, the foot held): the SolidWorks tower tilted 2.9x more toward
    its open side than across it, 78% of that the cap bending - thin under the thrust groove, its edge free over the belt
    room. Here the D's straight sides run on above the plate up to the cap and out to the joint face (the cap a D at that
    end, only the end between the sides open for the belt); the inside, from the plate's top up to the cap's underside,
    a prism `inside` off the axis - the round half's octagon flats and the sides -, a 45 degree chamfer cap_chamfer
    up into the cap's underside round it (nothing overhangs there); under it, all round from one joint post to the other, it steps back out to the wall at under_deg, ended flat
    under_slit_clear over the slits' band (SlitParams: clear of their round tops) - where the plate is open
    (PlateParams.open_deg, the home sensor's side) the step holds the inside up, where the plate is it runs on under it
    (the user's pick: no end face where the opening ends); the corners outside the cap's octagon at the joint face slope
    down from its diagonal flats at corner_deg."""

    inside: float = 47.5           # the inside's distance off the axis: 8.4 off the 120T's flange, 8.9 off the belt's strands
    sides_to_joint: bool = True    # the D's straight sides above the plate out to the joint face (False: the stubs)
    under_deg: float = 45.0        # the step back to the wall under the plate, from the horizontal: prints unsupported
    under_slit_clear: float = 1.0
    corner_deg: float = 25.0       # the user's pick of 15 / 25 / 35: 10.2 down at the joint face's corner
    cap_chamfer: float = 5.0       # the user's pick of 3 / 5 / 7: the inside's corners under the cap (0: square)


@dataclass(frozen=True)
class TowerSplitParams:
    """[DESIGN] The base printed in two parts (with TowerParams and JointParams): cut across at the motor plate's top,
    the base (parts/base/base) keeps everything under the cut - the foot, the walls, the plate, the step under it -,
    the tower over it - the walls up to the cap and the cap - is a print of its own (parts/base/base_tower), standing
    on the plate's top and the step's. 7 M4 SHCS (parts/base/base_tower_bolts) down from the cap's top face, their
    heads in counterbores head_seat deep, through the tower's walls and the cut into M4 nuts (parts/base/
    base_tower_nuts) pressed up into hex pockets in the base from under the step, a flat toward the axis, the tips flush
    with the nuts' undersides; the holes the measured upright snug (hole_dia), so the bolts line the two up as well.
    They sit bolt_r off the tower's inside lines' axis and centre plane: one on the round half's back flat, one on each
    diagonal flat diag_shift along it toward the sides, two on each straight side at side_x. The step under the plate
    (TowerParams) starts at band_inside at the plate's top in place of the tower's inside - one 45 degree band under the
    ledge the tower stands on, post to post, the nuts' pockets in it -, and the plate inside it is cut away along the
    band's slope up to the joint posts' back faces: the plate's last JointParams.post_t is the tie bar across the base's
    end. Between each part's joint posts a frame as deep as the posts, from the bottom face up to the plate's top, round
    one window: window_w wide, its foot window_foot over the bottom face, its top flush with the tensioner's rails
    under the mount's plate (YawIdlerParams.rail_h), its corners chamfered window_chamfer."""

    band_inside: float = 42.0      # the band's top edge off the inside lines (the tower's inside: TowerParams.inside)
    bolt_r: float = 52.8           # a hole 3.2 off the tower's inside, 3.18 in from its outside at the cap's top face
    diag_shift: float = 12.0       # the diagonal flats' bolts along them toward the straight sides
    side_x: tuple = (0.0, 22.0)    # the straight sides' bolts at these x
    bolt: ShcsSize = M4_SHCS
    bolt_len: float = 30.0         # M4 x 30, stock: the tip flush with the nut's underside
    hole_dia: float = M4_CLEAR_UPRIGHT
    head_bore: float = M4_SHCS.head_dia + 0.4   # 7.4, the arm's M4 counterbore (JointParams.head_bore)
    head_seat: float = M4_SHCS.head_h + 0.5     # the heads 0.5 under the cap's top face: 1.5, the running gap, under
    #                                             the turning j1_coupler_plate, which stands 1.0 over the face
    nut: NutSize = M4_NUT
    nut_pocket_af: float = M4_NUT_UPRIGHT_PRESS_AF   # [MEASURE] the press on the nut, its pocket printed upright
    window_w: float = 56.0         # the user's pick of the window's sizes: 56 x 54 centred between 5 over the bottom
    window_foot: float = 9.05      # face and the plate's underside - its top then brought down flush with the rails
    window_chamfer: float = 6.0


@dataclass(frozen=True)
class BoreParams:
    """The base_yaw bearing bore on the axis: the upper seat from the ring's top down to the lip, the lip (from the
    cap's underside up), the lower seat through the boss."""

    upper_dia: float = 42.4
    lip_dia: float = 31.733886
    lip_y: tuple = (-14.4, -13.092748)
    lower_dia: float = 43.4


@dataclass(frozen=True)
class PlateParams:
    """The motor plate across the D, its top face flush with the shell's full-height top: a central opening of
    opening_r that runs out to the wall from the +Z side round -X to a radial line (open_deg), and - with arc_slot -
    a curved slot of width arc_slot_w on the +X side (centreline arc_slot_r, round ends at +/- arc_slot_half_deg)."""

    y: tuple = (-44.9, -39.9)
    opening_r: float = 42.33946
    open_deg: tuple = (90.0, 253.002235)
    arc_slot: bool = True          # [DESIGN] the curved slot through the plate (the SolidWorks base's; DEFAULT: none)
    arc_slot_r: float = 49.33946
    arc_slot_w: float = 4.0
    arc_slot_half_deg: float = 45.954036


@dataclass(frozen=True)
class MotorParams:
    """The base_yaw motor's seat on the plate's underside: 4 holes on the NEMA 17 square about `centre` (x, z), a
    window for the pilot and the shaft's pulley, the belt slot from the shell's outer round out to slot_x1, and a U
    rim hanging below the plate round the motor's face on three sides (open toward the axis, its ends on the outer
    round: the motor slides along the slot). The belt slot and the rim are the SolidWorks base's only: the motor
    mount (build_motor_mount) has neither - its holes hold the motor. With `holes` (DEFAULT) the motor hangs on 4
    socket head cap screws down through the plate, their heads flush in counterbores in its top - the wrist motor's
    seat (lib/forearm/params.py MotorHoleParams; parts/base/yaw_motor_screws) -, the pilot (and the 20T's hub, which
    dips into the plate) in a round hole in place of the window; a pad pad_t thick under the plate round the motor's
    face (the NEMA 17 face's square) gives the heads' counterbores their plate under them, the motor's face its
    underside (lib/base/layout.py motor_face_y)."""

    centre: tuple = (78.971441, 0.08362)
    hole_dia: float = 3.2
    window_x: tuple = (67.991297, 90.151584)
    window_half_z: float = 21.3
    slot_x1: float = 100.271441
    slot_half_z: float = 9.7
    rim_half: float = 21.3         # the rim's inside: +/- this about the centre (the +X side at slot_x1)
    rim_wall: float = 2.0
    rim_y0: float = -51.9
    travel: float = 0.0            # [DESIGN] the motor's slide along X, +/- this about the centre: the holes become
    #                                slots, the belt's tension (0: the SolidWorks round holes)
    holes: MotorHoleParams | None = None   # [DESIGN] the round seat and its screws (None: the SolidWorks window, no screws)
    pad_t: float = 0.0             # [DESIGN] the pad under the plate round the motor's face (0: the face on the plate)


@dataclass(frozen=True)
class JointParams:
    """[DESIGN] Where the motor mount (base_motor_mount) bolts to the base: the plane x = split_x across the D below the
    plate, the base on -X, the mount on +X. The base ends there in a post inside each side wall, post_t thick (along X),
    in to the window between the posts (MountParams: full height, it opens the mount into the base), from the bottom
    face up to the plate's underside; the mount's own posts (MountParams.post_t) face them. With TowerSplitParams the
    space between each part's posts is a frame round a smaller window, as deep as the posts. 2 M4 per side along X,
    bolt_out out of the window's edge, bolt_inset under the plate's underside and above the bottom face, through the
    mount's post and the base's: the heads in round counterbores in the mount's posts' inner faces (head_bore wide,
    head_seat deep: the heads flush with the faces, printed on their side - the mount prints plate down), the nuts
    pressed into hex pockets in the base's posts (their outer faces flush with the posts' back faces, a corner up), the
    tips flush with the nuts' outer faces (the whole nut threaded, nothing out into the base)."""

    split_x: float = 55.0          # just past the tower's round (shell.r): the base keeps a flat full-width end
    post_t: float = 12.0           # [DESIGN] flush with the base's window frame (TowerSplitParams), its tie bar over it
    bolt_inset: float = 8.0
    bolt_out: float = 10.0         # the bolts' axis out of the window's edge (z +/- 41.58): the nut's pocket 6.4 clear of it
    bolt_dia: float = M4_CLEAR
    screw: ShcsSize = M4_SHCS
    head_bore: float = M4_SHCS.head_dia + 0.4   # 7.4, the arm's M4 counterbore (the fork's, the drive's housing bolts')
    head_seat: float = M4_SHCS.head_h           # 4.0 deep: the heads flush with the posts' faces, 4.0 of the post under them
    screw_len: float = 16.0        # the tip flush with the nut's outer face (the user's pick over 0.5 past it): the 8 of the
    #                                mount's post under the head, the 12 of the base's, less the nut's pocket
    nut: NutSize = M4_NUT
    nut_pocket_af: float = M4_NUT_SIDE_PRESS_AF   # [MEASURE] 7.15, the press on the 7.0 nut, its pocket printed on its
    #                                side (the M4 NUT SIDE gauge): the screw pulls the nut home, it stays when the screw is out


@dataclass(frozen=True)
class MountParams:
    """[DESIGN] The motor mount (base_motor_mount): the base's other half. Its walls are the base's D carried on at full
    width - the same leaning planes, shell.wall thick - out to a round end that matches the base's round half (its
    radius the walls' at each height, its centre lib/base/layout.py mount_end_x(): the end reaches mount_x1() at the
    plate's top, `room` past the MKS board's square there), from the bottom face up to the plate's top; the plate (the
    motor's seat, MotorParams) across its top; open underneath; the foot (FootParams) carried on round it. Open toward
    the base between its two posts at the joint, which mirror the base's (post_t deep along X, from the window -
    `room` clear of the board's square in Z, lib/base/layout.py mount_inner_half(): the cables' way into the base - out
    to the wall, from the bottom face up to the plate's underside): the 4 M4 run through both pairs of posts, the heads
    in counterbores in the mount's posts' inner faces (turned from underneath, the base off the table), into the M4
    nuts pressed into the base's posts (JointParams). With TowerSplitParams the space between its posts is a frame as
    deep as they are round the base's window (its joint-side tensioner rail carried on into it: lib/base/body.py
    _idler_seat)."""

    room: float = 10.0
    post_t: float = 8.0            # [DESIGN] the base's 12 (JointParams.post_t) ran its frame into the tensioner's rail


@dataclass(frozen=True)
class KeyParams:
    """[DESIGN] The joint's keys, which line the motor mount up on the base before the bolts clamp it (JointParams alone
    left it the M4s' play in their holes): an upright key on each of the base's posts' joint faces, z = +/- z off the
    axis (between the bolts and the wall), in a pocket in the mount's post facing it. Its section across (x, z) a V:
    root_w wide on the joint face, tip_w at `depth` - 45 degree sides, which steer the mount in sideways and, printed a
    little fat, stop it a hair short instead of jamming; its ends (x, y) at 45 degrees too, its root on the face from
    foot above the bottom face to head under the plate's underside (lib/base/layout.py joint_key_y): every face upright
    or at 45 degrees, nothing overhangs - the mount printed plate down, the base foot down -, and no end on the bed.
    The sides locate it across, the ends along the axis. The pocket: the key grown `fit` a side (its sides and its ends),
    and `relief` deeper at the tip along the same 45 degree lines - the tip clears its floor by fit + relief, so only
    the sides and the ends can touch."""

    z: float = 51.0
    root_w: float = 8.0
    tip_w: float = 2.0
    depth: float = 3.0
    foot: float = 4.0        # the root's foot over the bottom face (no end on the bed)
    head: float = 1.0        # the root's top under the plate's underside
    fit: float = 0.10        # [DESIGN] a side: the user's pick from the 0.10 / 0.15 / 0.20 test plate (2026-11-25,
    #                          the key upright at 0.20 layers as on the parts: cad/print/joint_key_fit, git-ignored)
    relief: float = 0.35     # the pocket deeper at the tip than `fit`


@dataclass(frozen=True)
class SlitParams:
    """[DESIGN] The slits through the base's and the motor mount's walls: one band of upright slits, `w` wide and `h`
    tall with round ends, cut straight across through the wall (their sides upright, their round tops w / 2 - no bridge
    and no support, the base printed foot down, the mount plate down). The band's foot `over_flare` above the foot's
    chamfer, under the plate. Round the whole outline at `pitch` along the wall's mid-surface at the band's middle: the
    base's round half and the mount's round end as many slits as fit there at `pitch` (one on each end of the half
    round), the straight sides at multiples of `pitch` from the base_yaw axis - none within joint_clear of the two
    parts' posts at the joint (lib/base/layout.py slits())."""

    w: float = 3.0
    h: float = 32.0
    over_flare: float = 4.0        # the band 28 .. 60 above the table: 7.1 under the plate's underside
    pitch: float = 10.0
    joint_clear: float = 2.0


@dataclass(frozen=True)
class FootParams:
    """[DESIGN] The foot: a D flange on the table (a round of r about the axis on -X, the straight sides z = +/- r out
    to the joint face), t thick, hollow like the walls (the base's inside runs through it); a straight chamfer - the
    flare - from the flange's top at flare_r up to the wall's outside flare_h above the bottom face. 6 screw holes
    (hole_dia) down through the flange for fixing the base to the table: on the circle hole_r at hole_deg (in the XZ
    plane, from +X toward +Z: the round half's 4) and at x = side_hole_x on the sides (z = +/- hole_r), each with a
    spot-face of spot_dia from the flange's top up through the chamfer - the screw's head (or its washer) on a flat.
    The motor mount carries the same foot on round its end (the flange's round of r and the chamfer about its end's
    centre, lib/base/layout.py mount_end_x()), with mount_hole_deg's 4 holes on hole_r about that centre."""

    r: float = 100.0               # Ø200: the stretched arm's centre of mass (131 mm out) still past it standing free -
    #                                the holes fix it; it prints on any bed (155 x 200 with the base cut at the joint)
    t: float = 6.0
    flare_r: float = 95.5          # the chamfer's foot on the flange: 4.5 of flat rim outside it
    flare_h: float = 24.0          # ... its top on the wall: ~38.1 degrees from the table
    hole_dia: float = M5_CLEAR     # M5 (or a 5 mm wood screw)
    hole_r: float = 92.5
    spot_dia: float = 11.0         # an M5 washer's 10 and room
    hole_deg: tuple = (112.5, 157.5, 202.5, 247.5)
    side_hole_x: float = 43.0
    mount_hole_deg: tuple = (-67.5, -22.5, 22.5, 67.5)   # the motor mount's 4, on hole_r round its end's centre: the
    #                                                      base's round half's, mirrored


@dataclass(frozen=True)
class YawIdlerParams:
    """[DESIGN] The base_yaw belt's tensioner (cad/AGENTS.md "Belts"): a smooth GT2 idler (parts/joints/gt2_idler_20t) on
    the belt's back on its run from the 120T back to the motor's 20T (the +Z strand), on the belt's long open run over
    the motor mount's plate, `x` out from the base_yaw axis, pushed into the loop until the stock YAW_BELT fits
    YAW_MOTOR_X (lib/belts.py idler_on_run; lib/base/layout.py yaw_belt_loop, yaw_idler_xz). It stands on the plate,
    level with the belt, on a printed spacer (parts/base/yaw_idler_spacer: its riser on the plate's top, its land on the
    idler's bearing inner ring), on an M5 SHCS down from its top (parts/base/yaw_idler_screw) - the head up, turned from
    above: the mount stands on the table - through the idler, the spacer and a slot through the plate into a nut
    (parts/base/yaw_idler_nut) under the plate, held flats-on between two rails grown down from the plate's underside
    (the mount prints plate-down: the rails stand up off it): it slides with the screw. Both run across the belt between
    slot_y's ends, in the belt's frame (lib/base/layout.py yaw_belt_frame: its +Y the base's +Z, turned with the motor's
    small z), symmetrical about the belt's centre line: the idler takes either strand from outside the loop, and on its
    strand it goes in until the belt is tight - no end stop: past 3.0 off the far strand's teeth (the longest belt it
    takes) its flange meets that strand. Its stations along Y: lib/params.py YAW_IDLER_*."""

    run: int = 1                          # the loop's run it presses (lib/belts.py belt_runs): the 120T back to the 20T, the +Z strand
    x: float = 71.0                       # its axis this far out from the base_yaw axis, along the belt's centre line: on the
    #                                       mount's plate, near the joint face where the loop is wide (the idler goes deeper
    #                                       before it nears the far strand), the nut's rails short of the mount's posts
    slot_y: tuple = (-27.8, 27.8)         # its axis' range across the belt (the belt frame's y), the slots' end centres:
    #                                       symmetrical, each end 1.0 past just touching its strand of the open loop
    riser_dia: float = 12.0               # the spacer's riser, on the plate's top (as ElbowIdlerParams.riser_dia) ...
    land_dia: float = 7.0                 # [ESTIMATE] ... its land on the idler's bearing inner ring only (ElbowIdlerParams.land_dia)
    land_h: float = 1.0                   # the land over the riser: the idler's flange clear of the riser
    slot_w: float = M5_CLEAR              # the axle's slot through the plate, the spacer's bore
    screw: ShcsSize = M5_SHCS             # [DATASHEET] ISO 4762 M5 (parts/base/yaw_idler_screw), its head on the idler
    screw_len: float = 25.0               # [DESIGN] M5 x 25: through the idler, the spacer, the plate and the nut, its tip 2 pitches past it
    nut: NutSize = M5_NUT                 # [DATASHEET] ISO 4032 M5 (parts/base/yaw_idler_nut)
    nut_fit: float = 0.2                  # [DESIGN] the nut's slot: its flats + this across the slot, its corners + this past each end
    rail_wall: float = 3.0                # [DESIGN] the rails either side of the nut's slot, and its closed ends
    rail_h: float = 5.0                   # [DESIGN] the rails' depth under the plate: the nut (4.7) between them


@dataclass(frozen=True)
class YawHomeParams:
    """[DESIGN] The base_yaw home sensor (docs/open_issues.md, the home sensors): a KY-003 hall module
    (parts/joints/ky003_hall_sensor, lib/sensors.py) under the base_yaw 120T, its chip's centre chip_r off the axis at
    chip_deg (in the XZ plane from +X toward +Z), its branded face up; the magnet glued onto the 120T's outer face
    (lib/pulley/params.py YAW_MAGNET_*, on the same radius) passes over it, and stands over it at BASE_YAW_HOME_DEG
    (lib/params.py). The board's long axis runs along -X from the chip, its header and plug into the base's open -X side
    (the plate's opening runs out to the wall from +Z round -X: PlateParams.open_deg), under the belt.
    The module lies on a printed bracket (parts/base/yaw_home_bracket) hung under the motor plate: a plain plate
    bracket_t thick, its top on the plate's underside, its outline (x, z) from the chip's centre in the base's axes: the
    board's end, and an arm under the 120T out to the plate's neck by the joint face - inside the belt's loop, beside
    the idler: the tower's thick side walls (TowerParams) stand on the plate where its root was - and a pad
    board_lift high on it under the board's footprint, up into the plate's opening: the board's underside on it,
    board_lift over the plate's. 2 M3 SHCS (screw_len) up through it and the
    plate at screw_points (from the chip too) into M3 nuts dropped into hex pockets in the plate's top (nut.af and
    nut_clear across the flats, nut.h deep: flush) - from over the plate through the tower's open end, under the cap,
    between the belt's strands -, the screws turned from under the base. Slots relief_w
    wide in it under the header's pins (header_relief_len long) and under the chip's leads (lead_relief_len), each
    relief_past deeper than the tails reach (through the bracket where that is past its thickness). The board by its two
    holes on 2 M2 SHCS (board_screw_len) down through it, the pad and the bracket into M2 nuts under it, board_nut_sink
    up in hex pockets in its underside (board_nut_pocket_af across the flats).
    With the base in two parts (TowerSplitParams, DEFAULT) the sensor is modelled, not placed (the user's call, to come
    back later): the base's window frame stands where the bracket's root was under the plate's neck, so the base has
    no holes or pockets for it, and the bracket, its fasteners, the KY-003 and the magnet have no occurrence
    (docs/open_issues.md). Its numbers still set BASE_YAW_HOME_DEG (lib/params.py)."""

    chip_r: float = YAW_MAGNET_R          # the magnet's radius on the 120T
    chip_deg: float = 90.0                # on +Z: the bracket's root under the plate on that side, the board toward -X
    bracket_t: float = 3.0                # the bracket's plate
    board_lift: float = 1.0               # the pad under the board, in the plate's opening: it takes up the Ø6 x 2 magnet's
    #                                       1 mm less than the 3 mm disc it replaces - the chip's face 4.98 under the 120T's,
    #                                       2.98 under the glued-on magnet (3.48 to the hall element: 86 mT) as before
    outline: tuple = ((-23.0, -9.0), (4.0, -9.0), (20.0, -27.0), (53.5, -27.0), (53.5, -7.0), (24.0, -7.0), (8.0, 9.0),
                      (-23.0, 9.0))   # the board's end, the arm out to the M3s (from the chip's centre)
    relief_w: float = 2.0                 # the slots across the pins' / the leads' row ...
    header_relief_len: float = 9.0        # ... along the header's 3 pins ...
    lead_relief_len: float = 5.0          # ... along the chip's 3 leads ...
    relief_past: float = 0.5              # ... and this deeper than their tails
    screw_points: tuple = ((49.0, -23.0), (49.0, -11.0))   # the M3s, (x, z) from the chip's centre: the base's (49, 4) and
    #                                                        (49, 16), on the plate's neck, 2.7 of plate past their pockets'
    #                                                        corners to the joint face, 3.5 and 5.9 off the plate's opening
    screw: ShcsSize = M3_SHCS
    screw_len: float = 10.0               # through the bracket and the plate, 2.0 (4 pitches) past the nut's top
    screw_hole_dia: float = M3_CLEAR      # through the bracket and the plate
    nut: NutSize = M3_NUT                 # in its pocket, flush with the plate's top: 2.6 of the 5 mm plate under it
    nut_clear: float = 0.2                # the pocket over the nut's flats: it drops in, and cannot turn
    board_screw: ShcsSize = M2_SHCS
    board_screw_len: float = 8.0          # through the board, the pad and the bracket, 1.8 past the nut
    board_nut: NutSize = M2_NUT
    board_nut_sink: float = 1.0           # the nuts this far up into the bracket's underside: the M2 x 8s as far past them
    #                                       as before the pad (board_lift)
    board_nut_pocket_af: float = M2_NUT.af + 0.2   # the nut drops in, the hex stops it turning (wrist_roll_home_fin's)
    board_hole_dia: float = M2_CLEAR


@dataclass(frozen=True)
class BaseConfig:
    shell: ShellParams = ShellParams()
    cap: CapParams = CapParams()
    tower: TowerParams | None = None   # None: the SolidWorks tower (the stubs, the chamfer under the cap)
    bore: BoreParams = BoreParams()
    plate: PlateParams = PlateParams()
    motor: MotorParams = MotorParams()
    joint: JointParams | None = None   # None: one part, the lobe included (the SolidWorks base)
    mount: MountParams | None = None   # the bolt-on motor mount (with joint)
    key: KeyParams | None = None       # the joint's keys on the base's posts, their pockets in the mount's (with joint)
    foot: FootParams | None = None     # None: the walls stand straight on the table (the SolidWorks base)
    idler: YawIdlerParams | None = None   # the belt's tensioner on the motor mount's plate (with mount)
    slits: SlitParams | None = None    # the slits through the base's and the mount's walls (with mount)
    home: YawHomeParams | None = None  # the base_yaw home sensor's bracket under the plate, its M3s' holes and nuts' pockets in it
    #                                    (not with `split`: the sensor is then modelled, not placed - YawHomeParams)
    split: TowerSplitParams | None = None   # the base printed in two parts, the tower bolted on (with tower and joint)


LEGACY = BaseConfig()     # the SolidWorks part, exactly

# What the part builds: the base_yaw bore takes the 6806-2RS pair (lib/bearings.py) like the wrist's bore - both
# seats the wrist's Ø42.2 (the SolidWorks Ø42.4 / Ø43.4 let the bearings wobble, the lower one 0.7 mm a side) and its
# Ø37.65 lip, which stops the outer rings only (the SolidWorks Ø31.73 lip ran under the upper bearing's inner ring).
# The seat ring centres the thrust bearing (the washers' and the cage's bore THRUST_BORE): the SolidWorks Ø65.1 would
# not go into a Ø65 bore; RING_CLEAR a side.
# The motor has a bolt-on mount of its own (base_motor_mount, JointParams + MountParams: in place of the SolidWorks lobe,
# the base's D carried on at full width to a round end that matches the base's, its foot round it - one body with the
# base -, a band of slits through both parts' walls, SlitParams). It sits YAW_MOTOR_X out, short
# of the stock YAW_BELT's own centre distance round the base_yaw pulleys - the 120T on the joint
# (parts/base/gt2_pulley_120t), the 20T on the motor (the SolidWorks centre, 78.97, belonged to a 90T) -, on round holes:
# the belt's tensioner is an idler on its back on the mount's plate (YawIdlerParams), which takes up what the stock belt
# has over the open loop (cad/AGENTS.md "Belts"). The motor hangs on its 4 screws through the plate and a pad under it
# (YAW_MOTOR_PAD), the heads flush in counterbores in the plate's top, the pilot in a round hole (MotorParams.holes).
# The bottom face (the mounting face, lib/datum.py BASE_BOTTOM_Y) sits BOARD_CLEAR under the motor's MKS board: the
# SolidWorks base's -100.9 left the 48 mm motor + board (48 + 14.1 under the plate) hanging 6.1 below it. The base's
# walls, its posts and the whole motor mount reach down to it.
# The tower is j1_coupler's disc carried on down: the disc is BASE_R at its rim (the coupler's frame origin, the ring's
# top ring_top_y) and drafted in at BASE_DRAFT going up (lib/yaw_coupler/params.py), so the base's walls take the same
# cone on down - r at the cap's top face the cone's there (flush under the rim, RIM_CLEAR above it), BASE_DRAFT
# outward going down - where the SolidWorks Ø106.7 stood under the coupler's Ø116. At the table it stands on the foot
# (FootParams: Ø200, a straight chamfer up the wall, 6 screw holes), the arm's stance: stretched out, its centre of mass
# is 131 mm off the axis (165 with 0.5 kg in the gripper), the SolidWorks base reached 53.
BASE_R = 58.0             # [DESIGN] j1_coupler's disc at its rim (Ø116, the SolidWorks Ø106): room under the fork's legs for their root ...
BASE_DRAFT = 12.0 / 63.0  # [DESIGN] ... its side drafted in at dr/dy (10.8 degrees) going up, the base's walls out going down
RING_CLEAR = 0.1          # [DESIGN]
BOARD_CLEAR = 3.0         # [DESIGN] the base_yaw motor's board above the table
YAW_BELT = 400            # [DESIGN] base_yaw belt, 400-2GT (a multipack length, lib/belts.py STANDARD_2GT_LENGTHS): 20T motor -
#                           120T joint, round its idler (YawIdlerParams)
_SW_BELT_Y = -31.1        # [REFERENCE] the SolidWorks base_yaw belt's mid-plane in the base's frame (its pulley's hub the 90T's)
YAW_BELT_Y = round(LEGACY.bore.lip_y[0] - (YAW.band_y1 / 2.0 - YAW.end_y), 6)   # -24.6 [DESIGN] the base_yaw belt's mid-plane in
#                           the base's frame: the 120T's tooth band - its hub end on j1_coupler's stub at the bore's lip (its mount
#                           under j1_coupler, lib/mounts.py), its plain hub gone (lib/pulley/params.py YAW_HUB_CUT) -, the motor's
#                           20T level with it (tests/test_mounts.py)
YAW_MOTOR_X = 122.0       # [DESIGN] the base_yaw motor's axis this far out along X: the open loop (392.4) shorter than the stock
#                           belt, the idler (YawIdlerParams) taking up the rest in its slot - it takes 392.4 .. 411.1
YAW_MOTOR_PAD = 2.0       # [DESIGN] the pad under the mount's plate round the motor's face (MotorParams.pad_t): the plate 7 thick
#                           there - 4 under the counterbored heads, the roll motor's -, the motor and its board this much lower
_HOLES = MotorHoleParams()
# The motor plate as far under the belt as the SolidWorks one (the 20T's hub in its window, the idler on its spacer), so
# the plate, the motor, its board and the bottom face come up with the belt: everything under the cap is that much
# shorter than the SolidWorks base, the cap and all it carries that much lower on the table. It has no curved slot
# (PlateParams.arc_slot): nothing passes through it - the 120T, the belt and the home sensor all stay clear of where it
# was -, and without it the plate's neck between the central opening and the joint face is one solid piece.
_PLATE = replace(LEGACY.plate, y=tuple(round(y + YAW_BELT_Y - _SW_BELT_Y, 6) for y in LEGACY.plate.y),
                 arc_slot=False)   # [DESIGN]
_BOTTOM_Y = round(_PLATE.y[0] - YAW_MOTOR_PAD - _DRIVE.motor.body_length - MKS_SERVO42D_STACK - BOARD_CLEAR, 6)
_TOP_R = round(BASE_R + BASE_DRAFT * (LEGACY.cap.ring_top_y - LEGACY.cap.top_y), 6)   # the cone at the cap's top face
# The bearing boss ends flush with the lower 6806's lower face: the SolidWorks boss ran 1 on past it, a seat nothing
# needs (the lip locates the bearing), and stood 0.5 over the 120T's web - its underside prints as a supported overhang
# (the base prints foot down). Flush, the web turns 1.5 under the boss and the bearing's outer ring alike (the ring's).
_BOSS_Y0 = round(LEGACY.bore.lip_y[0] - BEARING_6806_WIDTH, 6)   # -21.4 [DESIGN]
# The cap thickened down over the 120T (TowerParams has why): its underside CAP_CLEAR over the 120T's flange on the cap's
# side - the belt centred on the tooth band, the flange on its end - from the SolidWorks -14.4: 12.9 thick (8.9 before),
# 9.9 under the thrust groove (5.9). The boss under it is unchanged.
CAP_CLEAR = 1.5           # [DESIGN] the running gap: a held printed part face to face with a turning one (cad/AGENTS.md)
_CAP_UNDERSIDE_Y = round(YAW_BELT_Y + YAW.band_y1 / 2.0 + YAW.flange_t + CAP_CLEAR, 6)   # -18.4 [DESIGN]
DEFAULT = replace(LEGACY, shell=replace(LEGACY.shell, y0=_BOTTOM_Y, r=_TOP_R, draft=BASE_DRAFT, sides=SIDES),   # [DESIGN]
                  plate=_PLATE,                                                                          # [DESIGN]
                  bore=replace(LEGACY.bore, upper_dia=_FOREARM.boss.seat_dia, lower_dia=_FOREARM.boss.seat_dia,
                                       lip_dia=_FOREARM.boss.lip_dia),                                    # [DESIGN]
                  cap=replace(LEGACY.cap, groove_r=(THRUST_BORE / 2.0 - RING_CLEAR, LEGACY.cap.groove_r[1]),
                              boss_y0=_BOSS_Y0, underside_y=_CAP_UNDERSIDE_Y),                             # [DESIGN]
                  tower=TowerParams(),                                                                   # [DESIGN]
                  motor=replace(LEGACY.motor, centre=(YAW_MOTOR_X, LEGACY.motor.centre[1]), hole_dia=_HOLES.bolt_dia,
                                holes=_HOLES, pad_t=YAW_MOTOR_PAD),                                     # [DESIGN]
                  joint=JointParams(), mount=MountParams(), key=KeyParams(), foot=FootParams(), idler=YawIdlerParams(),
                  slits=SlitParams(), home=YawHomeParams(), split=TowerSplitParams())                  # [DESIGN]
