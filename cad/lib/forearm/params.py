"""ForearmConfig - every dimension of the forearm: j2_link (the web between the elbow and the wrist pivots) and
the forearm roll drive that splits it, in j2_link's part frame.

Frame (= the SolidWorks part frame of j2_link, which placements.json places): origin on the elbow pivot, the
wrist pivot at x = WebParams.wrist_x, +Z = N (the pitch-axis direction: the motor-body side; -Z = the belt side;
the upper arm lies at z < -8.5). With the roll joint (DEFAULT) the forearm sits elbow_offset across (+Y) from the
elbow: the elbow axis then runs along Z through y = -elbow_offset of this frame (lib/placements.py SHIFTS).

Two configurations: LEGACY reproduces the SolidWorks reference exactly (the part's REFERENCE_BUILD -
tests/test_reference_match.py), DEFAULT is what the part builds. In M1 they were the same; the forearm roll
(M2) makes DEFAULT end the forearm at a flange wall instead of the elbow disc, the link caps' removal
(2026-09-25: j2_cap_1 the lid, j2_cap_2 the belt tray) leaves out the sockets that located them, and SHORTENING
brings the wrist pivot nearer the elbow (lib/placements.py SHIFTS moves what lies beyond).

Every number below was measured on the references 2026-09-22 (planar / cylindrical face census;
tests/forearm/test_forearm_legacy.py re-checks the builds against them): [REFERENCE] unless tagged.
Units mm, degrees where named *_deg. Frozen dataclasses; variants via dataclasses.replace.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

from lib.bearings import (
    BEARING_6806_BORE,
    BEARING_6806_JOURNAL,
    BEARING_6806_JOURNAL_FINE,
    BEARING_6806_OD,
    BEARING_6806_SHOULDER_DIA,
    BEARING_6806_WIDTH,
    PULLEY_SEAT_SHIFT,
)
from lib.belts import GT2_PULLEY_90T_FACE_Y
from lib.cycloidal.params import MotorParams, PETGTolerances
from lib.fasteners import (
    M2_CLEAR,
    M2_NUT,
    M2_SHCS,
    M3_CLEAR,
    M3_NUT,
    M3_SHCS,
    M4_CLEAR,
    M4_CLEAR_FINE,
    M4_CLEAR_UPRIGHT,
    M4_NUT,
    M4_NUT_SIDE_PRESS_AF,
    M4_NUT_UPRIGHT_PRESS_AF,
    M4_PITCH,
    M4_SHCS,
    M5_CLEAR,
    M5_NUT,
    M5_SHCS,
    NutSize,
    ShcsSize,
)
from lib.motors import MKS_SERVO42D_STACK, MKS_SERVO42D_W, MOTOR_40, NEMA17_BOLT_SP
from lib.pulley.params import DEFAULT as PULLEY_90T
from lib.sensors import HOME_MAGNET_DIA, HOME_MAGNET_T
from lib.style import COVER_CLEAR, COVER_WALL, EDGE_CHAMFER, GRILL_PITCH, GRILL_SLOT, SIDES


@dataclass(frozen=True)
class WebParams:
    """The 11 mm web: a stadium between the two pivots (r = half_w at both ends); with the roll joint, straight from the
    wall to its faceted wrist end."""

    z0: float = 8.0            # bottom face (the belt side)
    z1: float = 19.0           # top face (the motor's mounting face - lib/params.py J2_MOTOR_WEB_FACE_Z)
    half_w: float = 45.0       # +/- y
    wrist_x: float = -210.0    # the wrist_pitch pivot (the elbow pivot is the origin)

    @property
    def thickness(self) -> float:
        return self.z1 - self.z0


@dataclass(frozen=True)
class ElbowDiscParams:
    """The elbow end (LEGACY): a disc under the web whose z=0 face bolts to j3_coupler#1 (4x M4 into captive nuts
    dropped in from the top). With the roll joint neither exists: the roll drive's block IS the elbow's output flange."""

    dia: float = 90.0
    z0: float = 0.0
    z1: float = 19.0           # = the web's top face
    bore_dia: float = 54.89    # the coupler's hub passes through
    bolt_dia: float = 4.1      # 4x M4 clearance
    bolt_r: float = 35.0       # on the axes (0 / 90 / 180 / 270 deg)
    bolt_z1: float = 15.9      # the clearance hole stops where the nut pocket begins
    nut_af: float = 6.86       # hex pocket across flats, a vertex toward the disc centre
    nut_z0: float = 15.9       # pocket from here to the top face (3.1 deep)


@dataclass(frozen=True)
class WristBossParams:
    """The wrist end: a boss above the web with the wrist_pitch bearing seat (Ø42.2, split by a lip) and an
    Ø80 recess on top (the j3_coupler#2 side: the coupler's Ø78 flange dips into it, its dust lip turns in it)."""

    dia: float = 90.0
    z1: float = 33.5
    seat_dia: float = 42.2
    seat_z1: float = 27.5
    lip_dia: float = 37.65
    lip_z: tuple = (17.0, 19.0)
    recess_dia: float | None = 80.0   # None: no recess, the top face whole
    recess_z0: float = 27.5


@dataclass(frozen=True)
class SlotParams:
    """The wrist-pitch motor's slide through the web: a central slot for the pilot boss and two side slots for
    the bolt pattern (31 mm square -> +/- 15.5, the slots at +/- 15.4). Arc centres in x."""

    centre_w: float = 20.0
    centre_x: tuple = (-148.0, -56.0)
    side_w: float = 3.2
    side_y: float = 15.4
    side_x: tuple = (-157.0, -47.0)


@dataclass(frozen=True)
class SocketParams:
    """Blind Ø5.18 x 2 locating sockets (dowel / magnet seats) on a grid the caps mirrored, plus a pair under
    the wrist boss. The web carries the grid on both faces. LEGACY only: the caps were removed 2026-09-25."""

    dia: float = 5.18
    depth: float = 2.0
    grid_x: tuple = (-30.0, -75.0, -120.0, -165.0)
    grid_y: float = 40.0
    wrist: tuple = ((-244.64, 20.0), (-244.64, -20.0))   # bottom face only (web + j2_cap_2)


@dataclass(frozen=True)
class RollEndParams:
    """The forearm roll's rotor side (roll=True): the forearm ends at a flange wall instead of the elbow disc.
    The roll axis runs along -X through (y 0, z axis_z) - the capture's wrist centre on the wrist_pitch axis, where the
    SolidWorks wrist_roll axis met it (42 − 17 along N from the elbow origin; the wrist roll drive moved that axis off
    it: lib/wrist/params.py WristRollParams; the wrist dropped WEB_DROP along the pitch axis with the web since, so the
    roll axis crosses that axis that far from it). The rotor's pulley
    (parts/joints/forearm_roll_pulley: the roll's 90T ring, the output) has a flat front face - the ring's - flat on the
    wall's flat elbow face (no spigot, no recess: both parts print on those faces), the wall centred on the roll axis by
    the rotor clamp's screws: 4x M4 from counterbores in the wall's wrist face run through the wall, the pulley and the
    shaft into the nuts in the shaft's flange (RollDriveParams clamp_*: parts/joints/roll_clamp_screws, roll_clamp_nuts) -
    the wall, the pulley, both inner rings and the shaft one clamp; the cables pass through the rotor's bore, the wall's
    hole the same (RollDriveParams.bore). The wall's elbow face stands 44.75 mm
    along the roll axis from the elbow axis' station (and ForearmConfig.elbow_offset across from it): whatever the
    forearm's roll angle, it clears the upper arm's faceted end (lib/upper_arm/params.py ArmParams.end_r). It is a
    faceted flange about the roll axis (flats wall_od / 2 off it) through its whole thickness - the roll frame's tower
    carried on through the pulley's ring -, the web's underside level with its bottom flat (DEFAULT: WEB_DROP), whole all
    round where the pulley's ring bears on it, its corners inside the roll tensioner's screw head's path as the forearm
    rolls. The web, wider than the flange, grows out of it: the flange's two lower diagonal facets carried on along the
    web as planar facets, running out over facet_len into the web's own edge chamfer (lib/forearm/link.py
    corner_facets); braced by two gussets on the web's top face, either side of the wrist motor.
    The roll drive's frame, shaft and pulley: lib/forearm/roll.py."""

    axis_z: float = 25.0                  # [REFERENCE] the wrist centre's N-station above the elbow origin (42 − 17)
    wall_x: tuple = (-56.0, -44.75)       # [DESIGN] the wall's wrist face .. elbow face (11.25 thick): the elbow face 44.75 from the elbow
    #                                       axis (>= the upper arm's round end + 1.5) - the pulley's front face, so it sets the roll belt's plane:
    #                                       the ring's rear flange 1.5 over the frame's front face, the idler's spacer and the pulley short (the
    #                                       20T hub out to reach that low: RollDriveParams.pulley_gap); the wrist face sets the forearm's place
    wall_od: float = 60.0                 # [DESIGN] the wall's faceted outline about the roll axis, across its flats: it covers the pulley's ring
    #                                       (its flanges Ø59.19) all round (no wider: the roll idler's screw, 42.3 off the roll axis, has its head
    #                                       4.8 past the wall's elbow face - a wider wall would meet it as the forearm rolls; the flange's corners
    #                                       pass 5.58 inside the head's path, tests/forearm/test_roll_drive.py)
    facet_len: float = 30.0               # [DESIGN] the flange's lower diagonal facets carried on along the web this far from the wall's wrist
    #                                       face, into the web's edge chamfer there (lib/forearm/link.py corner_facets) - as long as the gussets
    rib_y: tuple = (24.0, 30.0)          # [DESIGN] the two gussets on the web's top face against the wall's wrist face: |y| in this band - outside the
    #                                       wrist motor's body (+/- 21; its board and plug sit above their tops), inside the web; DEFAULT: from the
    #                                       corner facets' top edge at the wall out to the flange's side flats (_RIB_Y)
    rib_len: float = 30.0                 # [DESIGN] ... this far along the web from the wall
    rib_h: float = 20.0                   # [DESIGN] ... this high above the web at the wall
    channel_clear: float = 0.5            # [DESIGN] the channel under the web for a wall screw (the rotor clamp's, through the wall) whose head
    #                                       would land in the web: the head + this all round, open to the web's underside, from the wall into
    #                                       the motor slot (the screw lays in, a key reaches it); none does in DEFAULT - the lower heads, this
    #                                       far round them, clear the web's top face
    plug_clearance: float = 10.0         # [DESIGN] the wrist motor's connector plug needs this much room beyond its connector (turned
    #                                       sideways, lib/mounts.py: clear of the web, the gussets and the wall)
    motor_wall_clear: float = 1.5         # [DESIGN] the wrist motor's body at least this far off the wall screws' heads, whatever of them
    #                                       stands proud of the wall's wrist face (none: RollDriveParams.clamp_head_clear under it) - the screws
    #                                       are reached with the motor off
    wrist_belt: int = 280                 # [DESIGN] 280-2GT closed belt, 6 mm (a multipack length, lib/belts.py STANDARD_2GT_LENGTHS): longer
    #                                       than the open loop at WRIST_MOTOR_CENTRES - the idler takes up the rest (IdlerParams)
    wrist_belt_z: float = 0.3             # [REFERENCE] the wrist belt's mid-plane: the wrist 90T's tooth band (its re-seated pose, lib/mounts.py
    #                                       gt2_pulley_90t_wrist#1), under the web - the motor's 20T level with it (tests/test_mounts.py); DEFAULT drops
    #                                       it with the web and the wrist (WEB_DROP)


@dataclass(frozen=True)
class IdlerParams:
    """[DESIGN] The wrist belt's tensioner (cad/AGENTS.md "Belts"): a smooth GT2 idler (parts/joints/gt2_idler_20t) on the
    belt's back, the stock wrist_belt being longer than the open loop at WRIST_MOTOR_CENTRES: the idler pushes the run
    leaving the motor's 20T into the loop until the belt fits (lib/belts.py idler_on_run, lib/forearm/layout.py
    wrist_idler_xy). It hangs under the web, level with the belt, under a printed spacer (parts/joints/wrist_idler_spacer:
    j2_link prints on its web's underside, so no rib grows from it - the spacer's riser stands on it, its land on the
    idler's bearing inner ring, as on the elbow and base_yaw), on an M5 SHCS up from under it
    (parts/joints/wrist_idler_screw) through the idler, the spacer and a slot through the web, along y between slot_y's
    ends; into the nut (parts/joints/wrist_idler_nut) held flats-on in a channel down from the web's top face, clear of
    the motor's edge (the nut slides with the screw and cannot turn: the screw is turned from below). The slot and the
    channel are symmetrical about the belt's centre line, as base_yaw's (lib/base/params.py YawIdlerParams): the idler
    takes either strand from outside the loop, and on its strand it goes in until the belt is tight - no end stop: past
    3.0 off the far strand's teeth (the longest belt it takes) its flange meets that strand."""

    along: float = 32.0                   # its axis this far from the motor's along the belt's run toward the wrist: where the loop is
    #                                       wider than by the 20T (the idler goes deeper before it nears the far strand), the nut's
    #                                       channel between the motor's edge and the wrist boss (the 20T side: the motor's M3s)
    slot_y: tuple = (-20.3, 20.3)         # its axis' range along y, the slots' end centres: symmetrical, each end 2.0 short of just
    #                                       touching its strand of the open loop - the idler rests in the belt's path there, the stock
    #                                       belt still goes on slack (3.62 over that loop)
    riser_dia: float = 12.0               # the spacer's riser, on the web's underside (as ElbowIdlerParams.riser_dia) ...
    land_dia: float = 7.0                 # [ESTIMATE] ... its land on the idler's bearing inner ring only (the seller's drawing shows no bearing)
    land_h: float = 1.0                   # the land over the riser: the idler's flange clear of the riser
    slot_w: float = M5_CLEAR              # the axle's slot through the web, the spacer's bore
    screw: ShcsSize = M5_SHCS             # [DATASHEET] ISO 4762 M5 (parts/joints/wrist_idler_screw)
    screw_len: float = 20.0               # [DESIGN] M5 x 20: from its head under the idler through the nut, its tip under the motor's face
    nut: NutSize = M5_NUT                 # [DATASHEET] ISO 4032 M5 (parts/joints/wrist_idler_nut)
    nut_fit: float = 0.2                  # [DESIGN] the channel: the nut's flats + this
    nut_floor: float = -2.0               # [DESIGN] the channel's floor (the nut's bearing face): 3 of web under it (DEFAULT's web)


@dataclass(frozen=True)
class WallSplitParams:
    """[DESIGN] j2_link printed in two parts (lib/forearm/link.py build_link, build_wall_bracket): whole, the roll wall
    stands upright on the web while the wrist boss lies flat on it, so one of their round features always prints on its
    side. The WALL BRACKET (parts/joints/j2_wall_bracket) is the wall, its two gussets and a tongue - the web's top half
    (above the web's mid-plane, lib/forearm/layout.py lap_z) from the wall's wrist face to lap_x - and prints on the
    wall's elbow face; j2_link keeps the rest, the web with its end stepped down under the tongue, and prints on its
    underside: every round feature of both stands upright as it prints. The lap is held by screws up from the web's
    underside (parts/joints/wall_bracket_screws, the heads flush in counterbores) into nuts in hex pockets in the
    tongue's top face (parts/joints/wall_bracket_nuts), and by the wrist motor's two front screws, which pass through
    it; the web's lower half bears on the wall's wrist face below the tongue."""

    lap_x: float = -72.5                  # the tongue's end, the web's step: midway between the wrist motor's front bolt holes'
    #                                       far edge (x -71.2: they run through both halves) and its pilot hole (x -73.85)
    screw_points: tuple = ((-61.0, 8.0), (-61.0, -8.0), (-67.0, 0.0))   # (x, y) in j2_link's frame: where the web is whole
    #                                       (the wall's corner facets thin its lower half past |y| 12.4 at the wall) - two by the
    #                                       wall either side of the wall's bottom screw, the third under the motor's face
    screw: ShcsSize = M3_SHCS             # [DATASHEET] ISO 4762 M3, the heads in counterbores head_h deep: flush with the underside
    screw_len: float = 8.0                # [DESIGN] M3 x 8: from the counterbore's floor through both halves, the tip flush with the
    #                                       tongue's top face, through the whole nut
    head_dia: float = MOTOR_40.motor_bolt_head_dia + PETGTolerances().bolt_clearance_add   # 5.7 [DESIGN] the counterbores: the
    #                                       wrist motor's screws' beside them (MotorHoleParams.pocket_dia)
    bolt_dia: float = M3_CLEAR            # 3.4, through both halves
    nut: NutSize = M3_NUT                 # [DATASHEET] ISO 4032 M3 (parts/joints/wall_bracket_nuts)
    nut_fit: float = 0.2                  # [DESIGN] the hex pockets: the nut's flats + this, a corner along x (up as the bracket prints)


@dataclass(frozen=True)
class MotorHoleParams:
    """[DESIGN] A motor on round holes through a printed plate (its belt's idler tensions the belt, so its centre distance
    is fixed): the pilot boss's hole and the NEMA 17 square's four M3 clearance holes about the motor's axis, held by 4
    socket head cap screws through them from the plate's far face, the heads flush in counterbores - the drive motor's
    head pockets and thread (lib/cycloidal/params.py MotorParams). The wrist-pitch motor's through j2_link's web
    (ForearmConfig.holes, parts/joints/wrist_motor_screws: the web 11 thick), the roll motor's through the roll frame's
    plate (RollDriveParams.motor_holes, parts/joints/roll_motor_screws: pad_t)."""

    pilot_dia: float = 22.3               # the Ø22 pilot boss (SlotParams.centre_w)
    bolt_dia: float = M3_CLEAR            # 3.4
    bolt_half: float = NEMA17_BOLT_SP / 2.0   # 15.5: the 31 mm square
    screw: ShcsSize = M3_SHCS             # [DATASHEET] ISO 4762 M3, the heads in counterbores head_h deep: flush with the underside
    pocket_dia: float = MOTOR_40.motor_bolt_head_dia + PETGTolerances().bolt_clearance_add   # 5.7 [DESIGN] the counterbores:
    #                                       the drive's motor plate's head pockets
    thread: float = MOTOR_40.bolt_hole_depth - MOTOR_40.motor_bolt_thread_margin   # 4.0 [DESIGN] the screws this far into the
    #                                       motor's tapped holes - the drive's rule (lib/params.py J1_MOTOR_SCREW_THREAD)


@dataclass(frozen=True)
class RollIdlerParams:
    """[DESIGN] The roll belt's tensioner (cad/AGENTS.md "Belts"): a smooth GT2 idler (parts/joints/gt2_idler_20t) on the
    belt's back on its return run (the ring back to the motor's 20T), level with the belt, pushed into the loop until the
    stock roll_belt fits the design's centre_distance (lib/belts.py idler_on_run; lib/forearm/layout.py roll_belt_loop,
    roll_idler_xy). It stands on a printed spacer (parts/joints/roll_idler_spacer: the frame prints front face down, so
    no riser grows from the face - the spacer's riser stands on it, its land under the idler's bearing inner ring, as on
    the elbow, base_yaw and wrist idlers) on an M5 SHCS down from its top (parts/joints/roll_idler_screw) through the
    idler, the spacer and the plate's slot into a nut (parts/joints/roll_idler_nut) held flats-on in a channel under the
    face, closed at both ends: the slot and the channel run along N (module X, the push), from `slot`'s out end to its
    in end to tension the belt, and the spacer and the nut slide with the screw (turned from above). The nut goes in
    from the motor's pocket before the motor (entry: a recess in the plate's inner face over the pocket's top edge,
    then along +Y into the channel), the pocket's far face set back to the channel over its upper part (setback_h), so
    the way is open from below all the way in."""

    along: float = 31.7                   # its axis this far from the motor's along the belt's centre line, toward the ring: the
    #                                       nut's channel 5.3 off the motor's pocket, the idler 3.7 off the ring's flange
    slot: tuple[float, float] = (-8.0, 3.0)   # the plate's slot and the nut's channel along module X (the push) from its place:
    #                                       out of the loop (the slack end: the stock belt 8.5 slack there, to put it on) and
    #                                       into it (the tight end: the idler's flange 3.8 off the belt's far run there, 3 at +3.8)
    riser_dia: float = 12.0               # the spacer's riser, on the frame's front face (3.25 of wall round the M5's hole)
    land_dia: float = 7.0                 # [ESTIMATE] its land on the riser's top: the idler's bearing inner ring only (IdlerParams.land_dia)
    land_h: float = 1.0                   # the land over the riser: the idler's flange clear of the riser
    slot_w: float = M5_CLEAR              # the axle's hole through the spacer, and its slot through the plate on down past its tip
    screw: ShcsSize = M5_SHCS             # [DATASHEET] ISO 4762 M5 (parts/joints/roll_idler_screw), its head on the idler's top
    screw_len: float = 20.0               # [DESIGN] M5 x 20: through the idler, the spacer, the roof and the nut, its tip 2 pitches+ past it
    nut: NutSize = M5_NUT                 # [DATASHEET] ISO 4032 M5 (parts/joints/roll_idler_nut)
    nut_fit: float = 0.2                  # [DESIGN] the channel: the nut's flats + this, its height + this
    roof: float = 3.0                     # [DESIGN] the plate over the channel: the nut's bearing face pulled up against it
    tip_clear: float = 2.75               # [DESIGN] the screw's hole on past its tip - deep enough for an M5 x 25 as well
    entry: float = 4.25                   # [DESIGN] the nut's way in: its recess starts this far inside the pocket's top edge - 3 under the
    #                                       motor's face - and runs on into the channel
    setback_h: float = 32.0               # [DESIGN] the motor pocket's far face set back to the nut channel's near side from the plate
    #                                       (the motor's face) this far down, then 45 deg back to the face (prints without support):
    #                                       the nut's way open from below into the channel; the face's lower part stays, for the
    #                                       walls at the pocket's rear corner and to the back panel's opening (layout.py roll_idler_setback)


@dataclass(frozen=True)
class BackPanelParams:
    """[DESIGN] The roll frame's removable back panel (parts/joints/forearm_roll_back_panel): a plate standing `proud`
    out of the frame's rear face (the rear line, lib/forearm/roll.py rear_line) over a step `t` deep cut across the
    face's full width, from the tower's top - the panel's top corners cut to the tower's octagon - down to `bottom`,
    just under the shaft's bay: its opening is the bay's bore where it meets the face, nothing grown below it, so the
    panel covers the bay alone (the shaft and its clamp nuts are reached with it off). Under the step's bottom edge the
    rear face runs on `ledge` (the edge the panel sits on), then the frame's rear drops straight down, one vertical face
    (lib/forearm/roll.py profile), the MKS board out past it. The panel is a plate `t` thick lifted `proud` off the
    step's floor - the room behind it that much deeper - closed by a skirt skirt_w wide down its outline to the floor:
    its sides carry the frame's side faces on, its top end and top corners the tower's facets, square to the face at
    its bottom, the arm's edge chamfer (lib/style.py EDGE_CHAMFER) round its outer face. The elbow motor's stack (its
    gearbox nearest) passes it at the elbow's lower limit (tests/forearm/test_roll_drive.py). It is held by magnet pairs
    (parts/joints/roll_back_magnets) - one disc in a pocket in the step's floor, one in a pocket in a post (skirt_w round
    it) under the plate, each pressed to its pocket's bottom, both where they were with the panel flush -, and set by the
    step's bottom edge: no locating rim (the user's choice). A grill of straight slots up the face (lib/style.py
    GRILL_SLOT / GRILL_PITCH) is cut through it over the bay, grill_inset inside the bore, the turning shaft behind it.
    A keyhole lets the cables out (the user's pick of three): cable_w wide, its round end centred on the roll axis, from
    there down out through the panel's bottom edge, cut through square to the face - the cables leave the rotor's bore
    straight back along the axis and turn down in it, and the panel lifts off over them still plugged in; the grill's
    slots stop grill_clear short of it. Positions on the rear face are (x, s): module x, and s along the face from the
    point where the roll axis meets it, up toward the tower's top (lib/forearm/roll.py back_face)."""

    t: float = 2.5                        # the step's depth, square to the rear face = the plate's thickness
    proud: float = 3.0                    # the plate's outer face out past the rear face (the user's pick of 0.6 .. 3.0)
    skirt_w: float = 1.6                  # the skirt down the outline to the step's floor, and the posts round the magnets' pockets
    #                                       (4 perimeters of a 0.4 nozzle)
    post_join: float = 1.0                # a post nearer the skirt than this is joined to it (no slit a nozzle cannot print)
    bottom: float = -32.0                 # the step's bottom edge (s): just under the bay's bore, which meets the face down to
    #                                       s -28.2 (bay_r / the face's slope) - the skirt across the panel's bottom under it
    ledge: float = 2.0                    # the rear face run on under the step's bottom edge (the edge the panel sits on: 2.1 of
    #                                       frame under its corner at the step's floor) before the frame's vertical face
    gap: float = 0.2                      # the panel's bottom edge off the step's
    side_clear: float = 0.1               # the panel's sides and top inside the frame's side faces and the tower's top
    magnet_dia: float = 3.0               # [DATASHEET] N52 NdFeB disc magnet, 3 x 2 mm (parts/joints/roll_back_magnets) - small enough for the
    magnet_t: float = 2.0                 #             upper pair to fit beside the bay now that the tower's top corners are faceted
    pocket_dia: float = 3.2               # each magnet's pocket (glued in, pressed to its bottom) ...
    pocket_depth: float = 2.1             # ... in the step's floor and in the panel's inner face: 0.4 of the panel outside it
    magnet_points: tuple = ((-26.8, 13.6), (26.8, 13.6), (-21.25, -20.0), (21.25, -20.0))   # (x, s): the upper pair beside the
    #                                       bay's bore, as high as the tower's octagon leaves room (1.54 of wall to its facets, 1.57 to
    #                                       the bore, 1.6 to the side faces); the lower pair beside the bore's lower half, 1.6 off it
    #                                       on the face (its half width at s -20, 18.05, + 1.6 + the pocket's radius)
    grill_inset: float = 3.5              # the grill's field (lib/forearm/roll.py back_grill) this far inside the bay's bore - and
    #                                       as wide over the bay: the tower's octagon about the roll axis, its flats at the field's half
    #                                       width (where the locating rim's inner edge stood, 1.6 in)
    grill_w: float = GRILL_SLOT           # the grill's slots (lib/style.py), up the face, through ...
    grill_pitch: float = GRILL_PITCH      # ... at this pitch, one on the roll axis' line
    cable_w: float = 2 * GRILL_PITCH + GRILL_SLOT   # the cables' keyhole (lib/forearm/roll.py back_keyhole), 10 wide: the
    #                                       three middle slots and their ribs, so a rib as wide as the grill's stays each side
    grill_clear: float = 1.6              # the grill's slots stop this far short of the keyhole (the wrist panel's)


@dataclass(frozen=True)
class RollHomeParams:
    """[DESIGN] The forearm_roll home sensor (docs/open_issues.md, the home sensors) - the user's pick (B3) of six previews:
    a KY-003 hall module (parts/joints/ky003_hall_sensor, lib/sensors.py) behind the roll shaft in the frame's bay, under
    the back panel - nothing shows outside -, facing a Ø magnet_dia x magnet_t N52 disc pressed to the floor of a pocket
    in the shaft's rear face (parts/joints/roll_home_magnet, its south pole out), which stands over the chip at
    forearm_roll `home_deg`
    (lib/params.py FOREARM_ROLL_HOME_DEG). The magnet at magnet_deg (+X in the zero pose), between the rotor clamp's
    nuts; the chip at chip_r, home_deg round from it, its board unturned (its header toward
    the side face, +X), the board's tallest part (the header) run_gap off the shaft. The KY-003 on a printed carrier
    (parts/joints/roll_home_carrier): the board's plate, a leg back and down inside the bay's bore to its foot, which
    stands on the bore's floor (its underside the bore's own curve) - nothing holds it down or locates it: the carrier is
    not the bracket on the arm (docs/open_issues.md, the home brackets). No screw into the frame (the home sensors' rule
    asks for M3 into a nut or an insert: the user's choice). The frame has no wire hole for the sensor's lead: it leaves the
    bay through the back panel's keyhole (BackPanelParams cable_w; docs/open_issues.md). The board by its two holes on 2 M2 up through
    the plate (heads under it) into nuts on its component side. Prints on its -X side (the M2 holes teardrops). Frames:
    the module frame (lib/forearm/roll.py home_*); the leg's foot's (x, s, depth) as the back panel's (roll.py back_point)."""

    home_deg: float = -162.5              # the magnet over the chip: its zone (+/-12.8 .. 20.4 deg at chip_r) runs 9.3 past the
    #                                       -166 end or more; homing stops at -149.7 .. -142.1 (tests/forearm/test_roll_home.py)
    strip_deg: float = -160.0             # where the chip stood when the carrier's leg was laid out: its leg and foot laid out
    #                                       from there (home_strip_x), its plate and the board on it following home_deg
    magnet_deg: float = 0.0               # the magnet round the roll axis in the zero pose: at +X, midway
    #                                       between two of the rotor clamp's nuts (clamp_angle_deg 45)
    chip_r: float = 15.5                  # the magnet's middle and the hall element off the roll axis: inside the shaft's Ø40
    #                                       flange with 1.45 of wall, 3.5 off the clamp nuts' pockets
    air: float = 2.0                      # the shaft's rear face .. the chip's branded face: the KY-003's header stands 1.02 over
    #                                       the chip, so it keeps 0.98 off the turning shaft
    magnet_dia: float = HOME_MAGNET_DIA   # [DESIGN] the arm's one home magnet, a Ø6 x 2 N52 disc: 85 mT at the chip, from the
    magnet_t: float = HOME_MAGNET_T       # bottom of its pocket
    pocket_fit: float = 0.05              # the magnet's pocket in the shaft's rear face, on the radius (pressed in) ...
    pocket_depth: float = 3.0             # ... this deep - cut for the Ø6 x 3 disc it held first: the Ø6 x 2 pressed to its floor,
    #                                       its pole face pocket_depth - magnet_t in from the rear face, so the shaft stays as printed
    # the carrier: the board's plate (in the KY-003's frame), the leg, its foot on the bay's floor
    plate_x: tuple = (-2.0, 9.0)          # the board's plate along the KY-003's x: past its sensor end (under the chip's leads) ...
    plate_w: float = 18.0                 # ... this wide (the board 15) ...
    plate_t: float = 3.0                  # ... this thick under the board; the leg as thick
    lead_relief: tuple = (3.2, 5.2, 5.0, 1.5)   # the plate's slot under the chip's leads' tails: KY-003 x0, x1, its length
    #                                             across (y), its depth
    knee_s: tuple = (-19.0, -17.0)        # the leg's foot along the rear face (s), inside the bay's bore ...
    knee_depth: float = 12.0              # ... its far side this deep in from the rear face (plate_t thick); the foot under it down to
    #                                       the bore's floor
    board_screw: ShcsSize = M2_SHCS
    board_screw_len: float = 6.0          # through the plate (from head_seat up in it) and the board, 0.3 past the nut
    board_nut: NutSize = M2_NUT
    board_hole_dia: float = M2_CLEAR      # the teardrop's round: its peak toward +X (up as the carrier prints, on its -X side)
    head_clear: float = 0.3               # the M2s' heads' pockets under the plate (the leg runs back under the -Y one) ...
    head_seat: float = 0.5                # ... and the heads this far up into the plate, counterbored: the +Y one clear of the
    #                                       back panel's inner face with the board 0.64 nearer it (home_deg past strip_deg)


ROLL_FRAME_R = 30.0   # [DESIGN] the roll frame's half width round the roll axis: its underside (6.0 over the upper arm's flat top),
#                       its side (+N) face and its tower's top - the frame symmetric about the roll axis, bearing 2's seat centred
#                       in its front face -, the forearm wall's radius (RollEndParams.wall_od / 2): the frame flush with the
#                       round parts that turn about the roll axis (RollDriveParams block_x, tower_y; tests/forearm/test_roll_drive.py test_stack)
ELBOW_INSET = 5.0     # [DESIGN] the roll frame and everything beyond the elbow this far along -N (toward the upper arm) from the
#                       capture (ForearmConfig.elbow_inset, lib/placements.py SHIFTS): the frame's underside 6.0 over j1_link's flat
#                       top (the capture's 11.0, the SolidWorks coupler's flange and boss between them), the elbow flange's post
#                       that much shorter - with the wrist's (lib/wrist/params.py PITCH_INSET) the gripper's roll axis in the
#                       plane of the base_yaw axis at home


@dataclass(frozen=True)
class RollDriveParams:
    """The forearm roll drive (assemblies/forearm_roll_drive.py; docs/forearm_roll.md): ONE printed FRAME (stator, the
    forearm_roll_block) that the elbow's output flange bolts to (its own part, elbow_flange), round a rotor split in two at bearing 1 (each bearing
    pressed on its own piece's journal from its own end). The roll motor sits ON the elbow axis, the roll axis
    centre_distance above it (= the arm's elbow offset, ForearmConfig.elbow_offset): the stock roll belt round the motor's
    20T and the ring, an idler on its back on the frame's face taking up the rest (RollIdlerParams). The frame is
    one body round the motor: seen along the elbow axis an octagon about it (end_r, its flats round the upper arm's faceted end)
    hulled up to the tower round the roll axis - seen along the roll axis the tower is the forearm flange's octagon
    (tower_y), the front face's long edges faceted (front_facet) -, straight-sided, extruded from its underside (block_x[0]: under it the
    spigot that keys the elbow flange - a post (the SolidWorks j3_coupler's Ø40 journal carried up), the shoulder and the
    stub into j1_link's bore; the elbow 90T's screws run through it into nuts in the frame) to
    its side (+N) face, closed; the motor in a pocket open down through the octagon's bottom (it slides up into it; a
    groove inside each wall at its board's side headers), the pocket's front wall its plate (round holes: its 4x M3 from
    the front face, the heads flush in counterbores -
    motor_holes, parts/joints/roll_motor_screws), the block's one flat front face the plate's - the 20T's teeth level
    with the ring (the 20T hub out, pulley_gap), the plate pad_t thick behind the face - nothing stands proud of it, so the frame prints
    flat on it; the 6806 pair in the tower under it round the roll axis (lip apart, bearing 2's seat open through the
    face, its front face on it, the facets leaving the seat its wall), the shaft's bay behind them bored on through the frame's back, closed by
    a removable back panel flush with the rear face (back: BackPanelParams).
    Rotor: the PULLEY (forearm_roll_pulley: the integral 90T ring on its core, the Ø33 shoulder on down to bearing 2's
    inner ring, its hub through bearing 2 and its neck on to bearing 1's front face, its flat front face the forearm wall
    bolts onto - the roll's output) and the SHAFT (forearm_roll_shaft: a collar that holds bearing 1 - its journal
    through it, its flange behind it with the clamp's nuts); the rotor clamp - 4x M4 from the forearm
    wall's wrist face through the wall and both pieces into the shaft's nuts - holds the wall, the pulley, both inner
    rings and the shaft as one (the bearings' presses hold the rotor until the wall is on). MODULE FRAME: origin on the
    roll axis at the elbow axis' station
    (host (0, 0, axis_z)); +Z along the roll axis toward the wrist (host -X); +X = host +Z (N, away from the upper arm);
    +Y = host +Y = up in the arm's swing plane; the elbow axis runs along X through y = elbow_y (below the roll axis).
    Stations in that frame: layout.stack_positions(), the ring's set by the forearm wall (RollEndParams.wall_x), the
    motor's and the plate's by the ring, the bearings' by the plate's front face. Assembly: docs/forearm_roll.md section 4."""

    # bearings: 2x 6806-2RS back to back in the tower, a spacer (lip) between their outer rings (lib/bearings.py, the
    # elbow's pair): bearing 2 right under the ring, bearing 1 lip behind it; the pulley's hub meets the shaft's at bearing
    # 1's front face, so the shoulders space the inner rings as the lip spaces the outer ones
    bearing_bore: float = BEARING_6806_BORE    # [DATASHEET] 6806-2RS (61806), 30 x 42 x 7
    bearing_od: float = BEARING_6806_OD
    bearing_width: float = BEARING_6806_WIDTH
    seat_add: float = 0.15                # [DESIGN] PETG press allowance on the seat diameter (cf. the drive's 6814 seat)
    journal_add: float = round(BEARING_6806_JOURNAL - BEARING_6806_BORE, 6)   # [MEASURE] 0.25, the shaft's journal's press in
    #                                       bearing 1's inner ring: a 0.20 journal's (forearm_roll_shaft prints at LAYER_H)
    pulley_journal_dia: float = BEARING_6806_JOURNAL_FINE   # [MEASURE] 30.2, the pulley's journal in bearing 2: the firm press of
    #                                       a 0.16 journal (forearm_roll_pulley prints at LAYER_H_FINE: its teeth)
    shoulder_dia: float = BEARING_6806_SHOULDER_DIA   # [DATASHEET] the rotor's shoulders bear on the inner rings only
    lip: float = 12.0                     # [DESIGN] the spacer between the pair's outer rings: 19 between their centres (9 with the elbow's 2 mm
    #                                       lip) - each bearing takes the forearm's bending moment over twice the span; bearing 1, the shaft
    #                                       that much deeper, its flange inside the rear line (tests/forearm/test_roll_drive.py)
    lip_id: float = 37.6                  # [DESIGN] j1_link's elbow lip (37.64): clear of the pulley's neck and the shoulders' Ø33
    run_gap: float = 1.0                  # [DESIGN] the pulley's Ø44 core over bearing 2 and the frame's front face (the pulley's Ø33 shoulder spans it)
    # the frame: x along N (its underside at -X, 6.0 over the upper arm's flat top, host z -11), y up in the swing plane
    # (the motor below the roll axis, -Y), z along the roll axis
    block_x: tuple = (-ROLL_FRAME_R, ROLL_FRAME_R)   # [DESIGN] host z -5 .. 55: the underside (the web's plane) .. the side (+N) face,
    #                                       symmetric about the roll axis
    end_r: float = 42.0                   # [DESIGN] the octagonal end about the elbow axis: its flats this far off it - the least is the
    #                                       motor pocket's top corners (36.75 off it) + 5 of wall, 41.75, and the lip's 5 (41;
    #                                       tests/forearm/test_roll_drive.py); j1_link's round end (ArmParams.end_r) inside it,
    #                                       6 proud of it -, its corners end_r / cos(22.5 deg) = 45.5 out (the elbow motor's board
    #                                       sweeps 56.5 out)
    end_sides: int = SIDES                # [DESIGN] the end's polygon (lib/style.py): an octagon, a flat on each axis (the front face's plane, the end, the bottom)
    #                                       - its rear cut off by the frame's vertical face under the back panel (BackPanelParams.ledge),
    #                                       its bottom by end_bottom
    end_bottom: float = 29.0              # [DESIGN] the frame's bottom this far under the elbow axis: 1 under the roll motor's connector
    #                                       (28 under it), 7.5 under the MKS board, 9 under the elbow flange's post (post_dia / 2) -
    #                                       the octagon's flat 13 lower held nothing (roll.py profile)
    bottom_facet: float = 8.0             # [DESIGN] the bottom's two corners (at the front face and at the vertical face) cut at 45 deg,
    #                                       this along each face - the octagon's facets carried on; the front one the most that leaves
    #                                       1.87 of wall round the lower motor screws' counterbores (over 4 perimeters, 1.6)
    tower_y: float = ROLL_FRAME_R         # [DESIGN] the tower's top over the roll axis, as far as the underside and the side face: the bay + 4.4;
    #                                       seen along the roll axis the tower is the forearm flange's octagon (end_sides, these flats -
    #                                       RollEndParams.wall_od / 2), its two top corners cut to its diagonal flats, 4.4 off the bay
    #                                       like the flats (roll.py tower_section)
    rear_line_r: float = 3.0              # [DESIGN] the rear line (the outline from the end up to the tower's top): tangent to the end_r
    #                                       circle and to a circle this radius in the tower's rear-top corner - where the round end's hull ran,
    #                                       the outline the elbow motor's stack passes nearest at the elbow's lower limit (lib/params.py
    #                                       ELBOW_PITCH_LIMITS_DEG; tests/forearm/test_roll_drive.py); the octagon's corner behind it cut
    #                                       off, the tower's corners sharp (roll.py rear_line)
    rear_in: float = 2.0                  # [DESIGN] the rear line moved this far in, square to itself, the back panel with it: the shaft's
    #                                       flange 2.12 inside it at any roll (the test's 2.0 the limit), the panel 2.63 off the turning shaft
    #                                       and 1.35 off the home sensor's screws
    tower_rear: float = 0.75              # [DESIGN] the tower's rear in the profile (module z): where it stood behind the shaft's bay before the
    #                                       bay was bored through the back - it anchors the rear line (rear_line_r), the outline the elbow
    #                                       motor's stack passes nearest at the elbow's lower limit, so it stays
    web_t: float = 7.0                    # [DESIGN] the pocket's floor (the cradle's) over the underside: 2 mm under the motor's -N side
    side_t: float = 7.0                   # [DESIGN] the side (+N) wall over the pocket, as thick as the floor: the side face closed, the pocket open
    #                                       through the bottom instead
    pocket_clear: float = 0.75            # [DESIGN] round the motor + board in the pocket
    pocket_rear: float = 2.5              # [DESIGN] the pocket's back behind the board's cover (layout.motor_pocket) - behind the frame's
    #                                       vertical face now (roll.py rear_drop), so it shapes nothing: the motor + board slide in from
    #                                       behind along the motor's axis, the shaft through the pilot hole (no slit in the plate)
    motor_drop: float = 2.25              # [DESIGN] the plug grooves run this far behind each side header (layout.plug_slots) - from when
    #                                       the motor slid up from the bottom this far back (its pilot boss, pilot_height, under the
    #                                       plate + 0.25); behind the frame's vertical face now, so it shapes nothing
    front_facet: float = 4.9              # [DESIGN] the front face's two long edges (with the underside and the side face) faceted this far at
    #                                       45 deg, end to end, straight: the most that leaves 4 of wall round bearing 2's seat where it opens
    #                                       through the front face (block_x[1] - front_facet - its radius = 4.025), so the seat needs no boss
    #                                       standing out of the facets (bearing 2's front face is on the front face: layout.py stack_positions);
    #                                       the pocket's corners and the motor screws' counterbores further inside them (roll.py front_facets)
    bay_r: float = 25.6                   # [DESIGN] the shaft's bay behind bearing 1, bored on through the frame's back (the rear line):
    #                                       the shaft, bearing 1 pressed on it (r 21), goes in along the axis from behind
    # the elbow flange under the frame's underside (module -X) about the elbow axis (y = elbow_y), where j3_coupler#1 was
    # (host z = module x + axis_z): the post, the shoulder, the stub - over j1_link's Ø42 bore, never over its flat top
    # (the SolidWorks coupler's Ø78 flange and Ø62 boss turned in the Ø80 recess the top had: lib/upper_arm/params.py).
    # Its own printed part (elbow_flange, printed on the stub's end: its round faces print as circles, where on the frame -
    # printed front face down for its 6806 seats - they lay on their side), keyed by the frame's spigot in its top's
    # recess and clamped to the frame by the elbow 90T's screws
    post_dia: float = 40.0                # [REFERENCE] the coupler's Ø40 journal, carried up to the underside: one post over j1_link's
    #                                       Ø42 bore, clear of the flat top at any elbow angle
    post_x: tuple = (-40.3 + ELBOW_INSET, -ROLL_FRAME_R)   # [DESIGN] host -10.3 (0.7 over the upper elbow bearing, its outer ring too) ..
    #                                       the underside (host -5): 5.3 long, the frame ELBOW_INSET nearer j1_link than the capture
    post_chamfer: float = EDGE_CHAMFER    # [DESIGN] its foot's 45 deg chamfer (lib/style.py): its edge 2.26 off the bore's rim
    step_dia: float = BEARING_6806_SHOULDER_DIA   # [DESIGN] an inner-ring shoulder on the post's face, down onto the upper elbow bearing ...
    step_x: tuple = (-41.0 + ELBOW_INSET, -40.3 + ELBOW_INSET)   # [DESIGN] ... host -11 .. -10.3
    stub_dia: float = BEARING_6806_JOURNAL   # [MEASURE] 30.25, in the upper of the elbow's 6806-2RS pair (lib/mounts.py bearing_6806#3; the
    #                                       90T's hub in #4): a 0.20 journal's press (the capture's coupler had the bore's 30.0)
    stub_x: tuple = (-47.0 - PULLEY_SEAT_SHIFT + ELBOW_INSET, -41.0 + ELBOW_INSET)   # [REFERENCE] host -20 .. -11: the capture coupler's
    #                                       end (-47) on through the lip to the re-seated elbow 90T, which bolts flat onto it (its 2 mm in the lip
    #                                       space the inner rings) - 9 long, as the wrist's (lib/wrist/params.py FlangeParams)
    pin_bore_dia: float = 12.5            # [REFERENCE] the coupler's through bore
    pin_bore_x: tuple = (-47.0 - PULLEY_SEAT_SHIFT + ELBOW_INSET, -37.0)   # [DESIGN] from the stub's end, blind (5 under the recess's floor)
    spigot_af: float = 32.0               # [DESIGN] the frame's key under its underside: an octagon about the elbow axis (end_sides, a flat on
    #                                       each axis), this across flats - 4 inside the post, its corners 2.1; the nuts' outer flats 1.425 inside it
    spigot_h: float = 2.0                 # [DESIGN] ... standing this far under the underside, in the flange's recess (spigot_h deep)
    spigot_fit: float = 0.15              # [DESIGN] the recess over the spigot, a side (printed to printed: a slip, it centres the flange)
    pulley_bolt_r: float = 11.0           # [REFERENCE] the elbow 90T's 4x M4 at r 11 (the SolidWorks coupler's pattern) ...
    pulley_bolt_deg: float = 45.0         # [DESIGN] ... turned off the axes, the elbow 90T with it (lib/mounts.py)
    pulley_bolt_dia: float = M4_CLEAR     # [DESIGN] 4.4, M4 clearance up through the spigot to the nut seat (the frame prints front
    #                                       face down: on their side) ...
    flange_bolt_dia: float = M4_CLEAR_UPRIGHT   # [MEASURE] ... 4.2 through the flange, which prints on its stub's end: upright
    pulley_hub_len: float = GT2_PULLEY_90T_FACE_Y[1] - GT2_PULLEY_90T_FACE_Y[0]   # [REFERENCE] 21.4, the 90T's length through its bolt holes:
    #                                       the screw heads sit in its counterbores (parts/joints/elbow_pulley_screws)
    pulley_screw_len: float = 35.0        # [DESIGN] M4 x 35 (ISO 4762) from the floors of the pulley's counterbores
    #                                       (GT2_PULLEY_90T_HEAD_SEAT under its outer face), through the flange into the frame (the wrist's
    #                                       FlangeParams.pulley_screw_len the same, its 90T's heads 2 higher: gt2_pulley_90t_wrist)
    nut_af: float = M4_NUT_SIDE_PRESS_AF  # [MEASURE] 7.15, the M4 nuts' (ISO 4032, s 7) hex channels: a press, printed on their side
    nut_t: float = M4_NUT.h               # [DATASHEET] 3.2, ISO 4032 M4 nut height (parts/joints/elbow_pulley_nuts)
    nut_seat_x: float = -ROLL_FRAME_R - 2.0 + 1.0   # [DESIGN] in the frame's spigot, 1 of it between each nut and the flange (spigot_h
    #                                       under the underside): the 90T, the flange and the frame one clamp; the screw ends 2 pitches past its
    #                                       nut, 3.4 under the motor's pocket
    nut_channel_past: float = 1.0         # [DESIGN] each channel runs up from its seat through the floor into the motor's pocket, this far past
    #                                       the floor: the nuts drop in from the pocket before the motor
    # the rotor: the pulley (the ring on its core, its hub through bearing 2, its neck on to bearing 1, its flat front face)
    # and the shaft (a collar that holds bearing 1: its journal through it, its flange behind it)
    bore: float = 12.5                    # [DESIGN] the cable bore through both and the forearm wall (the elbow 90T's bore,
    #                                       lib/pulley/params.py bore_dia): the clamp's M4 sit between it and the journals, 3.15 of wall to it
    neck_dia: float = 29.9                # [DESIGN] the pulley's hub between the bearings: under the 6806's bore, so bearing 2 slides over it onto
    #                                       its journal; 1.35 of wall outside each clamp screw (clamp_circle_dia)
    ring_core_dia: float = 44.0           # [DESIGN] the pulley's core under the ring (the ring is an annulus fused on it), from the ring's rear
    #                                       flange: under it the Ø33 shoulder on down to bearing 2, the flange 1.5 over the frame's face
    collar_od: float = 40.0               # [DESIGN] the shaft's flange behind bearing 1's Ø33 shoulder
    # the rotor clamp: 4x M4 from counterbores in the forearm wall's wrist face through the wall, the pulley and the shaft
    # into nuts in the shaft's flange - the wall, the pulley, both inner rings and the shaft as one; the screws centre the
    # wall on the roll axis
    clamp_circle_dia: float = 23.0        # [DESIGN] in the hubs, between the bore and the journals (to the journal 1.5 in the pulley's Ø30.2,
    #                                       1.525 in the shaft's Ø30.25; 1.35 by the pulley's neck)
    clamp_angle_deg: float = 45.0         # [DESIGN] the first screw's angle about the roll axis (the four 90 apart)
    clamp_screw: ShcsSize = M4_SHCS       # [DATASHEET] ISO 4762 M4 (parts/joints/roll_clamp_screws)
    clamp_pitch: float = M4_PITCH         # [DATASHEET] its coarse thread: the nut 2 pitches short of the tip
    clamp_bolt_dia: float = M4_CLEAR_FINE   # [MEASURE] 4.2, the clearance through the three, upright: the pulley's at 0.16, the shaft's
    #                                       and the wall's at 0.20 (M4_CLEAR_UPRIGHT, the same size)
    clamp_screw_len: float = 50.0         # [DESIGN] M4 x 50 from its counterbore's floor in the wall: the tip at the shaft's rear face (which
    #                                       it sets)
    clamp_head_clear: float = 0.25        # [DESIGN] the wall's counterbores round the heads (on the radius) and over them: the heads that far
    #                                       under the wall's wrist face
    clamp_nut: NutSize = M4_NUT          # [DATASHEET] ISO 4032 M4, in the shaft's flange: its pocket open to the rear face, the nut 2 pitches
    #                                       short of the tip (parts/joints/roll_clamp_nuts)
    clamp_nut_af: float = M4_NUT_UPRIGHT_PRESS_AF   # [MEASURE] 7.1, each nut's pocket: a closed hex, a flat toward the bore
    #                                       (lib/geom.py nut_pocket) - the upright press, the shaft printed rear face down
    #                                       (the pockets open on the bed); 1.70 of wall to the bore
    # the 90T ring (integral to the pulley; the 20T is flanged on its hub side only, so the ring carries two flanges)
    ring_teeth: int = 90
    ring_width: float = 7.0               # [DATASHEET] 6 mm belt
    ring_flange_dia: float = 59.19        # [REFERENCE] the SolidWorks 90T's flanges
    ring_flange_t: float = 1.2
    # the motor: ON the elbow axis, under the tower, centred on the roll axis in X, body toward the elbow (-Z), shaft
    # toward the wrist, turned motor_spin_deg about its axis so its cable connector and the board's motor header point down
    # (-Y) into the open bottom - their short wire in the opening; the pocket's front wall (the plate, normal to Z, in front
    # of it) carries it on round holes, its 4x M3 from the front face (the idler tensions the belt: the motor does not slide)
    motor: MotorParams = MOTOR_40
    motor_holes: MotorHoleParams = MotorHoleParams()   # [DESIGN] the plate's pilot hole and the 31 mm square's 4 M3 holes, the screws'
    #                                       counterbores in its front face (the wrist-pitch motor's on j2_link's web)
    motor_spin_deg: float = 0.0           # [DESIGN] about the motor axis: the connector (the motor frame's -Y) -> module -Y, down into the opening
    board_w: float = MKS_SERVO42D_W       # [REFERENCE] 43: the MKS board's cover square (in the pocket with the motor)
    board_stack: float = MKS_SERVO42D_STACK   # [REFERENCE] 14.1: the board behind the motor's rear face
    # the board's side plugs face the pocket's walls, along X (the side wall, the floor): a groove inside each wall at them
    # (layout.plug_slots), from the header down out through the open bottom, so the motor + board slide up with the cables
    # plugged - each cable bent straight down at its plug, in its groove (layout.side_plug_room: the straight room it leaves)
    plug_clear: float = 0.5               # [DESIGN] the grooves round each side header's outline
    plug_skin: float = 1.0                # [DESIGN] the wall left outside each groove
    plug_corner: float = EDGE_CHAMFER     # [DESIGN] each groove's inside corner where its end wall meets its skin, cut at 45 deg (the
    #                                       groove opens at the frame's vertical face): it reaches past plug_clear into the plug's
    #                                       straight room, 1.0 off it (layout.side_plug_room) - the user's pick
    roll_belt: int = 280                  # [DESIGN] 280-2GT closed belt, 6 mm (a stock length, lib/belts.py STANDARD_2GT_LENGTHS): longer than the
    #                                       open loop at centre_distance - the idler takes up the rest
    centre_distance: float = 74.0         # [DESIGN] the ring's axis over the motor's (the elbow axis' depth under the roll axis = the arm's elbow
    #                                       offset, ForearmConfig.elbow_offset): the 280 belt with its idler (nearer than ~73 the idler meets the
    #                                       ring's flange and the belt's far run)
    idler: RollIdlerParams = RollIdlerParams()   # the roll belt's tensioner, on the frame's front face
    back: BackPanelParams = BackPanelParams()    # the removable back panel over the shaft's bay, on the frame's rear face
    home: RollHomeParams = RollHomeParams()      # the home sensor behind the shaft, under the back panel
    t20_hub: float = 10.95                # [REFERENCE] vendor 20T: its tooth band's centre from its hub face (7.45 + 3.5)
    t20_len: float = 14.45                # [REFERENCE] vendor 20T: hub face .. its far end
    t20_set_screws: tuple = (2.5, 5.5)    # [REFERENCE] vendor 20T: its two M3 set screws' holes, from its hub face
    # the 20T sits HUB OUT on the motor's shaft: its teeth toward the motor, its hub and set screws toward the wrist, out
    # in the open - so nothing of it stands between the frame's face and the teeth, and the belt runs low over the frame
    pulley_gap: float = 2.7               # [DESIGN] the 20T's far end (its teeth's end, toward the motor) over the frame's front face - set
    #                                       with a 2.7 gauge on the face; the motor's shaft (shaft_length) then reaches 0.35 past its set
    #                                       screws' holes (tests/forearm/test_roll_motor_screws.py)
    pad_t: float = 7.0                    # [DESIGN] the plate's thickness: 4 under the motor screws' heads + their counterbores (head_h), the
    #                                       heads flush in the front face - the plate grown 3 toward the motor, the face kept; the screws:
    #                                       lib/params.py ROLL_MOTOR_SCREW_LEN

    @property
    def t20(self) -> float:
        """The 20T's tooth-band centre from the motor's mounting face: through the plate, the gap over its face, the teeth's
        half (the 20T hub out: its band's centre t20_len - t20_hub from its far end)."""
        return self.pad_t + self.pulley_gap + (self.t20_len - self.t20_hub)

    @property
    def elbow_y(self) -> float:
        """Module y of the elbow axis (along X): the whole centre distance below the roll axis - the motor sits on it."""
        return -self.centre_distance

    @property
    def motor_y(self) -> float:
        """The motor axis' module y: on the elbow axis (centred on the roll axis in X)."""
        return self.elbow_y


@dataclass(frozen=True)
class WristHomeParams:
    """[DESIGN] The wrist_pitch home sensor (docs/open_issues.md, the home sensors): the elbow's (lib/upper_arm/params.py
    ElbowHomeParams) on the forearm's wrist end - a KY-003 hall module (parts/joints/ky003_hall_sensor, lib/sensors.py) on a
    printed clip over the wrist boss's end (parts/joints/wrist_home_clip), facing the wrist 90T's outer face, and a
    Ø magnet_dia x magnet_t N52 disc glued on that face (its south pole out, `chip_x` / `chip_y` off the wrist pivot), which
    stands over the chip at wrist_pitch `home_deg` (lib/params.py WRIST_PITCH_HOME_DEG). Nothing on the arm changes. The
    wrist frame (wrist_link) turns FACE_GAP over the boss's top and sweeps right round it, so the clip has no top arm (the
    elbow's has): a cap round the boss's faceted end - its end flat and the two facets beside it, `gap` off them (they place
    it in plan), stopping top_clear under the top face -, a jaw under the boss short of the 90T's rim, the spine down the
    end flat outside the belt; below the pulley's face the spine turns in as a web to the board's plate, the KY-003 on it
    chip up, `air` under the magnet's pole face at home, its board along j2_link's +y (the forearm's side), its header and
    plug that way. Held by glue alone, the user's choice (the home sensors' rule asks for M3 into nuts or inserts). The board
    by its two holes on 2 M2 up through the plate (heads under it) into nuts on its component side - teardrop holes: the
    clip prints on its end-flat face, the holes across the print axis (the elbow's, the user's choice). The frames: in
    j2_link's part frame (the wrist pivot at web.wrist_x, the axis along +Z), through the wrist 90T's own for the magnet
    (its origin the belt's plane plus half its tooth band along the axis, pulley_x_deg: the capture's)."""

    home_deg: float = -144.0              # where the magnet stands over the chip: its zone (+/-9.1 .. 11.3 deg at r 23.8) runs 3.1
    #                                       past the -150 end or more, more than the +/-2.4 the glued magnet can sit off its mark
    chip_x: float = -22.0                 # the hall element this far along x from the wrist pivot (toward the end flat) ...
    chip_y: float = -9.0                  # ... and across it: r 23.77 - under the 90T's outer face, clear of its 4 counterbored M4s
    air: float = 1.5                      # the magnet's pole face .. the chip's branded face, at home
    magnet_dia: float = HOME_MAGNET_DIA   # [DESIGN] the arm's one home magnet, a Ø6 x 2 N52 disc
    magnet_t: float = HOME_MAGNET_T
    pulley_x_deg: float = -117.865052     # [REFERENCE] the wrist 90T's own +X in j2_link's frame, atan2(y, x) about the wrist axis:
    #                                       its pulley_bolt_deg (lib/wrist/params.py) and the capture's; its +Y is j2_link's -Z,
    #                                       its +Z at this + 90 (placements.json gt2_pulley_90t_wrist#1, j2_link#1;
    #                                       tests/forearm/test_wrist_home.py)
    gap: float = 0.2                      # the cap and the jaw off the boss's faces (the glue's)
    wall: float = 3.0                     # the cap round the end and the spine outside the end flat ...
    jaw_t: float = 2.8                    # ... the jaw under the boss
    jaw_r: float = 32.0                   # the jaw from here out: 2.4 off the 90T's rim (r 29.6)
    top_clear: float = 0.3                # the cap stops this far under the boss's top face (wrist_link turns FACE_GAP over it)
    cap_x: float = 22.0                   # the cap round the end from this far along -x from the wrist pivot: the end flat and part
    #                                       of each facet beside it
    spine_w: float = 16.0                 # the spine across (y), about the end flat's middle
    plate_x: tuple = (-2.0, 19.5)         # the board's plate along the KY-003's x: past the chip's end and the header's ...
    plate_w: float = 18.0                 # ... this wide (the board 15) ...
    plate_t: float = 3.0                  # ... this thick under the board
    relief_w: float = 2.0                 # the plate's slots across the pins' / the leads' row ...
    header_relief_len: float = 9.0        # ... along the header's 3 pins ...
    lead_relief_len: float = 5.0          # ... along the chip's 3 leads ...
    relief_past: float = 0.5              # ... this deeper than their tails
    board_screw: ShcsSize = M2_SHCS
    board_screw_len: float = 6.0          # through the plate and the board, 1.4 into the nut
    board_nut: NutSize = M2_NUT
    board_hole_dia: float = M2_CLEAR      # the teardrop's round: its peak toward +x (up as it prints, on its end-flat face)


@dataclass(frozen=True)
class ForearmConfig:
    roll: bool = False                     # end the forearm at the roll flange wall instead of the elbow disc
    motor_x: float = -118.0                # the wrist-pitch motor's axis [ESTIMATE] (lib/params.py J2_MOTOR_X)
    slide_range: tuple | None = (-141.5, -62.5)   # motor-axis x the slots allow (bolt pattern inside the side slots); None: round holes
    web: WebParams = WebParams()
    disc: ElbowDiscParams = ElbowDiscParams()
    boss: WristBossParams = WristBossParams()
    slot: SlotParams | None = SlotParams()   # the motor's slide through the web (None: round holes, MotorHoleParams)
    holes: MotorHoleParams | None = None     # the motor's round holes through the web
    sockets: SocketParams | None = SocketParams()   # None: no locating sockets
    roll_end: RollEndParams = RollEndParams()
    drive: RollDriveParams = RollDriveParams()
    idler: IdlerParams | None = None       # the wrist belt's idler under the web (None: no idler, its rib, slot and nut channel)
    elbow_offset: float = 0.0             # the roll axis' distance from the elbow axis along +Y (j2_link's, the module's): 0 = they cross
    #                                        (lib/placements.py SHIFTS moves the forearm and all beyond it across by DEFAULT - LEGACY)
    elbow_inset: float = 0.0               # the roll drive, the forearm and all beyond it this far along -N (j2_link's -Z) from the capture,
    #                                        toward the upper arm (lib/placements.py SHIFTS; ELBOW_INSET)
    roll_turn_deg: float = 0.0             # the forearm and everything beyond it turned this far about the roll axis (j2_link's +X) from the
    #                                        capture (lib/placements.py TURNS); the roll drive keeps its pose
    home: WristHomeParams | None = None    # DEFAULT: the wrist_pitch home sensor's clip over the wrist boss's end
    split: WallSplitParams | None = None   # DEFAULT: printed in two parts, the wall bracket lapped onto the web (None: one part)


LEGACY = ForearmConfig()     # the SolidWorks part, exactly

SHORTENING = 45.0   # [DESIGN] the wrist pivot this much nearer the elbow than the SolidWorks part's: the arm's reach
#                     is long for its NEMA 17 drives (the shoulder's and the elbow's holding torque)
WRIST_MOTOR_CENTRES = 80.0   # [DESIGN] the wrist-pitch motor's axis from the wrist pivot: the stock wrist belt's own centre distance
#                              (81.97) less 1.97, so its idler has 3.75 of belt to take up (IdlerParams.slot_y); nearer the wrist
#                              its board comes closer to wrist_link's frame at the wrist pitch's lower limit (WRIST_PITCH_LIMITS_DEG)
_ROLL_END = RollEndParams()
# [DESIGN] the web - and the wrist boss, the wrist on its bearings, the wrist belt with it - this much toward its belt
# side (-Z) from the SolidWorks part's: its underside level with the wall's round bottom, the belt that much further off
# the roll axis, the wall's face that hung below the web gone, the wall's bottom screw's head over the web's top face
# (lib/placements.py SHIFTS drops the wrist and what lies beyond)
WEB_DROP = LEGACY.web.z0 - (_ROLL_END.axis_z - _ROLL_END.wall_od / 2.0)   # 13
# [DESIGN] the web as wide as its belt cover's end (docs/design_language.md "Belts are covered"): round the wrist's 90T
# (lib/pulley DEFAULT flange_dia), turning inside it, COVER_CLEAR and COVER_WALL - 34.1 (the wall's flange 30)
_WEB = replace(LEGACY.web, wrist_x=LEGACY.web.wrist_x + SHORTENING,
               half_w=round(PULLEY_90T.flange_dia / 2.0 + COVER_CLEAR + COVER_WALL, 6),   # straight from the wall, no taper
               z0=LEGACY.web.z0 - WEB_DROP, z1=LEGACY.web.z1 - WEB_DROP)
# [DESIGN] the wrist boss's face cut down to the upper wrist bearing's face, flush with it as the elbow bearing is with
# j1_link's flat top: the SolidWorks seat was 1.5 deeper than the bearing (lib/wrist/params.py PITCH_INSET)
BOSS_TRIM = (LEGACY.boss.seat_z1 - LEGACY.boss.lip_z[1]) - BEARING_6806_WIDTH   # 1.5
_BOSS = replace(LEGACY.boss, dia=2.0 * _WEB.half_w,       # [DESIGN] as wide as the web: its faceted wrist end
                z1=LEGACY.boss.seat_z1 - WEB_DROP - BOSS_TRIM,   # [DESIGN] the bearing seat's top, flush with the bearing: wrist_link's
                recess_dia=None,                          #          coupler face FACE_GAP (2) off it, its post on the bearing - no recess
                seat_z1=LEGACY.boss.seat_z1 - WEB_DROP - BOSS_TRIM,   # the seat and its lip dropped with the web
                lip_z=(LEGACY.boss.lip_z[0] - WEB_DROP, LEGACY.boss.lip_z[1] - WEB_DROP),
                recess_z0=LEGACY.boss.recess_z0 - WEB_DROP)
# [DESIGN] the gussets from the corner facets' top edge at the wall - the flange's lower diagonal facet where it crosses
# the web's top face, the web's thickness above its bottom flat's corner (the facet one SIDES-th of a turn off level) -
# out to the flange's side flats: the facet meets their feet with no step, their outer faces carry the flats down
_RIB_Y = (round(_ROLL_END.wall_od / 2.0 * math.tan(math.pi / SIDES) + _WEB.thickness / math.tan(2.0 * math.pi / SIDES), 6),
          _ROLL_END.wall_od / 2.0)

# The forearm with the roll joint, SHORTENING shorter: the wall replaces the elbow disc - the plain faceted flange, its
# lower facets carried on along the web (RollEndParams.facet_len); the web runs straight from the wall to the wrist, the
# boss as wide as it, both WEB_DROP toward the belt side; the wrist-pitch motor sits WRIST_MOTOR_CENTRES from the wrist on round
# holes, its connector turned sideways (lib/mounts.py), the stock belt round an idler under the web (IdlerParams); the
# caps are gone, so are the sockets that located them. The roll axis runs
# elbow_offset above the elbow axis - the roll motor sits on the elbow axis, the drive's centre distance under the
# ring (the stock belt round its tensioner) - so the forearm and everything beyond it sit that far across (+Y). The forearm is turned half a turn about the
# roll axis from the capture: the wrist-pitch motor on the upper arm's side of the roll axis, the wrist belt on the
# other, the wrist and the gripper rolled with it; the wall's 4 bolts at 0 / 90 / 180 / 270 deg take the roll pulley as
# before.
DEFAULT = replace(
    LEGACY, roll=True, web=_WEB, boss=_BOSS,
    motor_x=_WEB.wrist_x + WRIST_MOTOR_CENTRES,   # -85
    slide_range=None, slot=None, holes=MotorHoleParams(), idler=IdlerParams(),
    sockets=None,
    roll_end=replace(_ROLL_END, wrist_belt_z=_ROLL_END.wrist_belt_z - WEB_DROP,   # the wrist belt dropped with the web
                     rib_y=_RIB_Y),
    elbow_offset=RollDriveParams().centre_distance,   # [DESIGN] 74: the roll drive's centre distance (the 280 belt with its idler)
    elbow_inset=ELBOW_INSET,                          # [DESIGN] 5: the roll frame 6.0 over j1_link's flat top
    roll_turn_deg=180.0,                              # [DESIGN] the wrist-pitch motor on the other side of the forearm
    home=WristHomeParams(),
    split=WallSplitParams(),                          # [DESIGN] the wall bracket on a lap: every round feature upright as it prints
)
