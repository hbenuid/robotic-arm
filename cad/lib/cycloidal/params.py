"""DriveConfig - every dimension of the shoulder's cycloidal drive (the drive's single source of truth).

Ported from cycloidal_drive@2f1f67d src/params.py (see docs/cycloidal_drive.md). Ten frozen
parameter groups - and an eleventh, ``ShellParams``, for the turning shell - aggregated by a frozen ``DriveConfig``; variants via ``dataclasses.replace``:

    cfg = replace(DEFAULT_CONFIG, housing=replace(DEFAULT_CONFIG.housing, edge_chamfer=0.0))

Port adaptations (all listed in docs/cycloidal_drive.md "Port notes"):
  * the builders' hard-coded numbers are now tagged fields (``motor_plate_shaft_bore``,
    ``lip_radial``, ``ring_pin_entry_chamfer_*``, ``pillar_*_w``, ``bolt_nut_af``,
    ``bridge_flange_add``, ``pilot_height``, ``motor_bolt_thread_margin``, ``motor_bolt_recess``,
    ``bolt_clearance_add``);
  * unused fields were dropped (ProfileParams.spline_tolerance, PETGTolerances.bearing_inner_shaft_sub
    / sliding_clearance_add, HousingParams.wall_thickness / motor_plate_wall, BearingParams.ecc_qty /
    inp_qty);
  * the interface dimensions the arm needs are re-exported by lib/params.py (CYCLOIDAL_*).
Two configurations: LEGACY_CONFIG is the port (what the CadQuery exports in reference/cycloidal/ were built
from); DEFAULT_CONFIG is what the parts build - it differs in HousingParams.bolt_count, in the gear's size
(RING_INSET: the ring-pin circle and the housing round it, smaller by the same amount), in its pillars' tips
(LUG_WALL: the housing nuts turned a flat outward, less plastic past them), in what turns (ShellParams: the carrier
held, the housing shell the output, 21:1), in the ring pins' holes' lead-in (HousingParams.ring_pin_entry_chamfer_*) and in
the discs' output-pin holes (DiscParams.output_pin_hole_dia).
Units: mm, degrees where named *_deg. The stack-up datum (Z=0) is the OUTER face of the motor plate
(the NEMA 17 mounting face); +Z runs through the drive toward the output hub.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from lib.fasteners import M4_CLEAR_UPRIGHT, M4_NUT_SIDE_PRESS_AF


@dataclass(frozen=True)
class GearParams:
    """Core gear geometry - spec section 1.1 & 1.2."""

    num_lobes: int = 20
    num_ring_pins: int = 21          # N + 1
    eccentricity: float = 1.5        # mm
    ring_pin_circle_dia: float = 108.0
    ring_pin_dia: float = 4.0        # h6 ground steel dowel
    ring_pin_length: float = 35.0    # 3.5 mm motor-plate engagement + 28 mm bore zone + 3.5 mm bearing-zone wall

    @property
    def ring_pin_circle_radius(self) -> float:
        return self.ring_pin_circle_dia / 2.0

    @property
    def ring_pin_radius(self) -> float:
        return self.ring_pin_dia / 2.0

    @property
    def disc2_phase_deg(self) -> float:
        """Disc-2 epitrochoid phase offset relative to disc 1, in degrees (-9).

        At orbit angle phi=pi (disc 2 sits opposite disc 1) the meshing kinematics require a disc
        rotation of -pi/N_lobes. It is baked into disc 2's PRINTED PROFILE (lib/cycloidal/disc.py),
        not applied as an assembly rotation, so the output-pin holes stay at the disc-local
        0/90/180/270 deg and line up with the stationary output pins after the (-e, 0) orbit
        translation. The two discs are therefore NOT interchangeable parts.
        """
        return -180.0 / self.num_lobes


@dataclass(frozen=True)
class DiscParams:
    """Cycloidal disc dimensions - spec section 1.2 & 1.3."""

    thickness: float = 10.0            # matches the 6003 bearing width: the bearing's seat, the stack's disc_thickness
    center_bore_dia: float = 35.10     # 35 mm bearing OD + 0.10 mm clearance
    inter_disc_spacer: float = 2.0
    output_pin_count: int = 4
    output_pin_circle_dia: float = 60.0
    output_pin_dia: float = 4.0        # 4 x 45 mm h6 dowel, captured in blind holes (the hub's; with the shell turning, the
    #                                    hub's and the motor plate's: layout.py output_pin_ends)
    output_pin_length: float = 45.0
    output_pin_hole_dia: float = 7.4   # 4 + 2*1.5 ecc + 0.4 clearance: 0.2 mm radial slack (the port's; DEFAULT_CONFIG's
    #                                    7.3: below)
    lobe_chamfer: float = 1.0          # 45 deg chamfer on the outer epitrochoid edges (lead-in, elephant foot)
    bearing_lip: float = 0.0           # [DESIGN] the disc's lip over its 6003's outer race: the disc this much thicker on
    #                                    its outer face (lobes too), the bearing's seat blind from the inner face; 0 = the
    #                                    port's through-bore
    bearing_lip_dia: float = 32.0      # [DESIGN] the lip's hole: over the outer race only - past its seal
    #                                    (BearingParams.ecc_seal_dia), inside the largest shoulder (ecc_shoulder_max_dia)

    @property
    def total_thickness(self) -> float:
        """The printed disc end to end: the bearing's seat + the lip (11; the port's 10)."""
        return self.thickness + self.bearing_lip


@dataclass(frozen=True)
class ShaftParams:
    """Eccentric shaft dimensions - spec section 1.4."""

    bearing_seat_od: float = 17.10     # light press in the 6003's 17 bore
    eccentricity: float = 1.5
    spine_od: float = 5.0              # shaft OD outside the lobe regions
    support_pin_dia: float = 5.0       # ground steel dowel (output-side 625 support)
    support_pin_length: float = 20.0
    support_pin_hole_depth: float = 11.0   # keeps a 1 mm wall to the 14 mm D-bore; pin 2 mm proud
    input_collar_od: float = 10.0      # enlarged input section around the D-bore
    d_bore_dia: float = 5.0            # motor shaft (clearance applied in the builder)
    d_bore_flat: float = 4.5           # the bore's flat lies d_bore_flat / 2 (+ d_bore_clearance_add) off the axis (motor.py)
    d_bore_depth: float = 14.0         # clears the 22 mm motor shaft past the 9 mm plate (13 + 1)
    bridge_flange_add: float = 6.0     # [DESIGN] bridge/retention flange OD = bearing_seat_od + this (the port's 23.10)

    @property
    def bridge_flange_od(self) -> float:
        return self.bearing_seat_od + self.bridge_flange_add


@dataclass(frozen=True)
class BearingParams:
    """All bearing dimensions - spec section 2."""

    ecc_bore: float = 17.0     # 6003-2RS eccentric bearings (x2)
    ecc_od: float = 35.0
    ecc_width: float = 10.0
    ecc_seal_dia: float = 31.2           # [DATASHEET] the 6003-2RS outer ring's seal recess (SKF D2): the seal inside it
    ecc_shoulder_max_dia: float = 33.0   # [DATASHEET] the largest bore of a shoulder against its outer ring (SKF Da max)
    out_bore: float = 70.0     # 6814-2RS output bearings (x2)
    out_od: float = 90.0
    out_width: float = 10.0
    out_inner_ring_od: float = 74.8   # [MEASURE] the 6814's inner ring out to its seal: 2.4 thick on the bought ones
    out_qty: int = 2
    inp_bore: float = 5.0      # 625-2RS eccentric-shaft support, output side (x1)
    inp_od: float = 16.0
    inp_width: float = 5.0


@dataclass(frozen=True)
class HousingParams:
    """Housing dimensions - spec section 5."""

    od: float = 140.0                  # sized for a 3 mm+ wall around counterbores / nut pockets
    bore_dia: float = 116.0
    edge_chamfer: float = 1.5          # 45 deg chamfer on the outer silhouette of both housing parts; 0 disables
    bolt_count: int = 8
    bolt_circle_dia: float = 125.0     # outside the bore
    bolt_start_deg: float = 0.0        # [DESIGN] the first bolt (and its pillar) from +X, the rest evenly on round
    bolt_dia: float = 4.0              # M4
    bolt_hole_dia: float | None = None   # the bolts' clearance holes (the housing's and the hub's arm mount); None: bolt_dia +
    #                                    PETGTolerances.bolt_clearance_add, the port's (layout.py housing_bolt_hole_dia)
    bolt_length: float = 55.0          # M4 x 55 SHCS
    bolt_head_dia: float = 7.0
    bolt_head_height: float = 4.0
    bolt_counterbore_dia: float = 7.4  # head 7 + 0.4 clearance
    bolt_counterbore_depth: float = 4.5    # 4 mm head + 0.5 mm recess
    bolt_nut_af: float = 7.0           # [DATASHEET] M4 hex nut across flats (the nut model)
    bolt_nut_pocket_af: float = 7.2    # nut 7.0 AF + 0.2 pocket clearance
    bolt_nut_thickness: float = 3.2
    bolt_nut_depth: float = 4.0        # pocket depth (ring gear body output face + hub arm mount)
    bolt_nut_turn_deg: float = 0.0     # [DESIGN] the housing nuts and their pockets turned off radial: 0 a corner outward, 30 a flat
    output_bearing_seat_dia: float = 90.15   # press fit for the 6814 outer races
    motor_plate_shaft_bore: float = 15.0     # [DESIGN] motor-shaft pass-through bore in the motor plate
    lip_radial: float = 2.0            # [DESIGN] integral 6814 retention lip, radial thickness
    ring_pin_entry_chamfer_depth: float = 1.0   # [DESIGN] the ring pins' holes' lead-in: a cone this deep at each mouth
    #                                             (the port's funnel into its ring gear body; housing.py ring_pin_lead_ins)
    ring_pin_entry_chamfer_add: float = 1.0     # [DESIGN] ... its mouth's dia = the pin hole's + this
    pillar_inner_w: float = 18.0       # [DESIGN] reveal-window pillar tangential width at the bore
    pillar_outer_w: float = 10.0       # [DESIGN] ... and at the OD

    @property
    def lip_bore_dia(self) -> float:
        """Hub-clearance bore above the bearing seat (86.15)."""
        return self.output_bearing_seat_dia - 2.0 * self.lip_radial


@dataclass(frozen=True)
class MotorParams:
    """NEMA 17 motor dimensions - spec section 3.1."""

    shaft_dia: float = 5.0
    shaft_length: float = 22.0         # 20 mm from the pilot face + 2 mm pilot
    shaft_dcut_flat: float = 4.5       # the flat lies shaft_dcut_flat / 2 from the axis: flat-to-round 4.75 (motor.py)
    shaft_dcut_length: float = 18.0    # D-cut from the shaft tip inward
    bolt_pattern_square: float = 31.0  # centre-to-centre
    bolt_dia: float = 3.0              # M3
    bolt_hole_depth: float = 4.5       # threaded blind holes in the mounting face
    motor_bolt_total_length: float = 13.0   # 3 mm head + 10 mm thread
    motor_bolt_thread_length: float = 10.0
    motor_bolt_head_dia: float = 5.3
    motor_bolt_head_height: float = 3.0
    motor_bolt_thread_margin: float = 0.5   # [DESIGN] thread engagement kept short of the hole bottom
    motor_bolt_recess: float = 1.0     # [DESIGN] bolt-head top below the motor-plate inner face (stack-up)
    pilot_dia: float = 22.0            # NEMA 17 centring boss
    pilot_height: float = 2.0          # [DATASHEET] typical boss height (plate recess depth too)
    body_width: float = 42.3           # NEMA 17 standard
    body_length: float = 48.0


@dataclass(frozen=True)
class OutputHubParams:
    """Output hub / plate dimensions - spec section 5.3."""

    od: float = 70.3                   # 70 mm 6814 inner-race bore + 0.3 mm interference grip (the port's; DEFAULT_CONFIG's: below)
    shaft_clearance_bore: float = 6.0  # 5 mm pin + 1 mm clearance
    output_hub_pin_ceiling: float = 1.0    # the port's closed top above the blind pin holes (the turning shell's pins and
    #                                        holes end where layout.py output_pin_ends says)
    proud_above_housing: float = 5.0   # output face past the housing output face (z=60 -> 65)
    # the arm-mount pattern: the port bolts j1_link to it; with the shell turning (ShellParams) it bolts the hub to the
    # j1_coupler yoke's hub-side leg instead
    arm_mount_bolt_circle_dia: float = 50.0
    arm_mount_bolt_count: int = 4      # 4x M4 clearance holes into captive nuts
    arm_mount_angle_offset_deg: float = 45.0   # offset from the output pins so the nut pockets clear them
    arm_mount_pocket_dia: float = 36.0     # central lightening recess in the proud face; 0 disables
    arm_mount_pocket_floor: float = 1.0    # solid floor left above the bearing-grip zone


@dataclass(frozen=True)
class PETGTolerances:
    """PETG fit adjustments - spec section 6 (mid-points of the spec ranges)."""

    bearing_seat_bore_add: float = 0.2     # 625 outer-race seat
    ring_pin_press_sub: float = -0.20      # subtractive: 4.0 - (-0.20) = 4.20 mm clearance holes
    d_bore_clearance_add: float = 0.065    # +0.13 mm diametral clearance for the motor-shaft D-bore
    dowel_bore_clearance_add: float = 0.075    # steel dowel in PETG
    mating_surface_add: float = 0.15
    bolt_clearance_add: float = 0.4        # [DESIGN] clearance added to every bolt / bolt-head diameter


@dataclass(frozen=True)
class ProfileParams:
    """Epitrochoid profile generation settings."""

    num_points: int = 2000     # points per revolution (periodic spline through all of them)


@dataclass(frozen=True)
class StackUp:
    """Axial stack-up - spec section 4. Z=0 is the outer face of the motor plate; +Z inward."""

    motor_plate_wall: float = 5.0
    motor_plate_inner_wall: float = 4.0    # inner wall thickness of the motor plate
    input_clearance: float = 4.0           # motor-plate inner face -> disc 1
    disc_thickness: float = 10.0
    inter_disc_spacer: float = 2.0
    output_clearance: float = 2.0          # disc 2 -> output bearings
    output_bearing_total: float = 20.0     # 2 x 6814 width
    output_wall: float = 3.0               # ring-gear-body output wall: retention lip + nut-pocket zone

    @property
    def z_motor_plate_inner(self) -> float:
        return self.motor_plate_wall + self.motor_plate_inner_wall      # 9

    @property
    def disc_zone(self) -> float:
        """Motor-plate inner face -> disc 2 outer face (26)."""
        return self.input_clearance + 2 * self.disc_thickness + self.inter_disc_spacer

    @property
    def bore_zone(self) -> float:
        """Disc zone + output clearance = the bore's length (28)."""
        return self.disc_zone + self.output_clearance

    @property
    def z_disc1(self) -> float:
        return self.z_motor_plate_inner + self.input_clearance          # 13

    @property
    def z_disc2(self) -> float:
        return self.z_disc1 + self.disc_thickness + self.inter_disc_spacer   # 25

    @property
    def z_output_bearings(self) -> float:
        return self.z_disc2 + self.disc_thickness + self.output_clearance    # 37

    @property
    def z_bearing_top(self) -> float:
        return self.z_output_bearings + self.output_bearing_total       # 57

    @property
    def total_housing_depth(self) -> float:
        return self.z_bearing_top + self.output_wall                    # 60

    @property
    def ring_gear_body_height(self) -> float:
        return self.total_housing_depth - self.z_motor_plate_inner      # 51


@dataclass(frozen=True)
class ShellParams:
    """The turning shell (docs/cycloidal_drive.md §5.5): the carrier - the output hub and its pins - and the motor are
    held, the j1_coupler yoke gripping the hub at one end and the motor plate's sleeve at the other, and the housing
    shell - the shell ring (parts/cycloidal/cycloidal_shell_ring), the body round the discs (lib/cycloidal/housing.py
    build_shell_body, printed with j1_link: the upper arm rises off it) and the ring pins - turns as the output, on one
    6814 at each end. Both ends are alike, from the outside in: an end_lip on the shell (its bore
    HousingParams.lip_bore_dia, the bearing's outer race's stop), the 6814 (its outer race in the shell's seat), a
    plate_dia plate inside the shell's ring_bore_dia pin ring (the ring pins' ends in it) - the motor plate at the motor
    end, the hub's flange at the other, each the port's motor plate thick (StackUp.z_motor_plate_inner), its face cut
    back over the 6814's seal and turning outer race - and the stack's clearance to its disc (StackUp.input_clearance). So the
    shell is symmetric about the middle of the discs. The motor plate's sleeve runs back over the motor (its bore clears
    the motor's and the MKS board's corners) through the yoke's motor-side leg, bolted to it by radial M4s into nuts
    pressed into lugs on its bore (sleeve_bolt_deg); the hub runs on to the yoke's other leg. Both legs are yoke_leg
    thick, end_plate_gap off the shell's ends. The output pins run from the hub into the motor plate
    (output_pin_plate_depth) - both held, so the pins are held at both ends and tie the plate to the hub."""

    plate_dia: float = 89.0          # [DESIGN] the motor plate and the hub's flange inside the shell's pin rings, their
    #                                    edge 0.5 inside the 6814's outer race (BearingParams.out_od) ...
    ring_bore_dia: float = 92.0        # [DESIGN] ... the pin rings' bore round them (1.5 a side); the ring-pin holes 1.9 outside it
    plate_relief_dia: float = 74.0     # [DESIGN] each plate's face on its 6814 cut back from here out - 0.4 a side inside the
    #                                    inner race's edge (BearingParams.out_inner_ring_od), over the seal and the turning
    #                                    outer race ...
    plate_relief_depth: float = 1.5  # [DESIGN] ... this deep (the inner race bears on the face inside it): the gap under the
    #                                    plate's rim to the turning outer race and the shell, the same as round its edge
    sleeve_bore_dia: float = 62.0      # [DESIGN] the sleeve's bore: the motor (42 x 43) and the MKS board (43 x 43) are 61 across the corners
    sleeve_od: float = 70.0            # [DESIGN] the sleeve behind the seat: the 6814 slides on over it ...
    #                                    ... and presses on over the last out_width, at the hub's grip (OutputHubParams.od)
    end_lip: float = 3.0               # [DESIGN] the shell's lip past each 6814 (the port's output wall, StackUp.output_wall)
    housing_nut_recess: float = 0.5    # [DESIGN] the housing nuts' outer faces this far inside the hub end, almost flush
    #                                    (layout.py stack_positions z_housing_nuts): the bolts' ends past them, flush with
    #                                    the hub end (HousingParams.bolt_length, the turning shell's)
    hub_nut_depth: float = 4.7         # [DESIGN] the hub's 4 captive nuts' pockets from its flange's inner face: the yoke's
    #                                    M4 x 30 (lib/yaw_coupler/params.py ForkParams.hub_screw_len) end 0.5 past the nuts,
    #                                    1.0 inside the pockets
    yoke_leg: float = 12.0             # [DESIGN] the j1_coupler yoke's two legs (lib/yaw_coupler/params.py ForkParams), alike:
    #                                    the motor leg's ring round its radial M4s' round counterbores
    #                                    (ForkParams.sleeve_counterbore_dia), 2.0 of it either side - room for the outline's
    #                                    EDGE_CHAMFER on the seat flats and 0.5 of flat beside it ...
    end_plate_gap: float = 1.5         # [DESIGN] ... each this far off an end of the shell (the running gap between the held
    #                                    fork and the turning shell, more than 1 for print warp and bearing play); the
    #                                    hub's face and the sleeve's end on their outer faces
    output_pin_plate_depth: float = 5.0   # [DESIGN] the output pins stand this far into the motor plate (its blind holes
    #                                    from the inner face), the rest of each pin in the hub (layout.py
    #                                    output_pin_ends), the ring pins' lead-in at every mouth in both: 5 + the 30 between the plates + 10 is the
    #                                    45 pin - the ring pins' 5 in each pin ring. The port's stopped short of the plate,
    #                                    which its hub turned against
    sleeve_bolt_deg: tuple = (90.0, 0.0, 180.0)   # [DESIGN] the sleeve's radial M4s from the yoke's motor-side leg
    #                                    (lib/yaw_coupler/params.py ForkParams.sleeve_screw_len), in its middle
    #                                    (layout.py sleeve_bolt_z), at these angles from +X: the motor's flats, up and both
    #                                    sides - none down, where the leg's post stands; each into a nut in a lug on the bore ...
    sleeve_lug_r: float = 22.5         # [DESIGN] ... the lugs' inner face, 1.35 off the motor's flats (MotorParams.body_width) ...
    sleeve_lug_w: float = 12.0         # [DESIGN] ... this wide, ...
    sleeve_lug_len: float = 10.0       # [DESIGN] ... this long from the sleeve's end at that face, then 45 deg out to the bore
    sleeve_nut_r: float = 25.0         # [DESIGN] each nut's inner face: its pocket from the lug's face out to the nut's outer face
    sleeve_nut_af: float = M4_NUT_SIDE_PRESS_AF   # [MEASURE] ... 7.15, a press fit printed on its side: it opens toward the motor
    arm_windows: int = 2              # [DESIGN] the body's windows under the upper arm: this many, centred on the first
    #                                    pillar (HousingParams.bolt_start_deg, on the arm's centreline), solid from the hub
    #                                    end ...
    arm_root_depth: float = 18.0      # [DESIGN] ... this deep - the arm's root, as deep as its slab (lib/upper_arm/params.py
    #                                    ElbowParams y0 .. relief_y, flush with the hub end: tests/upper_arm/test_j1_link.py),
    #                                    level with its top; past it they open on the discs, as the others do end to end


@dataclass(frozen=True)
class DriveConfig:
    """Top-level configuration aggregating all parameter groups; `shell` None is the port's layout (the housing held,
    the hub the output), a ShellParams the turning shell."""

    gear: GearParams = field(default_factory=GearParams)
    disc: DiscParams = field(default_factory=DiscParams)
    shaft: ShaftParams = field(default_factory=ShaftParams)
    bearings: BearingParams = field(default_factory=BearingParams)
    housing: HousingParams = field(default_factory=HousingParams)
    motor: MotorParams = field(default_factory=MotorParams)
    output_hub: OutputHubParams = field(default_factory=OutputHubParams)
    tolerances: PETGTolerances = field(default_factory=PETGTolerances)
    profile: ProfileParams = field(default_factory=ProfileParams)
    stack_up: StackUp = field(default_factory=StackUp)
    shell: ShellParams | None = None

    @property
    def ratio(self) -> int:
        """Motor turns per output turn: the lobes (20) with the ring held and the carrier the output - the port -, the ring
        pins (21) with the carrier held and the ring the output - the turning shell, which then turns the same way as the
        motor (the port's hub turns against it)."""
        return self.gear.num_lobes if self.shell is None else self.gear.num_ring_pins


def compute_housing_bolt_angles(cfg: DriveConfig) -> list[float]:
    """Evenly spaced housing-bolt angles (radians, from +X), the first at bolt_start_deg. The bolt circle sits 8.5 mm
    outside the ring-pin circle (radially, in both configs), so any start clears the ring pins."""
    h = cfg.housing
    return [math.radians(h.bolt_start_deg) + 2 * math.pi * i / h.bolt_count for i in range(h.bolt_count)]


# The port: the CadQuery drive exactly (the designed parts' REFERENCE_BUILD - tests/cycloidal/test_port.py).
LEGACY_CONFIG = DriveConfig()

# What the parts build - eight departures from the port:
#  * the housing on 6 bolts, not 8 - 6 pillars at 60 degrees, the first at ARM_DEG: on the centreline of the upper arm,
#    which rises off the turning shell between the two windows either side of it (ShellParams.arm_windows);
#  * a smaller gear: the ring-pin circle and everything outside it (the bore, the bolt circle) RING_INSET further in
#    (the od follows the pillar tips, below), so each wall outside the pins keeps the port's thickness (the housing's
#    outline between its pillars is the bore: 1.9 outside the pin holes) and the drive is 2 * RING_INSET smaller across
#    between its pillars. The discs follow the pins (their epitrochoid is the pin circle's); the 6814s, the hub, the
#    shaft and the stack-up do not change. The limit is the pin rings' wall, 1.9 outside ShellParams.ring_bore_dia
#    (tests/cycloidal/test_shell_body.py test_pin_holes_in_the_pin_rings);
#  * trimmed pillar tips: each housing nut (and its pocket) turned a flat outward (bolt_nut_turn_deg), with LUG_WALL of
#    plastic past the pocket - the od is the bolt circle + the pocket's AF + 2 * LUG_WALL (the port kept 3.3 past a
#    corner); the edge chamfer 1.0, so the external faces keep 1.5 past the nut pockets and 1.4 past the counterbores.
#    The bolt circle stays at the pins' distance.
#  * the turning shell (ShellParams): the carrier and the motor held by the yoke at both ends, the housing shell the
#    output on one 6814 at each end - 58 mm apart where the port stacked two side by side (10) - and so 21:1
#    (DriveConfig.ratio). The gear stack stays; the hub-end 6814 moves out past a flange on the hub, the motor plate's
#    mirror (StackUp: output_clearance = the input clearance + that flange, one bearing), so the shell is the same at
#    both ends; the ring pins span both pin rings; the housing bolts run end to end; the hub reaches the yoke's leg;
#    the output pins run from the hub into the motor plate (ShellParams.output_pin_plate_depth), both held;
#  * the ring pins' holes' lead-in (HousingParams.ring_pin_entry_chamfer_*): a 45 deg cone at each mouth, in both pin
#    rings (the ends mirror), which catches the pins' ends - the shell ring goes on over all 21 at once;
#  * the discs capture their 6003s: each disc DiscParams.bearing_lip thicker on its outer face - disc 1's toward the
#    motor plate, disc 2's toward the hub, the ends' mirror kept -, a lip there over the bearing's outer race, its seat
#    blind from the inner face (the bearing pressed in from there onto the lip; in the drive the shaft's bridge flange
#    stops it that way). The seats, the stack and the shaft do not move: each lip stands in its clearance to the plate;
#  * the discs' output-pin holes 7.3, not 7.4 (DiscParams.output_pin_hole_dia): 0.15 radial slack past the orbit as
#    drawn, the backlash +/-0.27..0.37 deg at the shell where the port's gave +/-0.36..0.49; PETG holes print 0.1-0.2
#    under (no offset on these), so 7.1-7.2 on the print, short of the 7.0 (pin + 2 e) where the 4 rigid pins bind. A
#    disc that binds is drilled to 7.3 (docs/cycloidal_drive.md 1.3);
#  * the fits measured on the printed parts ([MEASURE], each a test print at 0.20 layers): the output hub's grip in its
#    6814 (output_hub.od), the eccentric shaft's lobes in the 6003s and its D-bore on the motor's shaft (shaft,
#    tolerances.d_bore_clearance_add). The kit motors' modelled shaft keeps the port's flat (MotorParams.shaft_dcut_flat,
#    baked into vendor/ by tools/reference/split_mks_motor.py; docs/open_issues.md).
RING_INSET = 4.0   # [DESIGN] mm, radial
LUG_WALL = 2.5     # [DESIGN] mm, radial, past the housing nuts' pockets at the pillar tips
ARM_DEG = 47.584167   # [DESIGN] the upper arm's centreline in the drive's frame, atan2(y, x): lib/upper_arm/params.py
#                       ArmParams.drive_x_deg turned round (a literal - lib/cycloidal never imports lib/upper_arm;
#                       tests/upper_arm/test_j1_link.py checks the two agree)
_SHELL = ShellParams()
_HOUSING = replace(LEGACY_CONFIG.housing, bolt_count=6, bolt_start_deg=ARM_DEG,
                   bore_dia=LEGACY_CONFIG.housing.bore_dia - 2 * RING_INSET,                   # 108
                   bolt_circle_dia=LEGACY_CONFIG.housing.bolt_circle_dia - 2 * RING_INSET,     # 117
                   bolt_nut_turn_deg=30.0, edge_chamfer=1.0,
                   ring_pin_entry_chamfer_depth=0.8, ring_pin_entry_chamfer_add=1.6,   # [DESIGN] 0.8 x 45 deg, mouth
                   #   5.8: 1.1 of wall at the face to the pin ring's bore and to the window (1.9 below the cone)
                   bolt_counterbore_depth=4.0,   # the head flush with the shell ring's end (an M4 head is 4.0 at most)
                   bolt_length=70.0,   # the turning shell's: end to end - the head flush with the shell ring's end, the
                   #                     end flush with the hub end (4 + 70 = the shell's 74), past its nut sunk in the body
                   bolt_hole_dia=M4_CLEAR_UPRIGHT)   # [MEASURE] 4.2: the holes stand upright in the shell ring, the
#                                                    shell body and the hub, all printed at 0.20 on an end (lib/fasteners.py)
_PORT_STACK = LEGACY_CONFIG.stack_up
# the turning shell's hub end, the motor end's mirror: disc 2 -> its 6814 is the input clearance + the hub's flange (the
# motor plate's thickness), one 6814 there, the port's 3 mm wall past it (= ShellParams.end_lip): the housing 61 deep
_STACK = replace(_PORT_STACK, output_clearance=_PORT_STACK.input_clearance + _PORT_STACK.z_motor_plate_inner,   # 13
                 output_bearing_total=LEGACY_CONFIG.bearings.out_width, output_wall=_SHELL.end_lip)            # 10, 3
DEFAULT_CONFIG = replace(
    LEGACY_CONFIG,
    gear=replace(LEGACY_CONFIG.gear, ring_pin_circle_dia=LEGACY_CONFIG.gear.ring_pin_circle_dia - 2 * RING_INSET,  # 100
                 ring_pin_length=40.0),   # the turning shell's: 5 into each pin ring past the 30 between the plates
    housing=replace(_HOUSING, od=_HOUSING.bolt_circle_dia + _HOUSING.bolt_nut_pocket_af + 2 * LUG_WALL),       # 129.2
    stack_up=_STACK,
    disc=replace(LEGACY_CONFIG.disc, bearing_lip=1.0,   # the input clearance's 4 -> 3 left to the motor plate / the hub
                 output_pin_hole_dia=7.3),   # [DESIGN] 0.15 radial slack drawn, 7.1-7.2 printed (above)
    output_hub=replace(LEGACY_CONFIG.output_hub, proud_above_housing=_SHELL.end_plate_gap,   # the hub's face on the yoke's leg
                       od=70.55),   # [MEASURE] the 6814's 70 bore + 0.55: a firm press at 0.20 (a ring test; the port's
    #                                 70.3 was a little loose on the print) - the motor plate's sleeve end reads it too
    shell=_SHELL,
    shaft=replace(LEGACY_CONFIG.shaft,
                  bearing_seat_od=17.15,   # [MEASURE] the 6003's 17 bore + 0.15 at 0.20 (a peg test; the port's 17.10 was
                  #                          loose on the print) - the bridge flange follows (+ bridge_flange_add: 23.15)
                  d_bore_flat=4.0),   # [MEASURE] the motor's shaft is 4.5 flat to round (calipers): its flat 2.0 off the
                  #                     axis, where the port's 4.5 put the bore's at 2.25 (a 4.75 shaft) - it turned 15 deg
    tolerances=replace(LEGACY_CONFIG.tolerances,
                       d_bore_clearance_add=0.075),   # [MEASURE] a D-hole test at 0.20: the shaft's D + 0.15 on the round
    #                                                   and on the flat, Ø5.15 and 4.65 flat to round (the port's 0.065)
)   # [DESIGN]
