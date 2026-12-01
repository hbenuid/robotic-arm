"""The wrist body's and the wrist roll drive's derived points (pure math, no kernel): what lib/wrist/link.py,
lib/wrist/roll.py, the drive's module table and the tests share."""
from __future__ import annotations

import math

from lib.belts import GT2_PULLEY_20T_TEETH, pulley_circle
from lib.datum import angles, compose
from lib.fasteners import M4_PITCH
from lib.motors import MKS_PLUG_ROOM, MKS_SERVO42D_HEADERS
from lib.sensors import (
    A3144_HALL_DEPTH,
    A3144_LEAD_T,
    KY003_BOARD_L,
    KY003_BOARD_W,
    KY003_HEADER_H,
    KY003_HOLE_INSET,
    KY003_LEAD_BEND_X,
    KY003_LEAD_TAIL,
    KY003_PIN_PITCH,
    KY003_PIN_TAIL,
    ky003_hall_point,
)
from lib.wrist.params import DEFAULT, WristConfig

_AXES_DEG = (0.0, 90.0, 180.0, 270.0)


def seat_bolt_points(cfg: WristConfig = DEFAULT) -> list[tuple[float, float, float]]:
    """(x, y, angle_deg) of the coupler flange's 4 bolts: on the axes about the pitch axis at SeatParams.bolt_r."""
    px, r = cfg.plate.pitch_x, cfg.seat.bolt_r
    return [(px + r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), a) for a in _AXES_DEG]


def pulley_bolt_points(cfg: WristConfig = DEFAULT) -> list[tuple[float, float]]:
    """(x, y) of the wrist 90T's 4 M4 through the flange (FlangeParams): about the pitch axis at pulley_bolt_r, the axes
    turned pulley_bolt_deg."""
    px, f = cfg.plate.pitch_x, cfg.flange
    a = [math.radians(f.pulley_bolt_deg + d) for d in _AXES_DEG]
    return [(px + f.pulley_bolt_r * math.cos(t), f.pulley_bolt_r * math.sin(t)) for t in a]


def end_face_holes(cfg: WristConfig = DEFAULT) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """((y, z) of the M3 - 2 per row in m3_rows -, (y, z) of the 4 M4) on the end face, about the roll axis."""
    e = cfg.end_face
    h = e.m3_sp / 2.0
    m3 = [(sy * h, e.axis_z + sz * h) for sy in (-1.0, 1.0) for sz in e.m3_rows]
    m4 = [(sy * e.m4_y, e.axis_z + sz * e.m4_dz) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)]
    return m3, m4


def slope_x(z: float, cfg: WristConfig = DEFAULT) -> float:
    """x of the slope plane at height z (the wedge under it is x >= slope_x(z))."""
    t = cfg.tower
    return t.slope_x0 + (z - cfg.plate.thickness) * (t.slope_x1 - t.slope_x0) / (t.z1 - cfg.plate.thickness)


# --- the wrist roll drive (WristRollParams; its module frame: origin on R' at the pitch axis' station, +Z along R'
# toward the gripper, +X away from the plate, +Y = wrist_link's +Y - R' `side` of the motor) ---------------------------

def module_frame_in_host(cfg: WristConfig = DEFAULT) -> tuple:
    """The drive's module frame as data in wrist_link's part frame (lib/mounts.py ModuleMount): origin on R' -
    side x centre_distance along Y from the pitch axis, axis_h over the plate's coupler face (part z thickness) -,
    module +Z = part +X, +X = part -Z, +Y = part +Y."""
    d = cfg.roll
    return ((cfg.plate.pitch_x, d.side * d.centre_distance, cfg.plate.thickness - d.axis_h), (0.0, 90.0, 0.0))


def stack_positions(cfg: WristConfig = DEFAULT) -> dict[str, float]:
    """Module-frame stations of the drive (the frame, the pulley and the shaft builders emit their geometry at these
    stations, their rows at 0). Along Z: the pancake centred on the pitch axis (its body's middle at z 0), its 20T's
    band where the 40T's is; from the band back: the band's rear flange, run_gap, bearing 2 (just under the front face), the lip,
    bearing 1, the shaft behind it - its rear face where the rotor's M4 heads sit flush -, the bay; from the band forward
    the face, the connector flat on it, the M4s' nuts in it (their tips set the heads' seat, and so the shaft's rear
    face). Along X: the plate's coupler face and free face under R'. Every number a row or a test needs comes from here."""
    d, p = cfg.roll, cfg.roll.pancake
    z_motor_face = p.body_length / 2.0                            # 11.5: the body centred on the pitch axis
    z_ring_mid = z_motor_face + d.t20                             # 23.95: the 20T's band = the 40T's
    z_ring = z_ring_mid - d.ring_width / 2.0                      # 20.45
    z_ring_flange_1 = z_ring - d.ring_flange_t                    # 19.25: the band's rear flange
    z_boss = z_ring_flange_1 - d.run_gap                          # 18.25: bearing 2's front face, 0.25 under the frame's front face
    #                                                               (z_front: its seat open through it)
    z_bearing_2 = z_boss - d.bearing_width                       # 11.25
    z_lip = z_bearing_2 - d.lip                                   # 9.25
    z_bearing_1 = z_lip - d.bearing_width                        # 2.25: the tower's rear face, in the bay
    z_meet = z_lip + d.lip / 2.0                                  # 10.25: the two hubs meet in the lip's middle
    z_ring_end = z_ring + d.ring_width + d.ring_flange_t          # 28.65: the band's front flange
    z_face = z_ring_end + d.face_t                                # 34.65: the pulley's face (the connector's seat)
    z_clamp_nut = z_face + cfg.connector.nut_floor                # 35.65: each M4 nut's seat (toward the head), in the connector
    z_clamp_tip = z_clamp_nut + d.nut.h + 2 * M4_PITCH            # 40.25: the M4s' tips, 2 pitches past the nuts
    z_clamp_head = z_clamp_tip - d.clamp_screw_len                # 5.25: their heads' bearing face, the counterbores' floor in the shaft
    z_shaft_end = z_clamp_head - d.clamp_screw.head_h - d.clamp_head_clear   # 1.0: the shaft's rear face, the heads flush with it
    z_bay = z_bearing_1 - d.bay_depth                             # -12.6: the bay's floor (held there: the frame unchanged)
    z_motor_rear = z_motor_face - p.body_length                   # -11.5
    z_pocket_rear = z_motor_rear - d.motor_drop - d.pocket_rear   # -13.75
    x_coupler = -d.axis_h                                         # -27: the plate's coupler face
    x_free = cfg.plate.thickness - d.axis_h                       # -22: its free face, the pocket's floor
    return {
        "z_pulley": 0.0, "z_shaft": 0.0,
        "z_rear": z_bay - d.tower_wall,                           # -14.6: the frame's rear, the tower's behind the bay (what the
        #                                                           wrist pitch's lower limit first meets); behind the pocket the
        #                                                           board's window (board_window) - no wall
        "z_board_back": z_motor_rear - d.board_stack,             # -25.6: the MKS board's back, 11 behind the frame's rear
        "z_bay": z_bay, "z_shaft_end": z_shaft_end, "z_clamp_head": z_clamp_head,
        "z_shoulder_1": z_bearing_1 - d.run_gap,                  # 1.25: the shaft's Ø33 shoulder on bearing 1's inner ring
        "z_bearing_1": z_bearing_1, "z_lip": z_lip, "z_meet": z_meet, "z_bearing_2": z_bearing_2, "z_boss": z_boss,
        "z_ring_flange_1": z_ring_flange_1, "z_ring": z_ring, "z_ring_mid": z_ring_mid, "z_ring_end": z_ring_end,
        "z_face": z_face,
        "z_connector": z_face,                                    # 34.65: the connector's pulley side, flat on the face
        "z_gripper": z_face + cfg.connector.plate_t,              # 40.4: its gripper face - the cage's back plate on it
        "z_clamp_nut": z_clamp_nut, "z_clamp_nut_far": z_clamp_nut + d.nut.h, "z_clamp_tip": z_clamp_tip,
        "z_motor_face": z_motor_face, "z_motor_rear": z_motor_rear, "z_pocket_rear": z_pocket_rear,
        "z_front": z_motor_face + d.pad_t,                        # 18.5: the plate's front face = the frame's front face (it
        #                                                           prints on it: nothing stands proud), the pancake's M3 heads flush
        "z_pad_seat": z_motor_face + d.pad_t - d.pad_cbore_depth,  # 15.5: their counterbores' floor, the heads on it
        "z_20t": z_motor_face + p.pilot_height + d.pulley_seat,   # 13.0: the 20T's hub face
        "x_coupler": x_coupler, "x_free": x_free,
        "x_motor": 0.0, "y_motor": -d.side * d.centre_distance,   # the pancake on the pitch axis
    }


def motor_pocket(cfg: WristConfig = DEFAULT) -> tuple[float, float, float, float]:
    """(y0, y1, z0, z1) of the pancake's body + the tension travel either way + pocket_clear; from behind its rear face
    (motor_drop + pocket_rear) to its face. The pocket in the frame runs on from its edge toward R' down out through the
    bottom (the frame's end beyond the motor, away from R': the pancake slides in from there), from the free face to the
    side wall's inside (side_wall_x)."""
    d, S = cfg.roll, stack_positions(cfg)
    half = d.pancake.body_w / 2.0 + d.pad_slot_len / 2.0 + d.pocket_clear
    return (S["y_motor"] - half, S["y_motor"] + half, S["z_pocket_rear"], S["z_motor_face"])


def toward_motor(cfg: WristConfig = DEFAULT) -> float:
    """+1 or -1: the module's y direction from R' to the pitch axis (the motor) and on to the frame's bottom."""
    return -cfg.roll.side


def far_face_x(cfg: WristConfig = DEFAULT) -> float:
    """The closed far face (module x): the plate's coupler face (x_coupler, -axis_h) mirrored about R' - the frame
    symmetric about the centre plane R' and the motor's axis share; the tower's octagon (frame_r) cut by both faces
    alike."""
    return cfg.roll.axis_h


def side_wall_x(cfg: WristConfig = DEFAULT) -> float:
    """The closed far face's wall's inside (module x): side_t in from the far face, the plate's free face mirrored - the
    pocket and the board's window stop there."""
    return far_face_x(cfg) - cfg.roll.side_t


def board_window(cfg: WristConfig = DEFAULT) -> tuple[float, float, float, float]:
    """(y0, y1, z0, z1) of the MKS board's window behind the pocket: the board's housing square + the tension travel
    either way + board_clear; from the frame's rear (z0: the cut runs on out through it) to board_clear in front of the
    pancake's rear face, where the housing starts. Like the pocket it runs on down out through the bottom, from the free
    face to the side wall."""
    d, S = cfg.roll, stack_positions(cfg)
    half = d.board_w / 2.0 + d.pad_slot_len / 2.0 + d.board_clear
    return (S["y_motor"] - half, S["y_motor"] + half, S["z_rear"], S["z_motor_rear"] + d.board_clear)


def rear_line(cfg: WristConfig = DEFAULT) -> tuple[tuple[float, float], tuple[float, float]]:
    """The frame's slanted rear seen along the pitch axis, as two (y, z) points: from the tower's far rear corner (-s x
    frame_r, z_rear) down to rear_low at rear_bend toward the motor (s = toward_motor); flat at rear_low beyond. The back
    panel lies on it."""
    d, S, s = cfg.roll, stack_positions(cfg), toward_motor(cfg)
    return (-s * d.frame_r, S["z_rear"]), (s * d.rear_bend, d.rear_low)


def rear_plane(cfg: WristConfig = DEFAULT) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """(point, outward normal) of the rear's slanted plane in the module frame (it holds the module's x direction)."""
    (ya, za), (yb, zb) = rear_line(cfg)
    dy, dz = yb - ya, zb - za
    n = math.hypot(dy, dz)
    ny, nz = dz / n, -dy / n
    if nz > 0.0:
        ny, nz = -ny, -nz
    return (0.0, ya, za), (0.0, ny, nz)


def rear_z(y: float, cfg: WristConfig = DEFAULT) -> float:
    """The frame's rear (least module z) at y, between the tower's far side and the octagon: the slanted plane, then flat."""
    (ya, za), (yb, zb) = rear_line(cfg)
    t = (y - ya) / (yb - ya)
    return za + (zb - za) * min(max(t, 0.0), 1.0)


def board_headers(cfg: WristConfig = DEFAULT) -> dict[str, tuple[tuple[float, ...], tuple[int, int]]]:
    """name -> ((x0, x1, y0, y1, z0, z1), (ux, uy)) of each of the MKS board's three plug headers in the module frame
    (lib/motors.py MKS_SERVO42D_HEADERS), the board on the pancake's rear face turned with it (motor_spin_deg, a
    quarter turn's multiple): its box and the way its plug goes in."""
    d, S = cfg.roll, stack_positions(cfg)
    a = math.radians(d.motor_spin_deg)
    c, sn = round(math.cos(a), 12), round(math.sin(a), 12)
    out = {}
    for name, ((x0, y0, z0, x1, y1, z1), (ux, uy)) in MKS_SERVO42D_HEADERS.items():
        xs = [S["x_motor"] + x * c - y * sn for x in (x0, x1) for y in (y0, y1)]
        ys = [S["y_motor"] + x * sn + y * c for x in (x0, x1) for y in (y0, y1)]
        out[name] = ((min(xs), max(xs), min(ys), max(ys), S["z_motor_rear"] + z0, S["z_motor_rear"] + z1),
                     (round(ux * c - uy * sn), round(ux * sn + uy * c)))
    return out


def side_plug_room(cfg: WristConfig = DEFAULT) -> dict[str, float]:
    """name -> the straight room of each board plug that faces a side wall (the plate or the far face: motor_spin_deg),
    out from its header's face to the skin (plug_skin) its notch leaves inside the wall's outer face - less than
    MKS_PLUG_ROOM straight out: its cable bends straight back at the plug, out through the rear (board_plug_notches; the
    forearm roll's rule, lib/forearm/layout.py side_plug_room)."""
    d, S = cfg.roll, stack_positions(cfg)
    room = {}
    for name, ((x0, x1, *_), (ux, _uy)) in board_headers(cfg).items():
        if ux > 0:
            room[name] = far_face_x(cfg) - d.plug_skin - x1
        elif ux < 0:
            room[name] = x0 - (S["x_coupler"] + d.plug_skin)
    return room


def board_plug_rooms(cfg: WristConfig = DEFAULT) -> dict[str, tuple[float, float, float, float, float, float]]:
    """name -> (x0, x1, y0, y1, z0, z1) in the module frame of each of the MKS board's three plugs' rooms: each header's
    outline carried straight out from its face (board_headers) - MKS_PLUG_ROOM (lib/motors.py), or a plug facing a side
    wall its bent room (side_plug_room) - tests/test_sweeps.py _plug_rooms."""
    bent = side_plug_room(cfg)
    rooms = {}
    for name, ((x0, x1, y0, y1, z0, z1), (ux, uy)) in board_headers(cfg).items():
        r = bent.get(name, MKS_PLUG_ROOM[name])
        xa, xb = ((x1, x1 + r) if ux > 0 else (x0 - r, x0)) if ux else (x0, x1)
        ya, yb = ((y1, y1 + r) if uy > 0 else (y0 - r, y0)) if uy else (y0, y1)
        rooms[name] = (xa, xb, ya, yb, z0, z1)
    return rooms


def board_plug_notches(cfg: WristConfig = DEFAULT) -> dict[str, tuple[float, float, float, float, float, float]]:
    """name -> (x0, x1, y0, y1, z0, z1) of the notch in a side wall's rear edge for each board plug that faces it
    (side_plug_room): from the window through the wall to the plug room's end, plug_skin inside the wall's outer face;
    plug_clear round the header's outline and along Y past the tension travel; from plug_clear over the header on down
    out through the rear (z0 open-ended: the cable's way out)."""
    d, S = cfg.roll, stack_positions(cfg)
    grow = d.plug_clear + d.pad_slot_len / 2.0
    rooms, out = board_plug_rooms(cfg), {}
    for name in side_plug_room(cfg):
        x0, x1, y0, y1, _z0, z1 = rooms[name]
        xs = (side_wall_x(cfg), x1) if x0 > S["x_motor"] else (x0, S["x_free"])
        out[name] = (*xs, y0 - grow, y1 + grow, -math.inf, z1 + d.plug_clear)
    return out


def pad_bolt_points(cfg: WristConfig = DEFAULT) -> list[tuple[float, float]]:
    """The plate's 4 bolt slots' centres in the module x-y plane: the pancake's bolt_sp square about its axis."""
    d, S = cfg.roll, stack_positions(cfg)
    h = d.pancake.bolt_sp / 2.0
    return [(S["x_motor"] + sx * h, S["y_motor"] + sy * h) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)]


def pancake_location(cfg: WristConfig = DEFAULT) -> tuple:
    """The pancake's row in the module (its vendor frame as data): its axis on (x_motor, y_motor) along +Z, its mounting
    face on the plate's rear face, spun motor_spin_deg about its axis (its plug, the vendor frame's -Y, toward +Y: the
    open bottom end)."""
    d, S = cfg.roll, stack_positions(cfg)
    a = math.radians(d.motor_spin_deg)
    p = d.pancake
    return ((S["x_motor"] + p.axis_y * math.sin(a), S["y_motor"] - p.axis_y * math.cos(a), S["z_motor_face"] - p.face_z),
            (0.0, 0.0, d.motor_spin_deg))


def roll_belt_loop(cfg: WristConfig = DEFAULT) -> list[tuple[float, float, float]]:
    """The wrist roll belt's loop (lib/belts.py) in the belt's own frame: the pancake's 20T on the origin, the pulley's
    40T band on +X, centre_distance on (the stock belt at the motor slots' middle - no idler). The belt's row turns +X
    toward R' (the module's +Y times side)."""
    d = cfg.roll
    return [pulley_circle(0.0, 0.0, GT2_PULLEY_20T_TEETH), pulley_circle(d.centre_distance, 0.0, d.ring_teeth)]


def clamp_points(cfg: WristConfig = DEFAULT) -> list[tuple[float, float]]:
    """The rotor's 4x M4 in the module x-y plane: on clamp_circle_dia, from clamp_angle_deg."""
    d = cfg.roll
    r = d.clamp_circle_dia / 2.0
    return [(r * math.cos(math.radians(d.clamp_angle_deg + 90.0 * k)), r * math.sin(math.radians(d.clamp_angle_deg + 90.0 * k)))
            for k in range(4)]


def module_to_plate(x: float, y: float, cfg: WristConfig = DEFAULT) -> tuple[float, float]:
    """A module (x, y) in gripper_j3_connector's plate (x, z): the plate's (x, z) axes are the module's (x, y) turned
    connector_turn_deg about R' (plate_to_module undoes it)."""
    a = math.radians(cfg.roll.connector_turn_deg)
    return (x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a))


def plate_to_module(x: float, z: float, cfg: WristConfig = DEFAULT) -> tuple[float, float]:
    """A plate (x, z) of gripper_j3_connector in the module's x-y plane."""
    a = math.radians(cfg.roll.connector_turn_deg)
    return (x * math.cos(a) - z * math.sin(a), x * math.sin(a) + z * math.cos(a))


def clamp_points_in_plate(cfg: WristConfig = DEFAULT) -> list[tuple[float, float]]:
    """The rotor's 4x M4 in gripper_j3_connector's plate (x, z)."""
    return [module_to_plate(x, y, cfg) for x, y in clamp_points(cfg)]


def clamp_nut_pocket(cfg: WristConfig = DEFAULT) -> tuple[float, float, float]:
    """(af, z0, z1) of each M4 nut's pocket in the connector, in the module: a closed hex on the screw's axis, nut_af
    across flats, a flat toward the bore (lib/geom.py nut_pocket); from the nut's seat (nut_floor over the pulley's face)
    out through the connector's gripper face (open: the nut goes in there)."""
    S = stack_positions(cfg)
    return cfg.connector.nut_af, S["z_clamp_nut"], S["z_gripper"]


def gripper_frame_in_module(cfg: WristConfig = DEFAULT) -> tuple:
    """The gripper module's frame (assemblies/gripper.py, lib/gripper/layout.py) as data in this drive's module frame: on
    R' at gripper_j3_connector's gripper face (z_gripper), turned with the connector's plate - the gripper's +Y (the
    jaws' travel) the plate's -z, at connector_turn_deg - 180 about R'."""
    return ((0.0, 0.0, stack_positions(cfg)["z_gripper"]), (0.0, 0.0, cfg.roll.connector_turn_deg - 180.0))


def gripper_frame_in_host(cfg: WristConfig = DEFAULT) -> tuple:
    """The gripper module's frame as data in wrist_link's part frame (lib/mounts.py ModuleMount "gripper#1")."""
    return compose(module_frame_in_host(cfg), gripper_frame_in_module(cfg))


# --- the home sensor (WristRollHomeParams): the KY-003 upright beside the pulley's face on the module's +X, its fin, the
# magnet glued on the face's rim -------------------------------------------------------------------------------------
# the KY-003's frame in the module: its x (toward the header) along +Y, its y along -Z, its z (the branded face) toward R'
_SENSOR_AXES = ((0.0, 1.0, 0.0), (0.0, 0.0, -1.0), (-1.0, 0.0, 0.0))


def home_face_z(cfg: WristConfig = DEFAULT) -> float:
    """The pulley face's middle along R' (module z): the chip's and the magnet's station."""
    S = stack_positions(cfg)
    return (S["z_ring_end"] + S["z_face"]) / 2.0


def home_hall_point(cfg: WristConfig = DEFAULT) -> tuple[float, float, float]:
    """The KY-003's hall element in the module frame: on +X, the face's rim + the magnet + `air` + the element's depth off
    R', at the face's middle."""
    h = cfg.roll.home
    return (cfg.roll.face_dia / 2.0 + h.magnet_t + h.air + A3144_HALL_DEPTH, 0.0, home_face_z(cfg))


def home_sensor_frame(cfg: WristConfig = DEFAULT) -> tuple:
    """The KY-003's part frame in the module frame, as data: upright, its branded face toward R' (-X), its header toward
    the motor (+Y), its hall element on home_hall_point() (lib/sensors.py ky003_hall_point)."""
    local, hall = ky003_hall_point(), home_hall_point(cfg)
    origin = tuple(hall[i] - sum(_SENSOR_AXES[k][i] * local[k] for k in range(3)) for i in range(3))
    rows = tuple(tuple(_SENSOR_AXES[j][i] for j in range(3)) for i in range(3))
    return tuple(round(v, 9) + 0.0 for v in origin), angles(rows)


def home_fin_top(cfg: WristConfig = DEFAULT) -> float:
    """The fin's top (module z): plate_w/2 over the face's middle, but no nearer the gripper cage's lowest face (the
    connector's gripper face, z_gripper - it passes over the fin as the wrist rolls) than cage_clear."""
    h = cfg.roll.home
    return min(home_face_z(cfg) + h.plate_w / 2.0, stack_positions(cfg)["z_gripper"] - h.cage_clear)


def home_fin_back(cfg: WristConfig = DEFAULT) -> float:
    """The fin's back (module x): on the tower octagon's far flat (frame_r), past the far face (far_face_x) - the KY-003
    stands where the pulley face's rim puts its chip (home_hall_point), the fin under it."""
    return cfg.roll.frame_r


def home_fin_t(cfg: WristConfig = DEFAULT) -> float:
    """The fin under the board: the board's back (the KY-003's z = 0, module x) to the fin's back."""
    return home_fin_back(cfg) - home_sensor_frame(cfg)[0][0]


def home_board_points(cfg: WristConfig = DEFAULT) -> list[tuple[float, float]]:
    """The KY-003's two holes in its own frame (lib/sensors.py KY003_HOLE_*): the board's M2s."""
    y = KY003_BOARD_W / 2.0 - KY003_HOLE_INSET
    return [(KY003_HOLE_INSET, y), (KY003_HOLE_INSET, -y)]


def home_reliefs(cfg: WristConfig = DEFAULT) -> list[tuple[tuple, tuple, float]]:
    """The fin's 2 slots in the KY-003's frame, ((x0, x1), (y0, y1), depth under the board): across the header's pins'
    tails (one pitch behind its housing) and the chip's leads' tails (where they turn down), relief_w wide, relief_past
    deeper than each - through the fin where that is past its thickness."""
    h = cfg.roll.home
    pin_x = KY003_BOARD_L - KY003_HEADER_H / 2.0 - KY003_PIN_PITCH
    lead_x = KY003_LEAD_BEND_X + A3144_LEAD_T / 2.0
    rows = ((pin_x, h.header_relief_len, KY003_PIN_TAIL), (lead_x, h.lead_relief_len, KY003_LEAD_TAIL))
    return [((x - h.relief_w / 2.0, x + h.relief_w / 2.0), (-ln / 2.0, ln / 2.0), tail + h.relief_past) for x, ln, tail in rows]


def home_magnet_deg(cfg: WristConfig = DEFAULT) -> float:
    """The magnet round R' from the module's +X in the zero pose: over the chip (on +X) at wrist_roll home_deg."""
    return -cfg.roll.home.home_deg


def home_magnet_frame(cfg: WristConfig = DEFAULT) -> tuple:
    """The magnet's part frame (its axis on Z, its south pole's face on z = 0, the disc in +Z) in the module frame, the
    zero pose: on the face's rim at home_magnet_deg(), its pole face magnet_t off the rim (the disc touches it along its
    middle), its axis toward R', its x along R'."""
    h, a = cfg.roll.home, math.radians(home_magnet_deg(cfg))
    r = cfg.roll.face_dia / 2.0 + h.magnet_t
    c, s = math.cos(a), math.sin(a)
    axes = ((0.0, 0.0, 1.0), (s, -c, 0.0), (-c, -s, 0.0))     # x along R', y = z x x, z toward R'
    rows = tuple(tuple(axes[j][i] for j in range(3)) for i in range(3))
    return (round(r * c, 9) + 0.0, round(r * s, 9) + 0.0, home_face_z(cfg)), angles(rows)
