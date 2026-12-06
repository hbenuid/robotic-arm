"""build123d builders of the forearm roll drive's printed parts (RollDriveParams, module frame, at their stack
stations): the frame (stator, forearm_roll_block - one body round the motor: the octagonal elbow end with the spigot
under it that keys the elbow flange, the motor's pocket open through its bottom and the plate, the tower with the 6806
pair, bearing 2's seat open through its front face - the tower the forearm flange's octagon seen along the roll axis, the
front face's long edges faceted straight, nothing proud of the face it prints on), the elbow flange (stator, elbow_flange - the
elbow's output flange, its own part under the frame's underside), the pulley (rotor, the output - its integral 90T is the
GT2 ring of lib/pulley/teeth.py - its hub on through the tower to bearing 1), the shaft (rotor, a collar that holds
bearing 1), the back panel (stator, a plate standing proud of the frame's rear face over the shaft's bay - its step, the
opening and the magnets on the rear face: back_face / back_point; its grill: back_grill; the cables' keyhole:
back_keyhole) and the belt tensioner's spacer (stator,
roll_idler_spacer, between the frame's front face and the idler)."""
from __future__ import annotations

import math

import build123d as bd

from lib.forearm.layout import (
    clamp_nut_pocket,
    clamp_points,
    coupler_steps,
    motor_pocket,
    nut_channel_end,
    pad_bolt_points,
    plug_slots,
    pulley_bolt_points,
    roll_idler_setback,
    roll_idler_spacer_h,
    roll_idler_xy,
    stack_positions,
)
from lib.forearm.link import x_cylinder, yz_prism
from lib.forearm.params import DEFAULT, ForearmConfig
from lib.geom import (
    box,
    chamfer_outline,
    cylinder,
    faceted_end,
    hex_prism,
    hull_solid,
    nut_pocket,
    post_bridges,
    proud_prism,
    room_outline,
    single_solid,
    through,
)
from lib.pulley.teeth import gt2_ring
from lib.sensors import A3144_HALL_DEPTH, KY003_BOARD_W, KY003_HOLE_INSET, ky003_hall_point
from lib.style import EDGE_CHAMFER
from lib.units import NUDGE

FAR = 500.0   # past every part: the half-plane behind the frame's front face


def _x_hex(across_flats: float, length: float, yz, x0: float, flat_deg: float):
    """A hex prism along +X from x0, its axis through (y, z) = yz, one flat facing flat_deg in the y-z plane (0 = +Y)."""
    return bd.Pos(x0, yz[0], yz[1]) * bd.Rot(0.0, 90.0, 0.0) * hex_prism(across_flats, math.radians(flat_deg), length)


def rear_line(cfg: ForearmConfig = DEFAULT) -> tuple[tuple[float, float], float]:
    """The outline's rear line, from the end up to the tower's top, as ((n_u, n_v), distance): the frame keeps to
    n . (p - elbow axis) <= distance, n its outward normal in (u, v) = (module y, module z). The line tangent to the
    end_r circle about the elbow axis and to a rear_line_r circle in the tower's rear-top corner, moved rear_in in square
    to itself (the back panel with it)."""
    d, S = cfg.drive, stack_positions(cfg)
    cu, cv = d.tower_y - d.rear_line_r - S["y_elbow"], S["z_tower_rear"] + d.rear_line_r   # that circle, from the elbow axis
    th = math.atan2(cv, cu) - math.acos((d.end_r - d.rear_line_r) / math.hypot(cu, cv))
    return (math.cos(th), math.sin(th)), d.end_r - d.rear_in


def back_face(cfg: ForearmConfig = DEFAULT) -> tuple[float, tuple[float, float], tuple[float, float]]:
    """The rear face's frame (the back panel's, BackPanelParams): (z0, n, t) - the roll axis meets the face at module
    (0, 0, z0), n is its outward normal and t the way up it toward the tower's top, both as (module y, module z). A point
    on the face is (x, s): module x, and s along t from that point."""
    (nu, nv), dist = rear_line(cfg)
    return (dist + nu * stack_positions(cfg)["y_elbow"]) / nv, (nu, nv), (-nv, nu)


def back_point(x: float, s: float, depth: float = 0.0, cfg: ForearmConfig = DEFAULT) -> tuple[float, float, float]:
    """The module point at (x, s) on the rear face (back_face), `depth` in from it."""
    z0, (nu, nv), (tu, tv) = back_face(cfg)
    return (x, tu * s - nu * depth, z0 + tv * s - nv * depth)


def _back_plane(depth: float, cfg: ForearmConfig = DEFAULT) -> bd.Plane:
    """The rear face's plane `depth` in from it: local (x, s) as back_face's, +Z into the frame."""
    _z0, (nu, nv), _t = back_face(cfg)
    return bd.Plane(origin=back_point(0.0, 0.0, depth, cfg), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -nu, -nv))


def _on_back(sketch, depth: float, amount: float, cfg: ForearmConfig = DEFAULT):
    """`sketch` (local x, s) on the rear face's plane `depth` in from it, extruded `amount` further in."""
    return bd.extrude(_back_plane(depth, cfg) * sketch, amount=amount)


def back_opening_s(cfg: ForearmConfig = DEFAULT) -> float:
    """How far the bay's bore reaches along the rear face from the roll axis' point, up and down (s): the bore meets
    the slanted face in an ellipse, bay_r across and bay_r over the face's slope along it."""
    return cfg.drive.bay_r / -back_face(cfg)[1][1]


def back_opening(cfg: ForearmConfig = DEFAULT, inset: float = 0.0):
    """The back opening seen square to the rear face (local x, s), `inset` inside it: the bay's bore where it meets the
    face, an ellipse - nothing grown below it (the panel covers the bay alone)."""
    return bd.Ellipse(cfg.drive.bay_r - inset, back_opening_s(cfg) - inset)


def _back_top(cfg: ForearmConfig = DEFAULT) -> float:
    """An s past the tower's top along the rear face (the step and the panel are cut off at the top)."""
    _z0, _n, (tu, _tv) = back_face(cfg)
    return (cfg.drive.tower_y + 5.0) / tu


def back_magnet(x: float, s: float, depth: float, cfg: ForearmConfig = DEFAULT):
    """One of the back panel's disc magnets (BackPanelParams magnet_*) on the rear face at (x, s), its outer face `depth`
    in from it."""
    b = cfg.drive.back
    return _on_back(bd.Pos(x, s) * bd.Circle(b.magnet_dia / 2.0), depth, b.magnet_t, cfg)


def back_magnet_depths(cfg: ForearmConfig = DEFAULT) -> tuple[float, float]:
    """The outer faces' depths in from the rear face of each pair's two magnets: the frame's, pressed to the bottom of
    its pocket in the step's floor, and the panel's, pressed to the bottom of its pocket in the panel's inner face."""
    b = cfg.drive.back
    return b.t + b.pocket_depth - b.magnet_t, b.t - b.pocket_depth


def back_grill_field(cfg: ForearmConfig = DEFAULT):
    """The back panel's grill field on the rear face (BackPanelParams grill_inset), as a face in (local x, s): the bay's
    bore grill_inset in (back_opening) under the roll axis' point, and above it as wide as the bore - where the tower's
    octagon about the roll axis bounds it (back_grill), its flats at the field's half width."""
    d, b = cfg.drive, cfg.drive.back
    half, top = d.bay_r - b.grill_inset, _back_top(cfg)
    return back_opening(cfg, b.grill_inset) + bd.Pos(0.0, top / 2.0) * bd.Rectangle(2.0 * half, top)


def _back_keyhole_face(cfg: ForearmConfig = DEFAULT, grow: float = 0.0):
    """The cables' keyhole seen square to the rear face (local x, s), `grow` out round it: cable_w wide, its round end
    centred on the roll axis' point, from there down past the panel's bottom edge."""
    b = cfg.drive.back
    r, low = b.cable_w / 2.0 + grow, b.bottom - 5.0
    return bd.Circle(r) + bd.Pos(0.0, low / 2.0) * bd.Rectangle(2.0 * r, -low)


def back_keyhole(cfg: ForearmConfig = DEFAULT, grow: float = 0.0):
    """What the cables' keyhole (BackPanelParams cable_w) takes out of the back panel, `grow` out round it: cut through
    square to the rear face, from past the plate's outer face to past the step's floor, as the grill is."""
    b = cfg.drive.back
    return _on_back(_back_keyhole_face(cfg, grow), -1.0 - b.proud, b.proud + b.t + 2.0, cfg)


def back_grill(cfg: ForearmConfig = DEFAULT):
    """What the back panel's grill takes away (BackPanelParams grill_*, lib/style.py GRILL_SLOT / GRILL_PITCH): straight
    slots up the rear face, one on the roll axis' line, cut through the panel square to the face and clipped to the field
    (back_grill_field) - over the bay the tower's octagon carried in to the field's half width, so the slots' ends follow
    the panel's own top corners - and grill_clear short of the cables' keyhole (back_keyhole)."""
    d, b = cfg.drive, cfg.drive.back
    half, top, bottom = d.bay_r - b.grill_inset, _back_top(cfg), -back_opening_s(cfg)
    n = int((half - b.grill_w / 2.0) // b.grill_pitch)
    slots = [bd.Pos(k * b.grill_pitch, (bottom + top) / 2.0) * bd.Rectangle(b.grill_w, top - bottom) for k in range(-n, n + 1)]
    field = back_grill_field(cfg) - _back_keyhole_face(cfg, b.grill_clear)
    cut = _on_back(sum(slots[1:], slots[0]) & field, -1.0 - b.proud, b.proud + b.t + 2.0, cfg)   # from past the plate's
    return cut & _z_prism(tower_section(cfg, d.tower_y - half))                       # outer face to past the step's floor


# ---- the home sensor (RollHomeParams): where its parts sit, the shaft's magnet pocket ---------------------------------
def home_hall_point(cfg: ForearmConfig = DEFAULT) -> tuple[float, float, float]:
    """The KY-003's hall element in the module frame: chip_r off the roll axis, home_deg round from the magnet (where the
    magnet stands at forearm_roll home_deg), air + the element's depth behind the shaft's rear face."""
    h = cfg.drive.home
    a = math.radians(h.magnet_deg + h.home_deg)
    return (h.chip_r * math.cos(a), h.chip_r * math.sin(a), stack_positions(cfg)["z_shaft_end"] - h.air - A3144_HALL_DEPTH)


def home_sensor_frame(cfg: ForearmConfig = DEFAULT) -> tuple:
    """The KY-003's part frame in the module frame, as data: unturned (its header toward +X), its hall element on
    home_hall_point() (lib/sensors.py ky003_hall_point)."""
    hx, hy, hz = ky003_hall_point()
    tx, ty, tz = home_hall_point(cfg)
    return ((tx - hx, ty - hy, tz - hz), (0.0, 0.0, 0.0))


def home_board_points(cfg: ForearmConfig = DEFAULT) -> list[tuple[float, float]]:
    """The KY-003's two holes in its own frame (lib/sensors.py KY003_HOLE_*): the board's M2s."""
    y = KY003_BOARD_W / 2.0 - KY003_HOLE_INSET
    return [(KY003_HOLE_INSET, y), (KY003_HOLE_INSET, -y)]


def home_strip_x(cfg: ForearmConfig = DEFAULT) -> tuple[float, float]:
    """The carrier's leg's x span in the module frame: its plate's (plate_x, the KY-003 unturned) with the chip at
    strip_deg - the leg and its foot laid out from it, so a change of home_deg moves the plate (and the board) on the
    carrier and nothing else."""
    h = cfg.drive.home
    x0 = h.chip_r * math.cos(math.radians(h.magnet_deg + h.strip_deg)) - ky003_hall_point()[0]
    return (x0 + h.plate_x[0], x0 + h.plate_x[1])


def home_magnet_frame(cfg: ForearmConfig = DEFAULT) -> tuple:
    """The magnet's part frame (its axis on Z, its south pole's face on z = 0, the disc in +Z) in the module frame, the
    zero pose: pressed to its pocket's floor, its pole face pocket_depth - magnet_t in from the shaft's rear face, chip_r
    off the axis at magnet_deg."""
    h = cfg.drive.home
    a = math.radians(h.magnet_deg)
    z = stack_positions(cfg)["z_shaft_end"] + h.pocket_depth - h.magnet_t
    return ((h.chip_r * math.cos(a), h.chip_r * math.sin(a), z), (0.0, 0.0, 0.0))


def home_magnet_pocket(cfg: ForearmConfig = DEFAULT):
    """The magnet's pocket in the shaft's rear face (pocket_fit round it, pocket_depth deep)."""
    h = cfg.drive.home
    (x, y, _z), _r = home_magnet_frame(cfg)
    face = stack_positions(cfg)["z_shaft_end"]
    return cylinder(h.magnet_dia / 2.0 + h.pocket_fit, h.pocket_depth + NUDGE, (x, y), z0=face - NUDGE)


def teardrop_along(start, direction, radius: float, length: float, peak):
    """A round hole cutter `radius` from `start` along the unit `direction`, `length` long, with a 45 deg peak toward
    `peak` (a unit vector square to `direction`: the side that is up as the part prints)."""
    d, p = bd.Vector(*direction), bd.Vector(*peak)
    plane = bd.Plane(origin=start, x_dir=p.cross(d), z_dir=d)      # its +Y along `peak`
    k = radius / math.sqrt(2.0)
    sketch = bd.Circle(radius) + bd.Polygon((0.0, 0.0), (k, k), (0.0, radius * math.sqrt(2.0)), (-k, k), align=None)
    return bd.extrude(plane * sketch, amount=length)   # build123d types the sketch Compound | Wire  # ty: ignore[invalid-argument-type]


def tower_section(cfg: ForearmConfig = DEFAULT, inset: float = 0.0):
    """The tower seen along the roll axis, as a face in module (x, y): the forearm flange's octagon about the roll axis
    (lib/geom.py faceted_end, flats tower_y - the side faces and the tower's top - so the flange's facets run straight
    back through the frame) over the half-plane under the axis, where the profile alone bounds the frame; `inset` in
    from it all round."""
    oct_ = faceted_end(cfg.drive.tower_y - inset, (0.0, 0.0), cfg.drive.end_sides)
    return oct_ + bd.Pos(0.0, -FAR / 2.0) * bd.Rectangle(2.0 * FAR, FAR)


def _z_prism(face):
    """A face in module (x, y) extruded along the roll axis through everything."""
    return bd.Pos(0.0, 0.0, -FAR) * bd.extrude(face, amount=2.0 * FAR)


def front_facets(cfg: ForearmConfig = DEFAULT):
    """What the front face's two long edges' facets take away (front_facet at 45 deg, along the frame end to end): at
    each edge a prism along Y of a triangle in (x, z), its long side on the facet."""
    d, z1 = cfg.drive, stack_positions(cfg)["z_front"]
    f, e, out = d.front_facet, 1.0, None
    for x_edge in d.block_x:
        sx = 1.0 if x_edge > 0 else -1.0
        tri = bd.Polygon((x_edge - sx * (f + e), z1 + e), (x_edge + sx * e, z1 - f - e), (x_edge + sx * e, z1 + e), align=None)
        cut = bd.extrude(bd.Plane.XZ * tri, amount=FAR, both=True)
        out = cut if out is None else out + cut
    return out


def rear_drop(cfg: ForearmConfig = DEFAULT) -> tuple[float, float]:
    """Where the frame's rear drops straight down, as (module y, module z): the rear face's point `ledge` under the back
    panel's step's bottom edge (BackPanelParams) - under it and behind it the frame is cut away (profile)."""
    b = cfg.drive.back
    _x, y, z = back_point(0.0, b.bottom - b.ledge, 0.0, cfg)
    return y, z


def profile(cfg: ForearmConfig = DEFAULT):
    """The frame's outline seen along the elbow axis, as (u, v) = (module y, module z): an octagon about the elbow axis
    (end_sides, a flat on each axis end_r off it) and the tower round the roll axis (its top tower_y, from its rear to the
    front face), their hull, cut off at the front face and behind the rear line (rear_line()); under the back panel the
    rear one vertical face down from rear_drop(), the MKS board out past it; the bottom end_bottom under the elbow axis,
    its two corners cut at 45 deg (bottom_facet: at the front face - the octagon's own facet there squared off first, so
    no sliver of it is left - and at the vertical face) - straight sides, sharp corners."""
    d, S = cfg.drive, stack_positions(cfg)
    y_e, n = S["y_elbow"], d.end_sides
    end = faceted_end(d.end_r, (y_e, 0.0), n)
    z0, z1 = S["z_tower_rear"], S["z_front"]
    tower = bd.Pos(0.0, (z0 + z1) / 2.0) * bd.Rectangle(2.0 * d.tower_y, z1 - z0)
    hull = bd.make_hull((end + tower).edges())
    (nu, nv), dist = rear_line(cfg)
    behind = (bd.Pos(y_e + nu * (dist - FAR), nv * (dist - FAR)) * bd.Rot(0.0, 0.0, math.degrees(math.atan2(nv, nu)))
              * bd.Rectangle(2.0 * FAR, 2.0 * FAR))
    outline = hull & (bd.Pos(0.0, z1 - FAR) * bd.Rectangle(2.0 * FAR, 2.0 * FAR)) & behind
    y_b, (y_v, z_v), f = y_e - d.end_bottom, rear_drop(cfg), d.bottom_facet
    y_facet = y_e - d.end_r + z1 - d.end_r * math.tan(math.pi / n)     # the octagon's front-bottom facet meets the front face
    if y_b < y_facet:                                                    # square that corner before the bottom's own facet
        outline = outline + bd.Polygon((y_b - 1.0, 0.0), (y_facet + 1.0, 0.0), (y_facet + 1.0, z1), (y_b - 1.0, z1), align=None)
    cut = bd.Polygon((y_v, z_v), (-FAR, z_v), (-FAR, -FAR), (y_v, -FAR), align=None)                    # behind the drop
    cut = cut + bd.Polygon((y_b, -FAR), (y_b, FAR), (-FAR, FAR), (-FAR, -FAR), align=None)               # under the bottom
    cut = cut + bd.Polygon((y_b - 1.0, z_v + f + 1.0), (y_b + f + 1.0, z_v - 1.0), (y_b - 1.0, z_v - 1.0), align=None)
    cut = cut + bd.Polygon((y_b - 1.0, z1 - f - 1.0), (y_b + f + 1.0, z1 + 1.0), (y_b - 1.0, z1 + 1.0), align=None)
    return outline - cut


def spigot_face(cfg: ForearmConfig = DEFAULT, add: float = 0.0):
    """The frame's key seen along the elbow axis, as a face in (u, v) = (module y, module z): an octagon about the elbow
    axis (end_sides, a flat on each axis), spigot_af across flats - `add` out from it all round (the flange's recess)."""
    d = cfg.drive
    return faceted_end(d.spigot_af / 2.0 + add, (stack_positions(cfg)["y_elbow"], 0.0), d.end_sides)


def build_elbow_flange(cfg: ForearmConfig = DEFAULT):
    """The elbow flange (elbow_flange) in the module frame - its own part under the frame's underside about the elbow
    axis (coupler_steps): the post over j1_link's bore, its foot chamfered post_chamfer at 45 deg (the design language's
    edge), the shoulder on the upper elbow bearing's inner ring, the stub in it; the pin bore (blind from the stub's end),
    the elbow 90T's 4x M4 clearance through it, the recess in its top over the frame's spigot (spigot_fit a side)."""
    d, y_e = cfg.drive, stack_positions(cfg)["y_elbow"]
    (post_dia, p0, p1), *rest = coupler_steps(cfg)
    post = x_cylinder(post_dia / 2.0, p1 - p0, (y_e, 0.0), p0)
    body = post.chamfer(d.post_chamfer, None, [post.edges().sort_by(bd.Axis.X)[0]])
    for dia, a, b in rest:
        body = body + x_cylinder(dia / 2.0, b - a, (y_e, 0.0), a)
    body = body - x_cylinder(d.pin_bore_dia / 2.0, d.pin_bore_x[1] - d.pin_bore_x[0] + NUDGE, (y_e, 0.0), d.pin_bore_x[0] - NUDGE)
    for y, z in pulley_bolt_points(cfg):
        body = body - x_cylinder(d.flange_bolt_dia / 2.0, p1 - d.stub_x[0] + 2 * NUDGE, (y_e + y, z), d.stub_x[0] - NUDGE)
    body = body - yz_prism(spigot_face(cfg, d.spigot_fit), p1 - d.spigot_h, p1 + NUDGE)
    return single_solid(body)


def build_block(cfg: ForearmConfig = DEFAULT):
    """The frame (forearm_roll_block) in the module frame: ONE body round the motor - the profile (an octagon about the
    elbow axis, hulled up to the tower round the roll axis) from the underside (block_x[0], the spigot under it that keys
    the elbow flange - its own part, build_elbow_flange) to the side (+N) face, closed, the tower cut to the forearm flange's octagon (tower_section)
    and the front face's two long edges faceted (front_facet); the motor's pocket between the floor and the side wall, open
    down through the bottom and at the back, behind the frame's vertical face (the MKS board out past it; the motor + board
    slide in from there along the motor's axis), a groove inside each wall at the board's side plugs, its inside corner at
    the open end cut at 45 deg; its front wall the plate (the pilot hole, the motor's 4 M3 holes with their heads'
    counterbores - whole under the pilot hole), the plate's face the frame's one front face, nothing proud of it (the frame prints flat on
    it) - in it the roll belt's tensioner's M5 slot (its spacer stands on the face: build_idler_spacer) and its nut's
    channel under the face, the nut in from the pocket, whose far face is set back to the channel over its upper part -;
    the tower: bearing 1's seat from the shaft's bay behind it -
    bored on through the frame's back -, the lip (the spacer), bearing 2's seat open through the front face - 4 of wall
    inside the facets, the pulley's core turning over it -;
    the rear face: the back panel's step across it down to just under the bay's bore, the magnets' pockets;
    the elbow 90T's 4x M4 up through the spigot into nuts in hex channels, open into the pocket."""
    d, S = cfg.drive, stack_positions(cfg)
    y_e = S["y_elbow"]
    # the material first: the profile across the frame's depth, the tower cut to the forearm flange's octagon and the
    # front face's long edges faceted (straight end to end: they leave bearing 2's seat its wall), the outline chamfered on
    # both side faces (lib/style.py EDGE_CHAMFER), the spigot under it (from 1 mm inside: one body)
    prism = yz_prism(profile(cfg), d.block_x[0], d.block_x[1]) & _z_prism(tower_section(cfg))
    body = chamfer_outline(prism - front_facets(cfg), (1.0, 0.0, 0.0))
    body = body + yz_prism(spigot_face(cfg), d.block_x[0] - d.spigot_h, d.block_x[0] + 1.0)
    i, (ix, iy) = d.idler, roll_idler_xy(cfg)
    # the motor's pocket, between the floor and the side wall, from the board's back to the plate, open on down out through
    # the octagon's bottom; the plate in front of it: the pilot hole and the motor's four M3 holes, each screw's head flush
    # in a counterbore in the front face, the motor centred on the elbow axis
    _y0, y1, z0, z1 = motor_pocket(cfg)
    body = body - box((S["x_cradle"], S["x_side"]), (S["y_elbow"] - d.end_r - 1.0, y1), (z0, z1))
    # the board's two side plugs, at the walls: a groove inside each from the plug down out through the bottom, open at the
    # back past the frame's vertical face, its inside corner there (its end wall x its skin) cut at 45 deg (plug_corner)
    for x0, x1, sy0, sy1, sz0, sz1 in plug_slots(cfg):
        skin, c = (x0, d.plug_corner) if x0 < 0.0 else (x1, -d.plug_corner)    # c: into the groove from its skin
        inner = x1 if x0 < 0.0 else x0
        section = [(skin, sz0), (inner, sz0), (inner, sz1), (skin + c, sz1), (skin, sz1 - abs(c))]
        body = body - hull_solid([(x, y, z) for x, z in section for y in (sy0, sy1)])
    h = d.motor_holes
    body = body - cylinder(h.pilot_dia / 2.0, d.pad_t + 2 * NUDGE, (S["x_motor"], S["y_motor"]), z0=S["z_motor_face"] - NUDGE)
    for xy in pad_bolt_points(cfg):
        body = body - cylinder(h.bolt_dia / 2.0, d.pad_t + 2 * NUDGE, xy, z0=S["z_motor_face"] - NUDGE)
        body = body - cylinder(h.pocket_dia / 2.0, h.screw.head_h + NUDGE, xy, z0=S["z_motor_screws"])
    # the tower, from the bay to the front face: bearing 1's seat, the lip, bearing 2's seat (open through the top)
    r_seat = (d.bearing_od + d.seat_add) / 2.0
    body = body - cylinder(r_seat, d.bearing_width + NUDGE, z0=S["z_bearing_1"] - NUDGE)
    body = body - cylinder(d.lip_id / 2.0, d.lip + 2 * NUDGE, z0=S["z_lip"] - NUDGE)
    body = body - cylinder(r_seat, d.bearing_width + NUDGE, z0=S["z_bearing_2"])
    # the shaft's bay behind bearing 1, bored on through the frame's back (the shaft, bearing 1 on it, goes in along the
    # axis from behind); the back panel's step across the rear face, full width, from the tower's top down to its bottom
    # edge just under the bay's bore; the frame's magnets' pockets in the step's floor
    body = body - cylinder(d.bay_r, S["z_bearing_1"] + FAR, z0=-FAR)
    b, s_top = d.back, _back_top(cfg)
    body = body - _on_back(bd.Pos(0.0, (b.bottom + s_top) / 2.0) * bd.Rectangle(2.0 * FAR, s_top - b.bottom), -1.0, b.t + 1.0, cfg)
    for x, s in b.magnet_points:
        body = body - _on_back(bd.Pos(x, s) * bd.Circle(b.pocket_dia / 2.0), b.t - NUDGE, b.pocket_depth + NUDGE, cfg)
    # the elbow pulley's 4x M4 through the elbow flange into the frame: clearance up through the spigot to the nut seat,
    # then each nut's hex channel (a flat toward the elbow axis) on up through the floor into the motor's pocket, where the
    # nut drops in before the motor
    x_end, x_key = nut_channel_end(cfg), d.block_x[0] - d.spigot_h
    for y, z in pulley_bolt_points(cfg):
        body = body - x_cylinder(d.pulley_bolt_dia / 2.0, d.nut_seat_x - x_key + 2 * NUDGE, (y_e + y, z), x_key - NUDGE)
        body = body - _x_hex(d.nut_af, x_end - d.nut_seat_x, (y_e + y, z), d.nut_seat_x, math.degrees(math.atan2(z, y)))
    # the tensioner's M5: its slot (a stadium along X, the idler's push, from slot's out end to its in end) down through
    # the plate from the front face, on past the screw's tip; the nut's channel under the face along X, past the slot's
    # ends both ways (the nut flats-on, sliding with it), and its way in: a recess in the plate's inner face from the
    # motor's pocket (entry inside its top edge) along +Y into the channel, under it the pocket's far face set back to the
    # channel's near side over its upper part, then 45 deg back to the face (roll_idler_setback): open from below
    tip = S["z_idler_top"] - i.screw_len
    (out, inn), mid = i.slot, ix + sum(i.slot) / 2.0
    body = body - bd.Pos(mid, iy, tip - i.tip_clear) * bd.extrude(bd.SlotCenterToCenter(inn - out, i.slot_w), amount=S["z_front"] - tip + i.tip_clear + NUDGE)
    half, corner = i.nut.af / 2.0 + i.nut_fit, i.nut.af / math.sqrt(3.0) + i.nut_fit
    nut_z = (S["z_idler_roof"] - i.nut.h - i.nut_fit, S["z_idler_roof"])
    body = body - box((ix + out - corner, ix + inn + corner), (iy - half, iy + half), nut_z)
    body = body - box((ix - corner, ix + corner), (y1 - i.entry, iy), nut_z)
    y_face, y_back, z_low, z_top = roll_idler_setback(cfg)
    body = body - box((S["x_cradle"], S["x_side"]), (y_face - NUDGE, y_back), (z_low, z_top))
    slope = bd.Polygon((y_face - NUDGE, z_low + NUDGE), (y_back, z_low + NUDGE), (y_face - NUDGE, z_low - (y_back - y_face) - NUDGE), align=None)
    body = body - yz_prism(slope, S["x_cradle"], S["x_side"])
    return single_solid(body)


def build_pulley(cfg: ForearmConfig = DEFAULT):
    """The pulley (forearm_roll_pulley) in the module frame - the roll's output: the integral 90T ring (two flanges) on
    a Ø44 core, from the ring's rear flange on; under it the Ø33 shoulder on down to bearing 2's inner ring (the flange
    over the frame's front face), its hub - a journal through bearing 2, then the neck (neck_dia, under the bearing's
    bore: bearing 2 slides over it) on through the lip to bearing 1's front face, where the shaft's journal meets it;
    its front face the ring's, flat (no spigot: the pulley prints on it), on the forearm wall's flat elbow face; the
    cable bore, straight through, and the rotor clamp's 4 holes end to end (the screws come from the wall)."""
    d, S = cfg.drive, stack_positions(cfg)
    j_r = d.pulley_journal_dia / 2.0
    z_end, z_core = S["z_wall"], S["z_ring_flange_1"]
    # the core: the neck, the hub, the shoulder (on up to the ring's rear flange), the core under the ring - then every
    # cut, then the ring fused on LAST (an annulus on the core, so no boolean ever runs through its 90 grooves)
    body = cylinder(d.neck_dia / 2.0, S["z_bearing_2"] - S["z_meet"], z0=S["z_meet"])
    body = body + cylinder(j_r, S["z_boss"] - S["z_bearing_2"], z0=S["z_bearing_2"])
    body = body + cylinder(d.shoulder_dia / 2.0, z_core - S["z_boss"], z0=S["z_boss"])
    body = body + cylinder(d.ring_core_dia / 2.0, S["z_ring_end"] - z_core, z0=z_core)
    # the cable bore and the rotor clamp's clearance, end to end
    body = body - cylinder(d.bore / 2.0, z_end - S["z_meet"] + 2 * NUDGE, z0=S["z_meet"] - NUDGE)
    for x, y in clamp_points(cfg):
        body = body - cylinder(d.clamp_bolt_dia / 2.0, z_end - S["z_meet"] + 2 * NUDGE, (x, y), z0=S["z_meet"] - NUDGE)
    ring = gt2_ring(d.ring_teeth, d.ring_width, d.ring_flange_dia, d.ring_flange_t, z0=S["z_ring"], inner_dia=d.ring_core_dia - 0.2)
    return single_solid(body + ring)


def build_shaft(cfg: ForearmConfig = DEFAULT):
    """The shaft (forearm_roll_shaft) in the module frame - a collar that holds bearing 1: its journal through bearing 1
    to the bearing's front face, where the pulley's neck meets it, the Ø33 shoulder on bearing 1's inner ring, the flange
    behind it with the rotor clamp's four nuts (closed hex pockets open to its rear face); the cable
    bore."""
    d, S = cfg.drive, stack_positions(cfg)
    j_r = (d.bearing_bore + d.journal_add) / 2.0
    z0 = S["z_shaft_end"]
    body = cylinder(j_r, S["z_meet"] - S["z_bearing_1"], z0=S["z_bearing_1"])
    body = body + cylinder(d.shoulder_dia / 2.0, d.run_gap, z0=S["z_shoulder_1"])
    body = body + cylinder(d.collar_od / 2.0, S["z_shoulder_1"] - z0, z0=z0)
    body = body - cylinder(d.bore / 2.0, S["z_meet"] - z0 + 2 * NUDGE, z0=z0 - NUDGE)
    af, p0, p1 = clamp_nut_pocket(cfg)
    for x, y in clamp_points(cfg):
        body = body - cylinder(d.clamp_bolt_dia / 2.0, S["z_meet"] - z0 + 2 * NUDGE, (x, y), z0=z0 - NUDGE)
        body = body - nut_pocket(x, y, af, p0 - NUDGE, p1)
    return single_solid(body - home_magnet_pocket(cfg))


def _back_face_of(solid, cfg: ForearmConfig = DEFAULT):
    """`solid`'s planar face on the rear face's plane (back_face), facing out of it."""
    _z0, (nu, nv), _t = back_face(cfg)
    n, p = bd.Vector(0.0, nu, nv), bd.Vector(*back_point(0.0, 0.0, 0.0, cfg))
    faces = [f for f in solid.faces() if f.geom_type == bd.GeomType.PLANE and f.normal_at().dot(n) > 0.999
             and abs((f.center() - p).dot(n)) < 1e-6]
    if len(faces) != 1:
        raise ValueError(f"expected one face on the rear face's plane, got {len(faces)}")
    return faces[0]


def build_back_panel(cfg: ForearmConfig = DEFAULT):
    """The back panel (forearm_roll_back_panel) in the module frame: the part in the frame's step on the rear face, as
    wide as the frame less side_clear, from gap over the step's bottom edge up to side_clear inside the tower's octagon
    (its top and the facets at its top corners: tower_section); the plate standing proud out of the rear face over it -
    its sides the frame's side faces carried on, its top end and top corners the tower's facets, its outer outline
    chamfered (proud_prism, lib/style.py EDGE_CHAMFER); behind the plate the room carried proud deep - the plate clear
    of the turning shaft's rear face with no relief -, closed by the skirt (skirt_w, off the tower's facets too), the
    posts round the magnets' pockets standing on the step's floor, the pockets where they were with the panel flush; the
    grill's slots through it over the bay and the opening (back_grill); the cables' keyhole from the roll axis down out
    through its bottom edge (back_keyhole). No locating rim."""
    d, b = cfg.drive, cfg.drive.back
    _z0, (nu, nv), _t = back_face(cfg)
    out = (0.0, nu, nv)
    s_top, half = _back_top(cfg), d.block_x[1] - b.side_clear
    rect = bd.Pos(0.0, (b.bottom + b.gap + s_top) / 2.0) * bd.Rectangle(2.0 * half, s_top - b.bottom - b.gap)
    tower = _z_prism(tower_section(cfg, b.side_clear))
    step = _on_back(rect, 0.0, b.t, cfg) & tower
    into = 0.5                                                   # the prism's start behind the rear face (proud_prism)
    chamfer = min(b.proud, EDGE_CHAMFER)
    body = step + proud_prism(_on_back(rect, -b.proud, b.proud + into, cfg) & tower, out, chamfer, into)
    depth = b.t - b.proud                                        # the plate's inner face, in from the rear face
    outline = room_outline(body, back_point(0.0, 0.0, 0.0, cfg), out, (depth, b.t - NUDGE), b.skirt_w)   # off the sides, the
    room = bd.extrude(outline.moved(bd.Location((0.0, -nu * depth, -nv * depth))), amount=b.proud + NUDGE, dir=(0.0, -nu, -nv))  # facets
    post_r, sink = b.pocket_dia / 2.0 + b.skirt_w, depth - NUDGE
    for x, s in b.magnet_points:
        room = room - _on_back(bd.Pos(x, s) * bd.Circle(post_r), sink, b.proud + 2 * NUDGE, cfg)
        for strip in post_bridges(outline, back_point(x, s, 0.0, cfg), post_r, b.post_join):
            room = room - bd.extrude(strip.moved(bd.Location((0.0, -nu * sink, -nv * sink))), amount=b.proud + 2 * NUDGE, dir=(0.0, -nu, -nv))
    body = body - room
    for x, s in b.magnet_points:
        body = body - _on_back(bd.Pos(x, s) * bd.Circle(b.pocket_dia / 2.0), b.t - b.pocket_depth, b.pocket_depth + NUDGE, cfg)
    return single_solid(body - back_grill(cfg) - back_keyhole(cfg))


def build_idler_spacer(cfg: ForearmConfig = DEFAULT):
    """The roll belt tensioner's printed spacer (RollIdlerParams; parts/joints/roll_idler_spacer), axis on Z: its land
    (land_dia x land_h) on z=0, under the idler's bearing inner ring; its riser (riser_dia) on up to
    z = roll_idler_spacer_h(), on the frame's front face; the axle's slot_w through both. Prints riser down."""
    i, height = cfg.drive.idler, roll_idler_spacer_h(cfg)
    body = cylinder(i.land_dia / 2.0, i.land_h) + cylinder(i.riser_dia / 2.0, height - i.land_h, z0=i.land_h)
    return single_solid(body - through(i.slot_w / 2.0, height))
