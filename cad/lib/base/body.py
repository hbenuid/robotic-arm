"""build123d builders of the base and its motor mount from a BaseConfig, both in the base's part frame.

Every feature but the joint's bolts runs along the part's Y (the base_yaw axis), so the bodies are built in a working
frame whose +Z is the part's +Y - part (x, y, z) = working (x, -z, y), the helpers below take part coordinates - and
turned into the part frame once at the end (Rot(-90, 0, 0)), like lib/upper_arm/link.py.

With cfg.joint (DEFAULT) the SolidWorks body is cut at x = split_x: build_base keeps the -X side (the tower, the
plate's neck) and ends in two posts with the M4 holes and the nuts' pockets, the window between them opening into the
motor mount; build_motor_mount (cfg.mount) is the base's other half - the same leaning walls carried on from the
joint face to a round end about mount_end_x() (_mount_d: the wedge and a cone round that centre), the foot round it,
the plate with the motor's seat and the belt's idler's seat (cfg.idler), and two posts at the joint facing the base's,
the M4 through both, their heads in counterbores in the mount's posts, and with cfg.key a tapered key on each of
the base's posts in a pocket in the mount's (_joint_key); build_yaw_idler_spacer is that idler's printed
spacer. With cfg.split (DEFAULT) build_base keeps what is under the cut at the plate's top (_split_base: the band under
the plate, the plate cut along its slope, the frame round the window, the tower bolts' holes and nuts' pockets) and
build_base_tower is the rest, the tower; both parts' frames round the window between the posts (_joint_frame). Without it (LEGACY)
build_base is the whole SolidWorks part. With a shell draft (DEFAULT) the walls lean out going down, inside and out:
_d's cylinder becomes a cone round the axis and its block a wedge between leaning planes (_dd); with cfg.foot (DEFAULT)
they stand on a flange with a straight chamfer up the wall (a cone and a wedge again) and the screw holes through it;
with cfg.slits (DEFAULT) a band of upright slits runs through both parts' walls (_slit_cuts).
With neither (LEGACY) the cones are _d's cylinders and the wedges its blocks."""
from __future__ import annotations

import math
from functools import partial

import build123d as bd

from lib.base.layout import (
    chamfer_inset,
    flare_points,
    foot_holes,
    home_board_box,
    home_board_points,
    home_outline,
    home_reliefs,
    home_screw_points,
    inner_r,
    joint_bolt_points,
    joint_key_sections,
    joint_key_y,
    joint_stations,
    joint_window,
    motor_face_y,
    motor_holes,
    motor_screw_y,
    mount_end_x,
    mount_foot_holes,
    mount_inner_half,
    outer_r,
    side_stub_x,
    slit_band,
    slits,
    tower_bolt_points,
    tower_bolt_y,
    yaw_idler_slot,
    yaw_idler_spacer_h,
)
from lib.base.params import DEFAULT, BaseConfig
from lib.geom import align_min, cylinder, faceted_end, hex_circumdiameter, hex_prism, single_solid, through
from lib.motors import NEMA17_FACE
from lib.units import NUDGE


def _pt(x: float, z: float) -> tuple[float, float]:
    """A part-frame (x, z) point in the working XY plane."""
    return (x, -z)


def _bore(radius: float, y0: float, y1: float, x: float = 0.0, z: float = 0.0):
    """A cylinder along the part's Y from y0 to y1, its axis through (x, z)."""
    return cylinder(radius, y1 - y0, _pt(x, z), z0=y0)


def _block(x: tuple, z: tuple, y: tuple):
    """A box spanning the part-frame ranges x = (x0, x1), z = (z0, z1), y = (y0, y1)."""
    (x0, x1), (z0, z1), (y0, y1) = x, z, y
    return bd.Pos((x0 + x1) / 2.0, -(z0 + z1) / 2.0, y0) * bd.Box(x1 - x0, z1 - z0, y1 - y0, align=align_min())


def _x_bore(radius: float, x: tuple, z: float, y: float):
    """A cylinder along the part's X from x[0] to x[1], its axis through (z, y)."""
    return bd.Pos(x[0], -z, y) * bd.Rot(0.0, 90.0, 0.0) * bd.Cylinder(radius, x[1] - x[0], align=align_min())


def _x_hex(across_flats: float, x: tuple, z: float, y: float):
    """A hex prism along the part's X from x[0] to x[1], its axis through (z, y), a corner toward +/-Y (up: its roof
    a peak, standing or upside down on the bed)."""
    return bd.Pos(x[0], -z, y) * bd.Rot(0.0, 90.0, 0.0) * hex_prism(across_flats, 0.0, x[1] - x[0])


def _slot(radius: float, x: tuple, z: float, y: tuple):
    """A slot along the part's X (its round ends' centres at x[0], x[1]) through the plate from y[0] to y[1]."""
    return _bore(radius, *y, x[0], z) + _bore(radius, *y, x[1], z) + _block(x, (z - radius, z + radius), y)


def _round(r: float, y: tuple, x: float = 0.0, sides: int | None = None):
    """A prism round the vertical through (x, 0) from y[0] to y[1]: a cylinder of r, or with `sides` faceted
    (lib/geom.py faceted_end: its flats r off the axis, two of them on the sides' planes z = +/- r)."""
    if sides is None:
        return _bore(r, *y, x)
    return bd.Pos(x, 0.0, y[0]) * bd.extrude(faceted_end(r, sides=sides), amount=y[1] - y[0])


def _d(r: float, x1: float, y: tuple, x0: float = 0.0, sides: int | None = None):
    """The D prism from y[0] to y[1]: a round of r about the axis (faceted with `sides`: _round) and straight sides
    z = +/- r from x0 out to x1."""
    return _round(r, y, sides=sides) + _block((x0, x1), (-r, r), y)


def _cone(r0: float, r1: float, y: tuple, x: float = 0.0, sides: int | None = None):
    """A cone round the axis (or round the vertical through (x, 0)) from y[0] (radius r0) to y[1] (radius r1) - _round's
    prism when they are equal; with `sides` a faceted frustum, its flats r0 / r1 off the axis."""
    if r0 == r1:
        return _round(r0, y, x, sides)
    if sides is None:
        return bd.Pos(x, 0.0, y[0]) * bd.Cone(r0, r1, y[1] - y[0], align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    # a tapered prism, its flats planes (a ruled loft between the two sections makes them B-splines, whose volume the
    # kernel integrates differently per machine: 2.2 mm3 on the base between the Mac and CI's x86_64 runner)
    h = y[1] - y[0]
    return bd.Pos(x, 0.0, y[0]) * bd.extrude(faceted_end(r0, sides=sides), amount=h, taper=math.degrees(math.atan2(r0 - r1, h)))


def _corner(r: float, sides: int | None) -> float:
    """How far a round of r reaches from its axis: r, or its facets' corners."""
    return r if sides is None else r / math.cos(math.pi / sides)


def _wedge(r0: float, r1: float, x: tuple, y: tuple):
    """The block from x[0] to x[1] between the planes through z = +/- r0 at y[0] and z = +/- r1 at y[1]."""
    pts = [(x[0], -r0, y[0]), (x[0], r0, y[0]), (x[0], r1, y[1]), (x[0], -r1, y[1])]
    return bd.extrude(bd.Face(bd.Wire.make_polygon(pts, close=True)), amount=x[1] - x[0], dir=(1.0, 0.0, 0.0))


def _dd(r_of, x1: float, y: tuple, sides: int | None = None):
    """_d with the radius r_of(y) at each end: a cone round the axis (faceted with `sides`) and the block out to x1
    between the leaning planes z = +/- r_of (_d itself when the walls stand straight)."""
    r0, r1 = r_of(y[0]), r_of(y[1])
    return _cone(r0, r1, y, sides=sides) + _wedge(r0, r1, (0.0, x1), y)


def _foot(cfg: BaseConfig):
    """The foot, solid: the flange (_d of foot.r, t thick, its sides out to x1) and the chamfer from its top up to the
    wall - a cone round the axis, the leaning planes on the sides - faceted like the walls (ShellParams.sides)."""
    s, f = cfg.shell, cfg.foot
    (rf, yt), (rw, yw) = flare_points(cfg)
    return (_d(f.r, s.x1, (s.y0, yt), sides=s.sides) + _cone(rf, rw, (yt, yw), sides=s.sides)
            + _wedge(rf, rw, (0.0, s.x1), (yt, yw)))


def _reach(cfg: BaseConfig) -> float:
    """How far the base reaches from the axis: the walls at the bottom face, or the foot - to their facets' corners."""
    return _corner(max(outer_r(cfg, cfg.shell.y0), cfg.foot.r if cfg.foot is not None else 0.0), cfg.shell.sides)


def _d_section(r: float, x1: float, y: float, sides: int | None = None):
    """The D outline (the round of r on -X - faceted with `sides` -, the sides out to x1) as a face at height y - a loft
    section."""
    if sides is not None:
        return bd.Pos(0.0, 0.0, y) * (faceted_end(r, sides=sides) + bd.Pos(x1 / 2.0, 0.0) * bd.Rectangle(x1, 2.0 * r)).face()
    edges = [bd.ThreePointArc((0.0, r), (-r, 0.0), (0.0, -r)), bd.Line((0.0, -r), (x1, -r)), bd.Line((x1, -r), (x1, r)),
             bd.Line((x1, r), (0.0, r))]
    return bd.Pos(0.0, 0.0, y) * bd.Face(bd.Wire(edges))


def _sector(r: float, deg: tuple, y: tuple):
    """A pie wedge of radius r about the axis between the part-frame angles deg = (from, to), from y[0] to y[1]."""
    a0, a1 = (math.radians(d) for d in deg)
    p = [_pt(r * math.cos(a), r * math.sin(a)) for a in (a0, (a0 + a1) / 2.0, a1)]
    wire = bd.Wire([bd.Line((0.0, 0.0), p[0]), bd.ThreePointArc(*p), bd.Line(p[2], (0.0, 0.0))])
    return bd.Pos(0.0, 0.0, y[0]) * bd.extrude(bd.Face(wire), amount=y[1] - y[0], dir=(0.0, 0.0, 1.0))   # the wire runs clockwise


def _walls(cfg: BaseConfig):
    """The D wall (on its foot, cfg.foot) from the bottom face to the plate's top, hollow; above it the round half and
    the sides' stubs up to the cap's top face, hollow up to the chamfer under the cap (the cap a full disc) - or, with
    cfg.tower, the sides on out to the joint, hollow above the plate to the tower's inside straight up to the cap, and
    that inside's step back to the wall under the plate, all round (_tower_under). The outside
    is one cone from the bottom face to the top face, the sides' blocks on it: two cones met at the plate's top would
    fuse into a bad face."""
    s, c, p, t = cfg.shell, cfg.cap, cfg.plate, cfg.tower
    r_in = partial(inner_r, cfg)
    r0, rp, rt = (outer_r(cfg, y) for y in (s.y0, p.y[1], c.top_y))
    side_x = s.x1 if t is not None and t.sides_to_joint else side_stub_x(cfg)
    body = (_cone(r0, rt, (s.y0, c.top_y), sides=s.sides) + _wedge(r0, rp, (0.0, s.x1), (s.y0, p.y[1]))
            + _wedge(rp, rt, (0.0, side_x), (p.y[1], c.top_y)))
    if cfg.foot is not None:
        body = body + _foot(cfg)
    top = p.y[1] if t is not None else p.y[1] + NUDGE   # with the tower, its walls stand on the plate's top
    body = body - _dd(r_in, s.x1 - s.wall, (s.y0 - NUDGE, top), sides=s.sides)
    body = body - _block((s.x1 - s.wall - NUDGE, s.x1 + NUDGE), (-s.notch_half_z, s.notch_half_z), (s.y0 - NUDGE, s.notch_y1))
    inset, ri, far = chamfer_inset(cfg), inner_r(cfg, c.chamfer_y0), r0 + 1.0
    if t is not None:   # the step first, the inside through it: the two meet in one edge
        inside = _dd(lambda y: t.inside, far, (top, c.underside_y - t.cap_chamfer), sides=s.sides)
        if t.cap_chamfer > 0.0:   # the 45 degree chamfer up into the cap's underside: the inside's section tapered in
            inside = inside + bd.Pos(0.0, 0.0, c.underside_y - t.cap_chamfer) * bd.extrude(
                _d_section(t.inside, far, 0.0, s.sides), amount=t.cap_chamfer, taper=45.0)
        return body + _tower_under(cfg, far) - inside
    if s.sides is None:
        chamfer = bd.loft([_d_section(ri, far, c.chamfer_y0), _d_section(ri - inset, far, c.underside_y)], ruled=True)
    else:   # the 45 degree chamfer as a tapered prism (planes: _cone), its far end in past the walls with the rest
        chamfer = bd.Pos(0.0, 0.0, c.chamfer_y0) * bd.extrude(_d_section(ri, far, 0.0, s.sides), amount=inset, taper=45.0)
    return body - (_dd(r_in, far, (p.y[1] - NUDGE, c.chamfer_y0), sides=s.sides) + chamfer)


def _under_inside(cfg: BaseConfig) -> float:
    """The step's top edge off the axis at the plate's top: the tower's inside, or the split's band
    (TowerSplitParams.band_inside), the ledge the tower stands on."""
    return cfg.split.band_inside if cfg.split is not None else cfg.tower.inside


def _under_y0(cfg: BaseConfig) -> float:
    """Where the step under the plate ends: flat, under_slit_clear over the slits' band (or where it meets the wall)."""
    s, t, y1 = cfg.shell, cfg.tower, cfg.plate.y[1]
    depth = (inner_r(cfg, s.y0) - _under_inside(cfg)) * math.tan(math.radians(t.under_deg))   # past where it meets the wall
    return max(slit_band(cfg)[1] + t.under_slit_clear, y1 - depth) if cfg.slits is not None else y1 - depth


def _under_void(cfg: BaseConfig, far: float):
    """The void inside the step: the D (out to `far`) at _under_inside at the plate's top, growing at under_deg going
    down, 1 past the step's flat end."""
    s, t, y1, y0 = cfg.shell, cfg.tower, cfg.plate.y[1], _under_y0(cfg)
    return bd.Pos(0.0, 0.0, y1) * bd.extrude(_d_section(_under_inside(cfg), far, 0.0, s.sides), amount=y1 - y0 + 1.0,
                                             dir=(0.0, 0.0, -1.0), taper=-(90.0 - t.under_deg))


def _tower_under(cfg: BaseConfig, far: float):
    """Under the tower's inside, all round the D out to `far` (build_base's cut at the joint face ends it in the posts):
    the inside steps back out to the wall at under_deg from the horizontal, from the plate's top down - ended flat
    under_slit_clear over the slits' band (or where it meets the wall). Where the plate is open (PlateParams.open_deg's
    sector) it holds the inside up; where the plate is, it runs on under it, so the step has no end face. With
    cfg.split the slab is left whole: build_base cuts its void through it and the plate at once."""
    s, p = cfg.shell, cfg.plate
    slab = _dd(lambda y: inner_r(cfg, y) + NUDGE, far, (_under_y0(cfg), p.y[1]), sides=s.sides)
    return slab if cfg.split is not None else slab - _under_void(cfg, far)


def _corner_slopes(cfg: BaseConfig, body):
    """`body` less the corners outside the cap's octagon at the joint end (the sides carried up, TowerParams): down from
    its two +X diagonal flats at the cap's top face at corner_deg, out to the joint face."""
    t, c, s = cfg.tower, cfg.cap, cfg.shell
    if t is None or not t.sides_to_joint or t.corner_deg <= 0.0 or s.sides is None:
        return body
    k, big = math.tan(math.radians(t.corner_deg)), 4.0 * _reach(cfg)
    box = partial(bd.Box, big, big, big, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    for sz in (1.0, -1.0):
        u = bd.Vector(1.0, -sz, 0.0).normalized()      # out across the diagonal flat (part z is working -y)
        e = bd.Vector(1.0, sz, 0.0).normalized()       # along it
        n = (bd.Vector(0.0, 0.0, 1.0) + u * k).normalized()
        above = bd.Plane(origin=u * s.r + bd.Vector(0.0, 0.0, c.top_y), x_dir=e, z_dir=n) * box()
        outside = bd.Plane(origin=u * s.r, x_dir=e, z_dir=u) * box()
        body = body - (above & outside)
    return body


def _cap(cfg: BaseConfig, body):
    """The boss under the cap, the groove and the seat ring on top, the bearing bore, the r 0.5 rounds."""
    c, b = cfg.cap, cfg.bore
    body = body + _bore(c.boss_r, c.boss_y0, c.underside_y + NUDGE)
    body = body - _bore(c.groove_r[1], c.groove_y0, c.top_y + NUDGE)
    body = body + _bore(c.groove_r[0], c.groove_y0 - NUDGE, c.ring_top_y)
    body = body - _bore(b.upper_dia / 2.0, b.lip_y[1], c.ring_top_y + NUDGE)
    body = body - _bore(b.lip_dia / 2.0, b.lip_y[0] - NUDGE, b.lip_y[1] + NUDGE)
    body = body - _bore(b.lower_dia / 2.0, c.boss_y0 - NUDGE, b.lip_y[0])
    rounds = {(c.top_y, c.groove_r[1]), (c.ring_top_y, c.groove_r[0]), (c.ring_top_y, b.upper_dia / 2.0),
              (c.boss_y0, b.lower_dia / 2.0)}
    edges = [e for e in body.edges().filter_by(bd.GeomType.CIRCLE)
             if any(abs(e.arc_center.Z - y) < 1e-6 and abs(e.radius - r) < 1e-6 for y, r in rounds)]
    return body.fillet(c.fillet, edges)


def _motor_seat(cfg: BaseConfig, plate):
    """`plate` less the motor's window and its 4 holes (slots of +/- travel along X when it has any) - or, with
    motor.holes (DEFAULT), with the pad under it round the motor's face (pad_t, the NEMA 17 face's square), less the
    pilot's round hole and the 4 round holes through both, each with its counterbore (pocket_dia, the screw's head_h
    deep) from the plate's top: the heads flush."""
    p, m = cfg.plate, cfg.motor
    y, (cx, cz) = (p.y[0] - NUDGE, p.y[1] + NUDGE), m.centre
    if m.holes is None:
        plate = plate - _block(m.window_x, (cz - m.window_half_z, cz + m.window_half_z), y)
        for x, z in motor_holes(cfg):
            plate = plate - (_slot(m.hole_dia / 2.0, (x - m.travel, x + m.travel), z, y) if m.travel > 0.0 else _bore(m.hole_dia / 2.0, *y, x, z))
        return plate
    h, face, half = m.holes, motor_face_y(cfg), NEMA17_FACE / 2.0
    if m.pad_t > 0.0:
        plate = plate + _block((cx - half, cx + half), (cz - half, cz + half), (face, p.y[0] + NUDGE))
    y = (face - NUDGE, p.y[1] + NUDGE)
    plate = plate - _bore(h.pilot_dia / 2.0, *y, cx, cz)
    for x, z in motor_holes(cfg):
        plate = plate - _bore(m.hole_dia / 2.0, *y, x, z) - _bore(h.pocket_dia / 2.0, motor_screw_y(cfg), y[1], x, z)
    return plate


def _plate(cfg: BaseConfig):
    """The motor plate across the D: the central opening (out to the wall on the -X side), the curved slot (with
    plate.arc_slot: the SolidWorks base's), the motor's seat and, on the SolidWorks base, the belt slot (the motor mount
    has none)."""
    s, p, m = cfg.shell, cfg.plate, cfg.motor
    ri, y = inner_r(cfg, p.y[0]), (p.y[0] - NUDGE, p.y[1] + NUDGE)   # the inside at the plate's underside, its widest
    plate = _d(ri, s.x1 - s.wall, p.y, sides=s.sides)
    plate = plate - _bore(p.opening_r, *y) - _sector(_corner(ri, s.sides) + 1.0, p.open_deg, y)
    if p.arc_slot:
        arc = bd.CenterArc((0.0, 0.0), p.arc_slot_r, -p.arc_slot_half_deg, 2.0 * p.arc_slot_half_deg)
        plate = plate - bd.Pos(0.0, 0.0, y[0]) * bd.extrude(bd.SlotArc(arc, p.arc_slot_w), amount=y[1] - y[0])
    plate = _motor_seat(cfg, plate)
    if cfg.joint is None:
        cz = m.centre[1]
        plate = plate - (_block((s.r - 5.0, m.slot_x1), (cz - m.slot_half_z, cz + m.slot_half_z), y) - _bore(s.r, y[0] - NUDGE, y[1] + NUDGE))
    return plate


def _rim(cfg: BaseConfig):
    """The U rim under the plate round the motor's face (open toward the axis, its ends on the shell's outer round) -
    the SolidWorks base's; the motor mount has none."""
    s, p, m = cfg.shell, cfg.plate, cfg.motor
    cz, h, out = m.centre[1], m.rim_half, m.rim_half + m.rim_wall
    rim = _block((s.r - 10.0, m.slot_x1 + m.rim_wall), (cz - out, cz + out), (m.rim_y0, p.y[0] + NUDGE))
    rim = rim - _block((s.r - 11.0, m.slot_x1), (cz - h, cz + h), (m.rim_y0 - NUDGE, p.y[0] + 2.0 * NUDGE))
    return rim - _bore(s.r, m.rim_y0 - NUDGE, p.y[0] + 2.0 * NUDGE)


def _side(cfg: BaseConfig, x: tuple):
    """Everything of the SolidWorks body between x[0] and x[1] (a box past it on every other side)."""
    s, half = cfg.shell, _reach(cfg) + 1.0
    return _block(x, (-half, half), (s.y0 - 1.0, cfg.cap.top_y + 1.0))


def _posts(cfg: BaseConfig):
    """The base's two posts at the joint: post_t thick behind the joint face, from each side wall in to the motor
    mount's inside (the window between them), from the bottom face up to the plate's underside - out to the inside at
    the bottom face and, when the walls lean, cut back to their outside above."""
    s, p, j = cfg.shell, cfg.plate, cfg.joint
    ri, w_in = inner_r(cfg, s.y0), mount_inner_half(cfg)
    x, y = (j.split_x - j.post_t, j.split_x), (s.y0, p.y[0] + NUDGE)
    posts = _block(x, (w_in, ri + NUDGE), y) + _block(x, (-ri - NUDGE, -w_in), y)
    if s.draft == 0.0:
        return posts
    return posts & _dd(partial(outer_r, cfg), s.x1, (s.y0 - 1.0, p.y[1]), sides=s.sides)


def _x_prism(pts, x: tuple):
    """A prism along the part's X from x[0] to x[1] over the polygon `pts`, (z, y) points in the part frame."""
    plane = bd.Plane(origin=(x[0], 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))   # (u, v) -> working (x[0], u, v)
    return bd.extrude(plane * bd.Polygon(*[(-z, y) for z, y in pts], align=None), amount=x[1] - x[0], dir=(1.0, 0.0, 0.0))


def _joint_frame(cfg: BaseConfig, x: tuple):
    """The frame between a part's joint posts from x[0] to x[1] (TowerSplitParams): from the bottom face up to the
    plate's top, out into the posts, less the window (lib/base/layout.py joint_window)."""
    s, p, w = cfg.shell, cfg.plate, mount_inner_half(cfg) + NUDGE
    return _block(x, (-w, w), (s.y0, p.y[1])) - _x_prism(joint_window(cfg), (x[0] - NUDGE, x[1] + NUDGE))


def _split_base(cfg: BaseConfig, body):
    """The base under the cut (TowerSplitParams): `body` up to the plate's top; the step's void (_under_void) cut
    through the step and the plate at once - each slope flat one face, the plate's edge the band's slope - up to the
    joint posts' back faces; past them, out to the joint face, the frame between the posts (_joint_frame) and the
    window through all of it, under the plate's last post_t, which stays across the end: the tie bar. The tower bolts'
    holes (hole_dia) down from the cut into their nuts' hex pockets (nut_pocket_af, a flat toward the axis), which
    open under the step: the nuts go in from below."""
    s, p, j, sp = cfg.shell, cfg.plate, cfg.joint, cfg.split
    big, x = _reach(cfg) + 1.0, (j.split_x - j.post_t, j.split_x)
    body = body & _block((-big, big), (-big, big), (s.y0 - 1.0, p.y[1]))
    body = body - (_under_void(cfg, outer_r(cfg, s.y0) + 1.0) & _block((-big, x[0]), (-big, big), (s.y0 - 1.0, p.y[1] + 1.0)))
    body = body + _joint_frame(cfg, x) - _x_prism(joint_window(cfg), (x[0] - NUDGE, x[1] + NUDGE))
    y_nut, y0 = tower_bolt_y(cfg)["y_nut"], _under_y0(cfg) - 1.0
    for x, z, deg in tower_bolt_points(cfg):
        body = body - _bore(sp.hole_dia / 2.0, y_nut - NUDGE, p.y[1] + NUDGE, x, z)
        body = body - bd.Pos(*_pt(x, z), y0) * hex_prism(sp.nut_pocket_af, math.radians(30.0 - deg), y_nut - y0)
    return body


def _bolt_holes(cfg: BaseConfig, body):
    """`body` less the 4 M4 clearance holes along X through the posts and the ears."""
    j, st = cfg.joint, joint_stations(cfg)
    x = (st["x_post"] - 1.0, st["x_face"] + 1.0)
    for z, y in joint_bolt_points(cfg):
        body = body - _x_bore(j.bolt_dia / 2.0, x, z, y)
    return body


def _section(pts, grow: float):
    """A planar polygon of working (u, v) points on the XY plane, grown `grow` outward (its corners sharp)."""
    face = bd.Face(bd.Wire.make_polygon([bd.Vector(u, v, 0.0) for u, v in pts], close=True))
    return bd.offset(face, grow, kind=bd.Kind.INTERSECTION).faces()[0] if grow > 0.0 else face


def _joint_key(cfg: BaseConfig, sz: int, grow: float = 0.0, extra: float = 0.0, past: float = 0.0):
    """One joint key (KeyParams; lib/base/layout.py joint_key_sections) at z = sz * key.z - or, with grow = key.fit and
    extra = key.relief, its pocket: the V across (x, z) extruded along Y, the 45 degree ends (x, y) extruded along Z,
    each grown `grow` outward, their common part. Every face a plane."""
    across, along = joint_key_sections(cfg, extra=extra, past=past, sz=sz)
    (lo, hi), span = joint_key_y(cfg), cfg.key.root_w + 2.0 * (past + grow) + 2.0
    v = bd.Pos(0.0, 0.0, lo - span) * bd.extrude(_section([_pt(x, z) for x, z in across], grow),
                                                 amount=hi - lo + 2.0 * span, dir=(0.0, 0.0, 1.0))
    on_xz = bd.Location(bd.Plane(origin=(0.0, 0.0, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0)))   # (u, v) -> (u, 0, v)
    ends = bd.Pos(0.0, -sz * cfg.key.z, 0.0) * bd.extrude(on_xz * _section(along, grow), amount=span, both=True)
    return v & ends


def _head_bores(cfg: BaseConfig, body):
    """`body` (the motor mount) less the screws' heads' counterbores: head_bore wide, from the posts' inner faces in to
    the heads' bearing faces."""
    j, st = cfg.joint, joint_stations(cfg)
    x = (st["x_head"], st["x_face"] + 1.0)
    for z, y in joint_bolt_points(cfg):
        body = body - _x_bore(j.head_bore / 2.0, x, z, y)
    return body


def _foot_holes(cfg: BaseConfig, body, holes=None):
    """`body` less the foot's screw holes (the base's, or `holes`) down through the flange and their spot-faces from the
    flange's top up through the chamfer (none without a foot)."""
    f, s = cfg.foot, cfg.shell
    if f is None:
        return body
    yt, y1 = s.y0 + f.t, s.y0 + f.flare_h + NUDGE
    for x, z in foot_holes(cfg) if holes is None else holes:
        body = body - _bore(f.hole_dia / 2.0, s.y0 - NUDGE, yt + NUDGE, x, z) - _bore(f.spot_dia / 2.0, yt, y1, x, z)
    return body


def _slit_cuts(cfg: BaseConfig, body, part: str):
    """`body` less its slits (cfg.slits; lib/base/layout.py slits(): `part` "base" or "mount"): each a round-ended slot
    w x h in the plane across its normal at the band's middle, cut horizontally through the leaning wall - the wall's
    half and the lean over half the slit's height each side of the mid-surface, 1 past."""
    if cfg.slits is None:
        return body
    sl, s = cfg.slits, cfg.shell
    y0, y1 = slit_band(cfg)
    depth = s.draft * sl.h / 2.0 + s.wall / 2.0 + 1.0
    cutter = None
    for x, z, deg in slits(cfg, part):
        a = math.radians(deg)
        plane = bd.Plane(origin=(x, -z, (y0 + y1) / 2.0), x_dir=(math.sin(a), math.cos(a), 0.0),
                         z_dir=(math.cos(a), -math.sin(a), 0.0))
        cut = bd.extrude(plane * bd.SlotOverall(sl.h, sl.w, rotation=90.0), amount=depth, both=True)
        cutter = cut if cutter is None else cutter + cut
    return body - cutter


def build_base(cfg: BaseConfig = DEFAULT):
    """The base: the whole SolidWorks part (cfg.joint None), else its -X side up to the joint face, the posts, the M4
    holes and the nuts' hex pockets (from the posts' back face, nut.h deep), a joint key on each post (cfg.key); the
    home sensor's bracket's M3 holes through the plate and its nuts' hex pockets in the plate's top (cfg.home); the
    foot's screw holes (cfg.foot), the slits (cfg.slits). With cfg.split only what is under the cut at the plate's
    top (_split_base: the tower is build_base_tower's), and no home sensor's holes (YawHomeParams: not placed)."""
    sp = cfg.split
    body = (_walls(cfg) if sp is not None else _cap(cfg, _walls(cfg))) + _plate(cfg)
    if cfg.joint is None:
        body = body + _rim(cfg)
    else:
        j, st = cfg.joint, joint_stations(cfg)
        body = _corner_slopes(cfg, body & _side(cfg, (-_reach(cfg) - 1.0, j.split_x))) + _posts(cfg)
        if sp is not None:
            body = _split_base(cfg, body)
        body = _bolt_holes(cfg, body)
        for z, y in joint_bolt_points(cfg):
            body = body - _x_hex(j.nut_pocket_af, (st["x_post"] - NUDGE, st["x_nut_face"]), z, y)
        if cfg.key is not None:
            body = body + _joint_key(cfg, 1, past=0.5) + _joint_key(cfg, -1, past=0.5)
    if cfg.home is not None and sp is None:
        h, (y0, y1) = cfg.home, cfg.plate.y
        for x, z in home_screw_points(cfg):
            body = body - _bore(h.screw_hole_dia / 2.0, y0 - NUDGE, y1 + NUDGE, x, z)
            body = body - bd.Pos(*_pt(x, z), y1 - h.nut.h) * hex_prism(h.nut.af + h.nut_clear, 0.0, h.nut.h + NUDGE)
    return single_solid(bd.Rot(-90.0, 0.0, 0.0) * _slit_cuts(cfg, _foot_holes(cfg, body), "base"))


def build_base_tower(cfg: BaseConfig = DEFAULT):
    """The tower (cfg.split; parts/base/base_tower): the base's body over the cut at the plate's top - the walls up to
    the cap, the sides out to the joint face, the inside with its chamfer under the cap (_walls), the cap with its
    boss, bore, groove and seat ring (_cap), the corners sloped (_corner_slopes) -, the 7 M4's holes (hole_dia) down
    through it and their heads' counterbores (head_bore, head_seat deep) in the cap's top face. Prints on its cut face,
    the cap up."""
    c, p, j, sp = cfg.cap, cfg.plate, cfg.joint, cfg.split
    big = _reach(cfg) + 1.0
    body = _corner_slopes(cfg, _cap(cfg, _walls(cfg)) & _side(cfg, (-big, j.split_x)))
    body = body & _block((-big, big), (-big, big), (p.y[1], c.top_y + 1.0))
    y_head = tower_bolt_y(cfg)["y_head"]
    for x, z, _deg in tower_bolt_points(cfg):
        body = body - _bore(sp.hole_dia / 2.0, p.y[1] - NUDGE, c.top_y + NUDGE, x, z)
        body = body - _bore(sp.head_bore / 2.0, y_head, c.top_y + NUDGE, x, z)
    return single_solid(bd.Rot(-90.0, 0.0, 0.0) * body)


def _band(p0: tuple, p1: tuple, half_w: float, past: float, y: tuple):
    """A box half_w either side of the line p0 -> p1 (part-frame (x, z) points), `past` beyond each end, from y[0] to
    y[1]."""
    (a0, b0), (a1, b1) = _pt(*p0), _pt(*p1)
    length = math.hypot(a1 - a0, b1 - b0) + 2.0 * past
    box = bd.Box(length, 2.0 * half_w, y[1] - y[0], align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Pos((a0 + a1) / 2.0, (b0 + b1) / 2.0, y[0]) * bd.Rot(0.0, 0.0, math.degrees(math.atan2(b1 - b0, a1 - a0))) * box


def _stadium(p0: tuple, p1: tuple, radius: float, y: tuple):
    """A slot of `radius` round the line p0 -> p1 (part-frame (x, z): its round ends' centres), from y[0] to y[1]."""
    return _band(p0, p1, radius, 0.0, y) + _bore(radius, *y, *p0) + _bore(radius, *y, *p1)


def _idler_seat(cfg: BaseConfig, body):
    """`body` (the mount) with the base_yaw idler's seat (YawIdlerParams), both across the belt between its slot's ends
    (lib/base/layout.py yaw_idler_slot()): the axle's slot (slot_w) through the plate, and under the plate two rails
    either side of the nut's slot - its flats + nut_fit across, its corners + nut_fit past each end, closed there by
    rail_wall - rail_h deep (the nut bears up on the plate's underside between them), inside the walls."""
    i, (y0, y1) = cfg.idler, cfg.plate.y
    ends = yaw_idler_slot(cfg)
    half_nut, reach = (i.nut.af + i.nut_fit) / 2.0, hex_circumdiameter(i.nut.af) / 2.0 + i.nut_fit
    y = (y0 - i.rail_h, y0 + NUDGE)
    rails = _band(*ends, half_nut + i.rail_wall, reach + i.rail_wall, y)
    if cfg.split is not None:
        rails = rails + _rail_to_frame(cfg, ends, half_nut + i.rail_wall, reach + i.rail_wall, y)
    rails = rails & _mount_d(cfg, partial(inner_r, cfg), (y0 - i.rail_h - 1.0, y0 + 1.0), cfg.joint.split_x)
    body = body + rails - _band(*ends, half_nut, reach, (y0 - i.rail_h - 1.0, y0))
    return body - _stadium(*ends, i.slot_w / 2.0, (y0 - i.rail_h - 1.0, y1 + 1.0))


def _rail_to_frame(cfg: BaseConfig, ends: tuple, half_w: float, past: float, y: tuple):
    """The gap between the joint-side rail (_band's face toward the joint, half_w off the line through `ends`, `past`
    beyond them) and the mount's frame (_joint_frame: MountParams.post_t in from the joint face) filled over the
    rail's length, from y[0] to y[1] - the two one solid."""
    (x0, z0), (x1, z1) = ends
    n = math.hypot(x1 - x0, z1 - z0)
    ux, uz = (x1 - x0) / n, (z1 - z0) / n
    nx, nz = (-uz, ux) if uz > 0.0 else (uz, -ux)   # across the line, toward the joint (-X)
    a = (x0 - past * ux + half_w * nx, z0 - past * uz + half_w * nz)
    b = (x1 + past * ux + half_w * nx, z1 + past * uz + half_w * nz)
    xf = cfg.joint.split_x + cfg.mount.post_t - NUDGE
    pts = [_pt(xf, a[1]), _pt(*a), _pt(*b), _pt(xf, b[1])]
    return bd.Pos(0.0, 0.0, y[0]) * bd.extrude(bd.Polygon(*pts, align=None), amount=y[1] - y[0], dir=(0.0, 0.0, 1.0))


def _mount_d(cfg: BaseConfig, r_of, y: tuple, x0: float):
    """The motor mount's D from y[0] to y[1]: the straight sides z = +/- r_of(y) from x0 out to the end round's centre
    (mount_end_x()) and the end round about it - a wedge and a cone, the radius r_of at each end -, cut at x0."""
    cx, r0, r1 = mount_end_x(cfg), r_of(y[0]), r_of(y[1])
    far = max(r0, r1) + 1.0
    return ((_wedge(r0, r1, (x0, cx), y) + _cone(r0, r1, y, cx, cfg.shell.sides))
            & _block((x0, cx + far), (-far, far), (y[0] - 1.0, y[1] + 1.0)))


def _mount_foot(cfg: BaseConfig):
    """The foot round the motor mount, solid: the flange (straight sides z = +/- foot.r from the joint face to the end's
    centre, its round about it) and the chamfer from its top up to the wall - the base's foot (_foot), mirrored."""
    s, f, x0, cx = cfg.shell, cfg.foot, cfg.joint.split_x, mount_end_x(cfg)
    (rf, yt), (rw, yw) = flare_points(cfg)
    foot = (_block((x0, cx), (-f.r, f.r), (s.y0, yt)) + _round(f.r, (s.y0, yt), cx, s.sides)
            + _wedge(rf, rw, (x0, cx), (yt, yw)) + _cone(rf, rw, (yt, yw), cx, s.sides))
    far = _corner(f.r, s.sides) + 1.0
    return foot & _block((x0, cx + far), (-far, far), (s.y0 - 1.0, yw + 1.0))


def build_motor_mount(cfg: BaseConfig = DEFAULT):
    """The motor mount (cfg.joint, cfg.mount): the base's D carried on from the joint face to a round end (_mount_d),
    hollow, `shell.wall` thick, open underneath and toward the base, on the foot (_mount_foot) and its screw holes; the
    plate across its top with the motor's seat (_motor_seat: under it only the pad, the screws hold the motor) and, with cfg.idler, the
    belt's tensioner's seat (_idler_seat); two posts at the joint face, post_t deep, from the window out to the walls,
    the M4 holes through them and the heads' counterbores in their inner faces (_head_bores), a pocket in each for the
    base's key (cfg.key); with cfg.split the frame between the posts round the window (_joint_frame), the tensioner's
    joint-side rail carried on into it (_idler_seat); the slits (cfg.slits)."""
    s, p, j, mt = cfg.shell, cfg.plate, cfg.joint, cfg.mount
    x0, r_out, r_in = j.split_x, partial(outer_r, cfg), partial(inner_r, cfg)
    body = _mount_d(cfg, r_out, (s.y0, p.y[1]), x0)
    if cfg.foot is not None:
        body = body + _mount_foot(cfg)
    body = body - _mount_d(cfg, r_in, (s.y0 - NUDGE, p.y[0]), x0 - 1.0)
    ri, w_in, x, y = inner_r(cfg, s.y0), mount_inner_half(cfg), (x0, x0 + mt.post_t), (s.y0, p.y[0] + NUDGE)
    posts = _block(x, (w_in, ri + NUDGE), y) + _block(x, (-ri - NUDGE, -w_in), y)
    body = body + (posts & _mount_d(cfg, r_out, (s.y0 - 1.0, p.y[1]), x0))
    if cfg.split is not None:
        body = body + _joint_frame(cfg, (x0, x0 + mt.post_t))
    if cfg.key is not None:
        k = cfg.key
        for sz in (1, -1):
            body = body - _joint_key(cfg, sz, grow=k.fit, extra=k.relief, past=1.0)
    body = _motor_seat(cfg, body)
    if cfg.idler is not None:
        body = _idler_seat(cfg, body)
    body = _foot_holes(cfg, _head_bores(cfg, _bolt_holes(cfg, body)), mount_foot_holes(cfg))
    return single_solid(bd.Rot(-90.0, 0.0, 0.0) * _slit_cuts(cfg, body, "mount"))


def build_yaw_idler_spacer(cfg: BaseConfig = DEFAULT):
    """The base_yaw idler's printed spacer (YawIdlerParams; parts/base/yaw_idler_spacer), axis on Z: its land
    (land_dia x land_h) on z=0, on the idler's bearing inner ring; its riser (riser_dia) on up to
    z = yaw_idler_spacer_h(), on the mount's plate; the axle's slot_w through both."""
    i, height = cfg.idler, yaw_idler_spacer_h(cfg)
    body = cylinder(i.land_dia / 2.0, i.land_h) + cylinder(i.riser_dia / 2.0, height - i.land_h, z0=i.land_h)
    return single_solid(body - through(i.slot_w / 2.0, height))


def build_yaw_home_bracket(cfg: BaseConfig = DEFAULT):
    """The base_yaw home sensor's printed bracket (YawHomeParams; parts/base/yaw_home_bracket) in its part frame
    (lib/base/layout.py home_bracket_frame(): this module's working frame, z = 0 on its underside): the plate on its
    outline, bracket_t thick, and the pad board_lift high on it under the board's footprint, the board on the pad; the two
    relief slots down from the board's underside (through it where they reach past its underside); the M3 and the M2
    holes through it, the M2 nuts' hex pockets in its underside. Prints on its underside."""
    h, t = cfg.home, cfg.home.bracket_t
    top = t + h.board_lift   # the board's underside
    body = bd.extrude(bd.Polygon(*[_pt(x, z) for x, z in home_outline(cfg)], align=None), amount=t, dir=(0.0, 0.0, 1.0))
    if h.board_lift > 0.0:
        x0, x1, z0, z1 = home_board_box(cfg)
        body = body + _block((x0, x1), (z0, z1), (t - NUDGE, top))
    for x0, x1, z0, z1, depth in home_reliefs(cfg):
        body = body - _block((x0, x1), (z0, z1), (max(top - depth, -NUDGE), top + NUDGE))
    for x, z in home_screw_points(cfg):
        body = body - through(h.screw_hole_dia / 2.0, t, _pt(x, z))
    for x, z in home_board_points(cfg):
        body = body - through(h.board_hole_dia / 2.0, top, _pt(x, z))
        if h.board_nut_sink > 0.0:
            body = body - bd.Pos(*_pt(x, z), -NUDGE) * hex_prism(h.board_nut_pocket_af, math.radians(90.0),
                                                                h.board_nut_sink + NUDGE)
    return single_solid(body)
