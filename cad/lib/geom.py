"""Small build123d helpers shared by the arm's builders - the drive, the links, the purchased parts (algebra mode)."""
from __future__ import annotations

import math

import build123d as bd

from lib import style
from lib.units import NUDGE  # not lib.params: that module imports lib.cycloidal.params (no import back up)


def align_min():
    """`align=` for a body standing on z0: footprint centred, extends +Z. A function, not a constant:
    an Align at module level would import the kernel with this module."""
    return (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)


def cylinder(radius: float, height: float, xy=(0.0, 0.0), z0: float = 0.0):
    """A cylinder standing on z0 (exact height - use for blind holes and bodies)."""
    return bd.Pos(xy[0], xy[1], z0) * bd.Cylinder(radius, height, align=align_min())


def through(radius: float, height: float, xy=(0.0, 0.0), z0: float = 0.0):
    """A through-hole cutter spanning z0..z0+height with NUDGE overshoot on both ends."""
    return cylinder(radius, height + 2 * NUDGE, xy, z0 - NUDGE)


def teardrop(radius: float, height: float, xy=(0.0, 0.0), z0: float = 0.0):
    """A hole cutter for a hole printed on its side: through() round `radius` about xy along Z, plus a 45 deg peak toward
    its +Y - the side that is up as the part prints - so nothing over the hole overhangs past 45 deg."""
    k = radius / math.sqrt(2.0)
    x, y = xy
    peak = bd.Polygon((x, y), (x + k, y + k), (x, y + radius * math.sqrt(2.0)), (x - k, y + k), align=None)
    return through(radius, height, xy, z0) + bd.Pos(0.0, 0.0, z0 - NUDGE) * bd.extrude(peak, amount=height + 2 * NUDGE)


def single_solid(shape: bd.Shape) -> bd.Solid:
    """The one Solid of an algebra-mode result (raises if a cutter leaked or the body split)."""
    solids = shape.solids()
    if len(solids) != 1:
        raise ValueError(f"expected exactly one solid, got {len(solids)}")
    return solids[0]


def faceted_end(apothem: float, centre=(0.0, 0.0), sides: int = style.SIDES):
    """The design language's faceted end (lib/style.py SIDES): a regular polygon about `centre` in the XY plane, a flat
    on each axis `apothem` off it - its corners apothem / cos(180 deg / sides) out."""
    return bd.Pos(centre[0], centre[1]) * bd.RegularPolygon(apothem, sides, major_radius=False, rotation=180.0 / sides)


def chamfer_outline(prism, axis: tuple, length: float = style.EDGE_CHAMFER) -> bd.Solid:
    """`prism` - one solid, its two end faces the extremes along `axis` - with the outline edges of both end faces
    chamfered `length` at 45 deg (lib/style.py EDGE_CHAMFER): the design language's edge, cut on a part's main body
    before its holes and pockets so that they stay sharp."""
    solid = single_solid(prism)
    faces = solid.faces().sort_by(bd.Axis((0.0, 0.0, 0.0), axis))
    return solid.chamfer(length, None, list(faces[0].outer_wire().edges()) + list(faces[-1].outer_wire().edges()))  # build123d types chamfer() Solid | Part  # ty: ignore[invalid-explicit-return]


def proud_prism(prism, out: tuple, chamfer: float, into: float = 0.5) -> bd.Solid:
    """A plate standing proud of a face, its outer outline chamfered at 45 deg: `prism` - one solid, straight along the
    unit vector `out` (the face's outward normal), from `into` behind the face's plane out to the plate's outer face -
    with the outline of its outermost face chamfered `chamfer`, then cut back to the face's plane. A real chamfer, so every
    face stays a plane (a tapered extrude makes B-spline sides, whose volume differs per machine: lib/AGENTS.md Kernel
    gotchas); the part behind the face is what lets a chamfer as tall as the plate still leave a side under it."""
    solid = single_solid(prism)
    o = bd.Vector(*out)
    top = max((f for f in solid.faces() if f.geom_type == bd.GeomType.PLANE and f.normal_at().dot(o) > 0.999),
              key=lambda f: f.center().dot(o))
    plated = single_solid(solid.chamfer(chamfer, None, list(top.outer_wire().edges())))
    bb = plated.bounding_box()
    size = 4.0 * bb.diagonal
    plane = min(bd.Vector(v).dot(o) for v in plated.vertices()) + into       # the face's plane, along `out`
    origin = bb.center() + o * (plane - bb.center().dot(o))                  # on it, under the plate's middle
    keep = bd.extrude(bd.Plane(origin=origin, z_dir=o) * bd.Rectangle(size, size), amount=size)
    cut = plated & keep
    if cut is None:
        raise ValueError("the plate lies wholly behind its face")
    return single_solid(cut)


def post_bridges(outline: bd.Face, centre, radius: float, gap: float) -> list:
    """The strips joining a round post to the outline of the room it stands in wherever the slit between them would be
    narrower than `gap` (a slit no nozzle prints): for each edge of the outline the post is nearer than `gap` without
    reaching it, a strip as wide as the post from its centre along the shortest line to that edge and 0.5 past it.
    `outline` is the room's face, `centre` the post's centre on its plane."""
    c = bd.Vector(*centre)
    n = outline.normal_at()
    post = bd.Face(bd.Wire([bd.Edge.make_circle(radius, bd.Plane(origin=c, z_dir=n))]))
    strips = []
    for edge in outline.outer_wire().edges():
        on_edge, on_post = edge.closest_points(post)
        d = (on_edge - on_post).length
        if 1e-6 < d < gap:
            u = (on_edge - c).normalized()
            length = (on_edge - c).length + 0.5
            strips.append(bd.Plane(origin=c + u * (length / 2.0), x_dir=u, z_dir=n) * bd.Rectangle(length, 2.0 * radius))
    return strips


def section_face(solid, origin, normal, depth: float) -> bd.Face:
    """`solid`'s section by the plane `depth` in from the plane (origin, outward unit `normal`), carried back out onto
    that plane - one face."""
    o, n = bd.Vector(*origin), bd.Vector(*normal)
    size = 4.0 * solid.bounding_box().diagonal
    cut = solid & (bd.Plane(origin=o - n * depth, z_dir=n) * bd.Rectangle(size, size))
    faces = cut.faces() if cut is not None else []
    if len(faces) != 1:
        raise ValueError(f"expected one face in the section, got {len(faces)}")
    return faces[0].moved(bd.Location(tuple(n * depth)))


def room_outline(solid, origin, normal, depths: tuple, wall: float) -> bd.Face:
    """The outline, on the plane (origin, normal), of the room inside a plate standing over it: `solid`'s sections at
    each of `depths` (the room's top and its floor - a side planar between them is nearest at one of the two), each
    inset `wall`, all in common - so the room keeps `wall` off every side at every depth, slanted sides too."""
    common = None
    for depth in depths:
        face = inset_face(section_face(solid, origin, normal, depth), wall)
        common = face if common is None else common & face
    faces = common.faces() if common is not None else []
    if len(faces) != 1:
        raise ValueError(f"expected one face for the room, got {len(faces)}")
    return faces[0]


def inset_face(face: bd.Face, amount: float) -> bd.Face:
    """`face` (planar) with its outline offset `amount` inward, its corners kept sharp (Kind.INTERSECTION)."""
    faces = bd.offset(face, amount=-amount, kind=bd.Kind.INTERSECTION).faces()
    if len(faces) != 1:
        raise ValueError(f"expected one face, got {len(faces)}")
    return faces[0]


def hull_faces(points, tol: float = 1e-6) -> list[list[tuple[float, float, float]]]:
    """The faces of the convex hull of a few 3D points (pure math, no kernel): each face the list of its corners, in
    order counter-clockwise seen from outside. Coplanar points merge into one face and a point inside a face or on an
    edge is no corner, so neighbouring faces share their edges exactly. O(n^4): for the dozen-odd corners of a faceted
    transition (lib/yaw_coupler/body.py), not for meshes."""
    pts = [tuple(float(c) for c in p) for p in points]

    def sub(a, b):
        return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

    def cross(a, b):
        return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

    def dot(a, b):
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

    planes: list[tuple[tuple[float, float, float], float]] = []
    n_pts = len(pts)
    for i in range(n_pts):
        for j in range(i + 1, n_pts):
            for k in range(j + 1, n_pts):
                n = cross(sub(pts[j], pts[i]), sub(pts[k], pts[i]))
                length = math.sqrt(dot(n, n))
                if length < tol:
                    continue
                n = (n[0] / length, n[1] / length, n[2] / length)
                d = dot(n, pts[i])
                side = [dot(n, p) - d for p in pts]
                if max(side) > tol:
                    if min(side) < -tol:
                        continue                         # points on both sides: no face
                    n, d = (-n[0], -n[1], -n[2]), -d     # every point behind -n: the outward normal is -n
                if not any(dot(n, m) > 1.0 - tol and abs(d - e) < tol for m, e in planes):
                    planes.append((n, d))
    faces = []
    for n, d in planes:
        on = [p for p in pts if abs(dot(n, p) - d) < tol]
        # the face's 2D convex hull (monotone chain, collinear points dropped) in a frame (u, v) with u x v = n
        u = sub(on[1], on[0]) if dot(sub(on[1], on[0]), sub(on[1], on[0])) > tol else sub(on[2], on[0])
        u_len = math.sqrt(dot(u, u))
        u = (u[0] / u_len, u[1] / u_len, u[2] / u_len)
        v = cross(n, u)
        flat = sorted({(round(dot(p, u), 9), round(dot(p, v), 9)): p for p in on}.items())

        def turn(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

        lower, upper = [], []
        for chain, items in ((lower, flat), (upper, flat[::-1])):
            for uv, p in items:
                while len(chain) >= 2 and turn(chain[-2][0], chain[-1][0], uv) <= tol:
                    chain.pop()
                chain.append((uv, p))
        ring = [p for _, p in lower[:-1] + upper[:-1]]
        if len(ring) >= 3:
            faces.append(ring)
    return faces


def hull_solid(points) -> bd.Solid:
    """The convex hull of a few 3D points as a solid of planar faces (hull_faces)."""
    faces = [bd.Face(bd.Wire.make_polygon(ring, close=True)) for ring in hull_faces(points)]
    solid = bd.Solid(bd.Shell(faces))
    if not solid.is_valid:
        raise ValueError("the hull's faces did not close into a valid solid")
    return solid


def hex_circumdiameter(across_flats: float) -> float:
    """Across-corners diameter of a hexagon from its across-flats size."""
    return across_flats / math.cos(math.radians(30))


def hex_prism(across_flats: float, angle_rad: float, height: float):
    """A hexagonal prism standing on z=0, first vertex on +X rotated by ``angle_rad`` (the
    CadQuery ``polygon(6, d)`` + ``transformed(rotate=...)`` convention)."""
    r = hex_circumdiameter(across_flats) / 2.0
    return bd.extrude(bd.RegularPolygon(r, 6, rotation=math.degrees(angle_rad)), amount=height, dir=(0, 0, 1))


# --- the belt drives' frames and rotors (lib/forearm/roll.py, lib/wrist/roll.py): a drive's axis is its frame's Z ---

def box(x, y, z):
    """A plain box over the x / y / z ranges ((x0, x1), ...)."""
    return bd.Pos(x[0], y[0], z[0]) * bd.Box(x[1] - x[0], y[1] - y[0], z[1] - z[0], align=(bd.Align.MIN, bd.Align.MIN, bd.Align.MIN))


def slot_y(x: float, y: float, width: float, length: float, z0: float, depth: float):
    """A slot `length` long along Y, `width` wide, through a plate from z0 (a motor plate's tension slots, its pilot
    slot)."""
    return bd.Pos(x, y, z0 - NUDGE) * bd.Rot(0.0, 0.0, 90.0) * bd.extrude(bd.SlotCenterToCenter(length, width), amount=depth + 2 * NUDGE)


def nut_slot(r_in: float, r_out: float, af: float, z0: float, z1: float, at_rad: float):
    """A nut's pocket: a radial slot from r_in to r_out, af wide (a flat either side of the nut), z0 .. z1, along at_rad."""
    slot = bd.Pos((r_in + r_out) / 2.0, 0.0, z0) * bd.Box(r_out - r_in, af, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return bd.Rot(0.0, 0.0, math.degrees(at_rad)) * slot


def flat_toward_axis(x: float, y: float) -> float:
    """hex_prism's angle for a hex centred at (x, y) with a flat toward the Z axis (and one away from it): a corner 30
    deg off its radius."""
    return math.atan2(y, x) + math.pi / 6.0


def nut_pocket(x: float, y: float, af: float, z0: float, z1: float):
    """A nut's closed hex pocket on a screw parallel to Z at (x, y): af across flats, z0 .. z1, a flat toward the axis
    (flat_toward_axis: the most wall it leaves to a bore on the axis)."""
    return bd.Pos(x, y, z0) * hex_prism(af, flat_toward_axis(x, y), z1 - z0)
