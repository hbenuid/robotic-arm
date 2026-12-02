"""Turn MKS's "57D (57-76mm) Finished Motor" export (one SolidWorks assembly: the 76 mm NEMA 23 with a rear plate,
the SERVO57D board with every component modelled, the board's cover) into the vendor file of one purchased part:

    vendor/mks_servo57d_76mm.step   (parts/joints/mks_servo57d_76mm) the motor, its rear plate, the cover, and of the
                                    board only the PCB and what shows through the cover: the parts you see or plug
                                    into (INTERFACE) - the board's other components are sealed under the cover, so the
                                    trimmed model looks the same from outside

Re-framed like the kit motors (parts/joints/nema17_40mm): the mounting face z=0, the body and the board -Z, the pilot
and the shaft +Z, the D-flat +Y, the shaft's axis on Z. The motor keeps its own NEMA 23 interface (Ø38 pilot, Ø8
D-shaft, the Ø5 holes' square: lib/motors.py MKS_SERVO57D_*, checked here) - the kit motors' NEMA 17 drive interface
cannot go on it. The export's body square sits MKS_SERVO57D_BODY_OFFSET off the shaft's axis (its pilot and shaft
share the axis, its bolt holes are centred on the square).

    ./cadtool python tools/reference/trim_mks_servo57d.py --src "<the export>/3D Model of 57D (57-76mm) Finished Motor.STEP"
            [--out vendor/mks_servo57d_76mm.step]
    ./cadtool python tools/reference/import_solidworks.py --only mks_servo57d_76mm   # its reference copy + manifest entry
    ./cadtool gen parts/joints/mks_servo57d_76mm.py --force                        # a NEW vendor file is not yet a tracked input

The motor, the cover and the board are the export's three top-level nodes, told apart by geometry (the motor the
most volume, the cover the one single-solid node besides it); the board's components by their reference designators
(the export's product names: J1, OLED1, ...). The file is written without pcurves (export_step write_pcurves=False):
they were most of its bytes, and OCCT rebuilds them on reading. build123d's STEP writer stamps the time into the
header, so every run writes new bytes: the file is written ONCE and committed as an input (vendor/AGENTS.md). The
raw export is not in the repo (lib.reference.MKS57_EXPORT_NAME names it, with where it is published and its sha256).
"""
from __future__ import annotations

import argparse
import math
import pathlib

from build123d import Compound, GeomType, Location, export_step, import_step
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

from lib import reference as R
from lib.motors import (
    MKS_SERVO57D_BODY_LEN,
    MKS_SERVO57D_BODY_OFFSET,
    MKS_SERVO57D_BOLT_DIA,
    MKS_SERVO57D_BOLT_SP,
    MKS_SERVO57D_PILOT_DIA,
    MKS_SERVO57D_PILOT_H,
    MKS_SERVO57D_SHAFT_DIA,
    MKS_SERVO57D_SHAFT_FLAT,
    MKS_SERVO57D_SHAFT_FLAT_LEN,
    MKS_SERVO57D_SHAFT_LEN,
    MKS_SERVO57D_STACK,
    MKS_SERVO57D_W,
)

NAME = "mks_servo57d_76mm"
# The board components kept, by reference designator: what shows through the cover's openings.
INTERFACE = {
    "Board": "the PCB",
    "J1": "screw-terminal block (+X side of the part frame)",
    "J7": "screw-terminal block (-X side)",
    "J2": "4-pin header (-Y side)",
    "Next1": "button",
    "Enter1": "button",
    "Menu1": "button",
    "SW1": "DIP switch",
    "OLED1": "display",
}
TOL = 0.01   # mm: a measured feature against its lib/motors.py value


def bbox(shape):
    bb = shape.bounding_box()
    return (bb.min.X, bb.min.Y, bb.min.Z), (bb.size.X, bb.size.Y, bb.size.Z)


def fmt(v):
    return "(" + ", ".join(f"{x:.3f}" for x in v) + ")"


def cylinders(shape):
    """(radius, axis point, axis direction) of every cylindrical face of `shape`."""
    out = []
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() == GeomAbs_Cylinder:
            c = ad.Cylinder()
            p, d = c.Axis().Location(), c.Axis().Direction()
            out.append((c.Radius(), (p.X(), p.Y(), p.Z()), (d.X(), d.Y(), d.Z())))
    return out


def planar(shape, normal, min_area=0.0):
    """Planar faces of `shape` whose normal is `normal` (within 1e-6), largest first."""
    out = [f for f in shape.faces().filter_by(GeomType.PLANE)
           if all(abs(a - b) < 1e-6 for a, b in zip(tuple(f.normal_at()), normal, strict=True)) and f.area >= min_area]
    return sorted(out, key=lambda f: f.area, reverse=True)


def split_export(src: pathlib.Path):
    """The export -> (motor node, cover node, {designator: board component})."""
    print(f"importing {src.name} ({src.stat().st_size / 1e6:.1f} MB, sha256 {R.sha256(src)[:12]}) ...")
    node = import_step(str(src))
    while len(node.children) == 1:
        node = node.children[0]
    if len(node.children) != 3:
        raise SystemExit(f"expected the export's 3 top-level nodes (motor, cover, board), found {len(node.children)}")
    by_volume = sorted(node.children, key=lambda c: -R.solid_volume(c))
    motor = by_volume[0]
    covers = [c for c in by_volume[1:] if len(c.solids()) == 1]
    if len(motor.solids()) != 2 or len(covers) != 1:
        raise SystemExit(f"expected a 2-solid motor and one single-solid cover, found {len(motor.solids())} / {len(covers)}")
    cover = covers[0]
    board = next(c for c in by_volume if c is not motor and c is not cover)
    found = {}
    for c in board.children:
        if c.label in INTERFACE:
            if c.label in found:
                raise SystemExit(f"board component {c.label} found twice")
            found[c.label] = c
    if missing := sorted(set(INTERFACE) - set(found)):
        raise SystemExit(f"board components not found: {missing}")
    print(f"  motor {len(motor.solids())} solids {R.solid_volume(motor):.1f} mm^3, cover {R.solid_volume(cover):.1f} mm^3, "
          f"board {len(board.children)} components ({len(board.solids())} solids): keeping {len(found)}")
    return motor, cover, found


def to_part_frame(motor) -> Location:
    """Export frame -> part frame, from the motor's Ø8 shaft (the axis, pointing -Z in the export) and its mounting face
    (the body's largest -Z face): turned half a turn about X, so the shaft goes +Z and the export's -Y flat +Y."""
    body = max(motor.solids(), key=lambda s: s.volume)
    axes = {(round(p[0], 6), round(p[1], 6)) for r, p, d in cylinders(body)
            if abs(r - MKS_SERVO57D_SHAFT_DIA / 2.0) < TOL and abs(abs(d[2]) - 1.0) < 1e-6}
    if len(axes) != 1:
        raise SystemExit(f"expected one Ø{MKS_SERVO57D_SHAFT_DIA:g} shaft axis along Z, found {sorted(axes)}")
    (ax, ay), = axes
    face_z = planar(body, (0, 0, -1))[0].center().Z
    lo, size = bbox(body)
    if not lo[2] < face_z < lo[2] + size[2]:
        raise SystemExit(f"the mounting face z = {face_z:.3f} is not inside the body's z span - the shaft is not -Z")
    print(f"  export frame: shaft axis ({ax:.4f}, {ay:.4f}), mounting face z = {face_z:.4f}")
    return Location((0.0, 0.0, 0.0), (180.0, 0.0, 0.0)) * Location((-ax, -ay, -face_z))


def check_interface(shape):
    """The part frame's features against lib/motors.py: bbox, shaft, D-flat, pilot, bolt holes, body length."""
    w, (dx, dy) = MKS_SERVO57D_W, MKS_SERVO57D_BODY_OFFSET
    lo, size = bbox(shape)
    want_lo = (dx - w / 2.0, dy - w / 2.0, -(MKS_SERVO57D_BODY_LEN + MKS_SERVO57D_STACK))
    want_size = (w, w, MKS_SERVO57D_BODY_LEN + MKS_SERVO57D_STACK + MKS_SERVO57D_SHAFT_LEN)
    print(f"  part frame: bbox min {fmt(lo)} size {fmt(size)}")
    if any(abs(a - b) > TOL for a, b in zip(lo + size, want_lo + want_size, strict=True)):
        raise SystemExit(f"bbox min {fmt(lo)} size {fmt(size)}, expected {fmt(want_lo)} {fmt(want_size)} (lib/motors.py)")
    cyl = cylinders(shape)

    def on(r, x, y, axial=True):
        return [c for c in cyl if abs(c[0] - r) < TOL and abs(c[1][0] - x) < TOL and abs(c[1][1] - y) < TOL
                and (abs(abs(c[2][2]) - 1.0) < 1e-6) == axial]

    if not on(MKS_SERVO57D_SHAFT_DIA / 2.0, 0.0, 0.0) or not on(MKS_SERVO57D_PILOT_DIA / 2.0, 0.0, 0.0):
        raise SystemExit(f"no Ø{MKS_SERVO57D_SHAFT_DIA:g} shaft / Ø{MKS_SERVO57D_PILOT_DIA:g} pilot on the axis")
    holes = [(sx, sy) for sx in (-1, 1) for sy in (-1, 1)
             if on(MKS_SERVO57D_BOLT_DIA / 2.0, dx + sx * MKS_SERVO57D_BOLT_SP / 2.0, dy + sy * MKS_SERVO57D_BOLT_SP / 2.0)]
    if len(holes) != 4:
        raise SystemExit(f"found {len(holes)} of the 4 Ø{MKS_SERVO57D_BOLT_DIA:g} holes on the {MKS_SERVO57D_BOLT_SP:g} square")
    pilot_face = [f for f in planar(shape, (0, 0, 1)) if abs(f.center().Z - MKS_SERVO57D_PILOT_H) < TOL]
    if sum(f.area for f in pilot_face) < math.pi * ((MKS_SERVO57D_PILOT_DIA / 2.0) ** 2 - (MKS_SERVO57D_SHAFT_DIA / 2.0) ** 2) - 50.0:
        raise SystemExit(f"no pilot face at z = {MKS_SERVO57D_PILOT_H:g}")
    if sum(f.area for f in planar(shape, (0, 0, 1)) if abs(f.center().Z) < TOL) < 1000.0:
        raise SystemExit("no mounting face at z = 0")
    if sum(f.area for f in planar(shape, (0, 0, -1)) if abs(f.center().Z + MKS_SERVO57D_BODY_LEN) < TOL) < 1000.0:
        raise SystemExit(f"no rear face at z = {-MKS_SERVO57D_BODY_LEN:g}")
    flats = [f for f in shape.faces().filter_by(GeomType.PLANE)
             if abs(f.normal_at().Z) < 1e-6 and math.hypot(f.center().X, f.center().Y) < MKS_SERVO57D_SHAFT_DIA / 2.0
             and f.center().Z > MKS_SERVO57D_PILOT_H]
    if len(flats) != 1 or flats[0].normal_at().Y < 1.0 - 1e-6:
        raise SystemExit(f"expected one D-flat facing +Y, found {len(flats)}")
    zs = [v.Z for v in flats[0].vertices()]
    across = MKS_SERVO57D_SHAFT_DIA / 2.0 + flats[0].center().Y
    print(f"  D-flat: {across:.4f} across, z {min(zs):.3f}..{max(zs):.3f}")
    if abs(across - MKS_SERVO57D_SHAFT_FLAT) > TOL or abs(max(zs) - min(zs) - MKS_SERVO57D_SHAFT_FLAT_LEN) > TOL:
        raise SystemExit(f"D-flat {across:.3f} across, {max(zs) - min(zs):.3f} long, expected "
                         f"{MKS_SERVO57D_SHAFT_FLAT:g} / {MKS_SERVO57D_SHAFT_FLAT_LEN:g} (lib/motors.py)")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", type=pathlib.Path, required=True, help="the export (lib.reference.MKS57_EXPORT_NAME)")
    ap.add_argument("--out", type=pathlib.Path, default=R.VENDOR_DIR / f"{NAME}.step")
    args = ap.parse_args(argv)
    src = args.src.expanduser()
    if not src.is_file():
        raise SystemExit(f"export not found: {src}")
    motor, cover, found = split_export(src)
    loc = to_part_frame(motor)
    kept = [motor, cover] + [found[d] for d in INTERFACE]
    shape = Compound([s.moved(loc) for node in kept for s in node.solids()])
    shape.label = NAME
    check_interface(shape)
    export_step(shape, str(args.out), write_pcurves=False)
    print(f"wrote {args.out} ({args.out.stat().st_size / 1e6:.2f} MB, {len(shape.solids())} solids, "
          f"{R.solid_volume(shape):.1f} mm^3)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
