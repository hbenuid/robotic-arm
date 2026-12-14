"""Export robot/collision/<link>_<n>.stl - each physical link's collision pieces: CoACD's convex decomposition of its
committed mesh (robot/meshes/<link>.stl), coarse (THRESHOLD: the user's choice over finer pieces and one hull per link,
software/ros/plan.md step 3).

    ./cadtool python tools/robot/export_collision_pieces.py [--links shoulder_link ...]
    ./cadtool python tools/robot/export_collision_pieces.py --urdf | --sdf [--links ...]   (print, write nothing)

The pieces are convex, in MILLIMETRES in the link's own frame like the meshes, and together contain the link's whole
surface - each is the hull of a patch of it (tests/test_robot.py checks both). Writing a link removes its old pieces
first. --urdf / --sdf print each link's <collision> elements to copy into robot/arm.urdf / arm.sdf: the checked-in XML
stays canonical, never generated (tests/test_robot.py checks it names exactly the files there). Written once, on one
machine, after a link's mesh changed (Recipe C step 8); CoACD's SEED keeps a run repeatable there.
"""

from __future__ import annotations

import argparse
import pathlib

import numpy as np

from robot import frames as F

ROBOT_DIR = pathlib.Path(__file__).resolve().parents[2] / "robot"
MESH_DIR = ROBOT_DIR / "meshes"
PIECE_DIR = ROBOT_DIR / "collision"
THRESHOLD = 0.1   # CoACD's concavity limit: 0.05 gave three times the pieces for about the same fit
SEED = 0


def read_stl(path: pathlib.Path) -> tuple[np.ndarray, np.ndarray]:
    """A binary STL as (vertices (n, 3), triangles (m, 3) of vertex indices), equal corners welded into one vertex."""
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little")
    records = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                            count=count, offset=84)
    corners = records["v"].reshape(-1, 3).astype(np.float64)
    vertices, index = np.unique(corners, axis=0, return_inverse=True)
    return vertices, index.reshape(-1, 3)


def write_stl(path: pathlib.Path, vertices: np.ndarray, triangles: np.ndarray) -> None:
    """A binary STL of the triangles, each with its face normal."""
    corners = vertices[triangles]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, lengths, out=np.zeros_like(normals), where=lengths > 0)
    records = np.zeros(len(triangles), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    records["n"], records["v"] = normals, corners
    header = b"robot collision piece (tools/robot/export_collision_pieces.py)".ljust(80, b" ")
    path.write_bytes(header + len(triangles).to_bytes(4, "little") + records.tobytes())


def pieces_of(link: str) -> list[tuple[np.ndarray, np.ndarray]]:
    """CoACD's convex pieces of the link's committed mesh, as (vertices, triangles) each."""
    import coacd  # only this tool needs it

    coacd.set_log_level("error")
    vertices, triangles = read_stl(MESH_DIR / f"{link}.stl")
    return [(np.asarray(v, dtype=np.float64), np.asarray(t, dtype=np.int64))
            for v, t in coacd.run_coacd(coacd.Mesh(vertices, triangles), threshold=THRESHOLD, seed=SEED)]


def piece_files(link: str) -> list[pathlib.Path]:
    """The link's committed pieces in their order: <link>_0.stl, <link>_1.stl, ..."""
    return sorted(PIECE_DIR.glob(f"{link}_*.stl"), key=lambda p: int(p.stem.rsplit("_", 1)[1]))


def urdf_collisions(link: str) -> str:
    return "\n".join(
        f'    <collision>\n      <origin xyz="0 0 0" rpy="0 0 0" />\n      <geometry>\n'
        f'        <mesh filename="collision/{p.name}" scale="0.001 0.001 0.001" />\n      </geometry>\n    </collision>'
        for p in piece_files(link))


def sdf_collisions(link: str) -> str:
    return "\n".join(
        f'      <collision name="{p.stem}">\n        <geometry>\n          <mesh>\n'
        f'            <uri>collision/{p.name}</uri>\n            <scale>0.001 0.001 0.001</scale>\n'
        f'          </mesh>\n        </geometry>\n      </collision>'
        for p in piece_files(link))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--links", nargs="*", default=None)
    ap.add_argument("--urdf", action="store_true", help="print each link's <collision> elements for robot/arm.urdf")
    ap.add_argument("--sdf", action="store_true", help="print each link's <collision> elements for robot/arm.sdf")
    args = ap.parse_args(argv)
    links = args.links or [link for link in F.LINK_ORDER if F.LINKS.get(link)]
    if args.urdf or args.sdf:
        for link in links:
            print(f"<!-- {link} -->\n{urdf_collisions(link) if args.urdf else sdf_collisions(link)}")
        return 0
    PIECE_DIR.mkdir(exist_ok=True)
    for link in links:
        found = pieces_of(link)
        for old in piece_files(link):
            old.unlink()
        for i, (vertices, triangles) in enumerate(found):
            write_stl(PIECE_DIR / f"{link}_{i}.stl", vertices, triangles)
        size = sum(p.stat().st_size for p in piece_files(link))
        print(f"{link:16s} {len(found):3d} pieces {sum(len(t) for _, t in found):6d} tris {size / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
