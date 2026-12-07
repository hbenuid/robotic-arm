"""The arm's shape, read from the CAD's robot description (cad/robot/arm.urdf), and its forward kinematics.

The first piece of the kinematics layer (docs/architecture.md): `load()` reads the URDF's links, joints and meshes,
and `forward()` places every link for a set of joint values. The dashboard's Twin draws the arm from it.
`load_markers()` reads the motion-capture balls glued on the arm (cad/robot/markers.json, beside the URDF): each on a
link, in that link's frame, so `forward()` places them too.

The URDF is a file of this repo (`URDF`, found from this file's place in the checkout), so a copy of the package
installed without the repo has no model: `load()` raises FileNotFoundError. Standard library only, like config.py.

Units: the URDF's metres and radians inside a `Model`. The values given to `forward()` are degrees for a revolute
joint, as everywhere in this package, and millimetres for a prismatic one (the jaws). A joint's angle here is the
URDF's. The arm's own angles (the dashboard's, the saved limits') map to it through each joint's saved
urdf_offset_deg and urdf_direction (settings.JointSettings.to_urdf): the arm's 0 and its + were set on the arm.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

URDF = Path(__file__).resolve().parents[4] / "cad" / "robot" / "arm.urdf"
MARKERS = URDF.parent / "markers.json"
KINDS = ("revolute", "continuous", "prismatic", "fixed")

type Vec = tuple[float, float, float]
type Matrix = tuple[tuple[float, ...], ...]   # 4 x 4, row-major: a homogeneous transform


@dataclass(frozen=True)
class Visual:
    """A link's mesh: `mesh` as the URDF names it (relative to its folder), placed at xyz / rpy in the link's frame."""

    mesh: str
    scale: Vec
    xyz: Vec
    rpy: Vec


@dataclass(frozen=True)
class ModelJoint:
    """One URDF joint. `lower` / `upper` in radians (metres for a prismatic joint), None where the URDF sets none.
    `mimic`: (leader, multiplier, offset): this joint's value is multiplier * the leader's + offset."""

    name: str
    kind: str
    parent: str
    child: str
    xyz: Vec
    rpy: Vec
    axis: Vec
    lower: float | None
    upper: float | None
    mimic: tuple[str, float, float] | None


@dataclass(frozen=True)
class Model:
    """The arm as the URDF describes it: `root` the link nothing moves, `links` each link's meshes, `joints` in the
    file's order (base to tip)."""

    path: Path
    root: str
    links: Mapping[str, tuple[Visual, ...]]
    joints: tuple[ModelJoint, ...]

    def joint(self, name: str) -> ModelJoint:
        for j in self.joints:
            if j.name == name:
                return j
        raise KeyError(f"no joint named {name!r} in {self.path.name}")

    def driven(self) -> tuple[ModelJoint, ...]:
        """The joints a caller sets: every moving joint that follows no other."""
        return tuple(j for j in self.joints if j.kind != "fixed" and j.mimic is None)

    def meshes(self) -> dict[str, Path]:
        """Every visual mesh by its file name (`meshes/base_link.stl` -> `base_link.stl`), with its path."""
        return {Path(v.mesh).name: self.path.parent / v.mesh for visuals in self.links.values() for v in visuals}

    def to_json(self) -> dict[str, Any]:
        """The model for a page: metres and radians, each mesh by its file name."""
        return {
            "root": self.root,
            "links": [{"name": name, "visuals": [{"mesh": Path(v.mesh).name, "scale": v.scale, "xyz": v.xyz,
                                                  "rpy": v.rpy} for v in visuals]}
                      for name, visuals in self.links.items()],
            "joints": [{"name": j.name, "type": j.kind, "parent": j.parent, "child": j.child, "xyz": j.xyz,
                        "rpy": j.rpy, "axis": j.axis, "lower": j.lower, "upper": j.upper,
                        "mimic": None if j.mimic is None else {"joint": j.mimic[0], "multiplier": j.mimic[1],
                                                                "offset": j.mimic[2]}}
                       for j in self.joints],
        }


@dataclass(frozen=True)
class Marker:
    """A motion-capture ball glued on the arm: `name`, the `link` it is glued to, `point` where on that link's surface
    and `normal` the way the surface faces there (unit), both in the link's frame, the ball's `diameter` and the `glue`
    between ball and surface. Metres."""

    name: str
    link: str
    point: Vec
    normal: Vec
    diameter: float
    glue: float

    def centre(self) -> Vec:
        """The ball's centre in its link's frame: the glue and half the diameter out along the normal."""
        out = self.glue + self.diameter / 2.0
        return (self.point[0] + out * self.normal[0], self.point[1] + out * self.normal[1],
                self.point[2] + out * self.normal[2])


def load_markers(path: Path = MARKERS) -> tuple[Marker, ...]:
    """Read the motion-capture balls (cad/robot/markers.json: millimetres; each ball's `name`, `link`, `diameter_mm`,
    `point_mm` and `normal` in that link's frame, and the file's `glue_mm`). Raises FileNotFoundError when the file is
    not there, ValueError for one this reader does not take (a field missing or wrong, a name twice)."""
    if not path.is_file():
        raise FileNotFoundError(f"{path} not found: the balls are read from the repo's cad/robot/")
    try:
        data = json.loads(path.read_text())
        glue = float(data["glue_mm"]) / 1000.0
        markers = []
        for m in data["markers"]:
            nx, ny, nz = (float(v) for v in m["normal"])
            n = math.sqrt(nx * nx + ny * ny + nz * nz)
            px, py, pz = (float(v) / 1000.0 for v in m["point_mm"])
            diameter = float(m["diameter_mm"]) / 1000.0
            if n == 0.0 or diameter <= 0.0 or glue < 0.0:
                raise ValueError(f"ball {m['name']}: a zero normal, or a size or glue below zero")
            markers.append(Marker(str(m["name"]), str(m["link"]), (px, py, pz), (nx / n, ny / n, nz / n), diameter,
                                  glue))
    except (KeyError, TypeError) as e:
        raise ValueError(f"{path.name}: not a ball list this reader takes ({e!r})") from e
    names = [m.name for m in markers]
    if len(set(names)) != len(names):
        raise ValueError(f"{path.name}: a ball name twice ({sorted(names)})")
    return tuple(markers)


def load(path: Path = URDF) -> Model:
    """Read a URDF's links, joints and visual meshes. Raises FileNotFoundError when the file is not there, ValueError
    for a URDF this reader does not take (a joint type it does not know, not one tree)."""
    if not path.is_file():
        raise FileNotFoundError(f"{path} not found: the arm's model is read from the repo's cad/robot/")
    root = ET.parse(path).getroot()
    links: dict[str, tuple[Visual, ...]] = {}
    for link in root.findall("link"):   # the robot's own: a <transmission> has <joint>s of its own
        visuals = []
        for v in link.findall("visual"):
            mesh = v.find("geometry/mesh")
            if mesh is None:
                continue   # a box, cylinder or sphere: none in this arm's URDF
            xyz, rpy = _origin(v)
            visuals.append(Visual(mesh.attrib["filename"], _vec(mesh.get("scale"), 1.0), xyz, rpy))
        links[link.attrib["name"]] = tuple(visuals)
    joints = []
    for j in root.findall("joint"):
        kind = j.attrib["type"]
        if kind not in KINDS:
            raise ValueError(f"joint {j.attrib['name']}: type {kind!r} is not one of {KINDS}")
        xyz, rpy = _origin(j)
        axis = j.find("axis")
        limit = j.find("limit") if kind in ("revolute", "prismatic") else None
        mimic = j.find("mimic")
        joints.append(ModelJoint(
            name=j.attrib["name"], kind=kind, parent=_link(j, "parent"), child=_link(j, "child"), xyz=xyz, rpy=rpy,
            axis=(1.0, 0.0, 0.0) if axis is None else _vec(axis.get("xyz"), 0.0),   # the URDF's default axis
            lower=None if limit is None or "lower" not in limit.attrib else float(limit.attrib["lower"]),
            upper=None if limit is None or "upper" not in limit.attrib else float(limit.attrib["upper"]),
            mimic=None if mimic is None else (mimic.attrib["joint"], float(mimic.get("multiplier", "1")),
                                              float(mimic.get("offset", "0"))),
        ))
    children = {j.child for j in joints}
    roots = [name for name in links if name not in children]
    if len(roots) != 1 or any(j.parent not in links or j.child not in links for j in joints):
        raise ValueError(f"{path.name}: not one tree of links (roots {roots})")
    return Model(path, roots[0], links, tuple(joints))


def forward(model: Model, values: Mapping[str, float]) -> dict[str, Matrix]:
    """Every link's frame in the root link's frame, for the joint values in `values`: degrees for a revolute joint,
    millimetres for a prismatic one, by joint name. A driven joint not in `values` is at 0; a mimic joint follows its
    leader. Nothing is clamped to the limits: a value past one is drawn where it is."""
    unknown = set(values) - {j.name for j in model.joints}
    if unknown:
        raise KeyError(f"no joint named {', '.join(sorted(unknown))} in {model.path.name}")

    def value(j: ModelJoint) -> float:   # in the URDF's units
        if j.mimic is not None:
            leader, multiplier, offset = j.mimic
            return multiplier * value(model.joint(leader)) + offset
        v = values.get(j.name, 0.0)
        return v / 1000.0 if j.kind == "prismatic" else math.radians(v)

    frames: dict[str, Matrix] = {model.root: _IDENTITY}
    pending = [model.root]
    while pending:
        parent = pending.pop()
        for j in model.joints:
            if j.parent != parent:
                continue
            frame = _mul(frames[parent], _place(j.xyz, j.rpy))
            if j.kind in ("revolute", "continuous"):
                frame = _mul(frame, _rotation(j.axis, value(j)))
            elif j.kind == "prismatic":
                q = value(j)
                frame = _mul(frame, _translation((j.axis[0] * q, j.axis[1] * q, j.axis[2] * q)))
            frames[j.child] = frame
            pending.append(j.child)
    return frames


def position(model: Model, values: Mapping[str, float], link: str = "tool0") -> Vec:
    """Where `link`'s frame origin is in the root's frame, metres (the URDF's tool frame by default)."""
    m = forward(model, values)[link]
    return m[0][3], m[1][3], m[2][3]


# --- 4 x 4 transforms ---------------------------------------------------------------------------------------------

_IDENTITY: Matrix = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _mul(a: Matrix, b: Matrix) -> Matrix:
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def _translation(v: Vec) -> Matrix:
    return ((1.0, 0.0, 0.0, v[0]), (0.0, 1.0, 0.0, v[1]), (0.0, 0.0, 1.0, v[2]), (0.0, 0.0, 0.0, 1.0))


def _place(xyz: Vec, rpy: Vec) -> Matrix:
    """A URDF origin: the translation, then roll about X, pitch about Y, yaw about Z, all about the parent's fixed
    axes - R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
    cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
    cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]),
        (-sp, cp * sr, cp * cr, xyz[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def _rotation(axis: Vec, angle: float) -> Matrix:
    """A turn of `angle` radians about the unit vector `axis` (Rodrigues' formula)."""
    n = math.sqrt(sum(a * a for a in axis))
    x, y, z = (a / n for a in axis)
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )


# --- reading the XML ----------------------------------------------------------------------------------------------

def _vec(text: str | None, default: float) -> Vec:
    if text is None:
        return default, default, default
    x, y, z = (float(p) for p in text.split())
    return x, y, z


def _origin(element: ET.Element) -> tuple[Vec, Vec]:
    origin = element.find("origin")
    if origin is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    return _vec(origin.get("xyz"), 0.0), _vec(origin.get("rpy"), 0.0)


def _link(joint: ET.Element, tag: str) -> str:
    element = joint.find(tag)
    if element is None:
        raise ValueError(f"joint {joint.attrib['name']} has no <{tag}>")
    return element.attrib["link"]
