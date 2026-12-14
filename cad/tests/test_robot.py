"""The robot description (robot/frames.py, robot/links/*, robot/meshes/*, robot/collision/*,
robot/arm.{urdf,srdf,sdf,xml}) stays consistent with the CAD and with itself."""
import functools
import importlib
import importlib.util
import math
import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

import parts
from assemblies._occurrences import placement_at
from lib import params as PARAMS
from lib import placements as P
from lib import reference as R
from lib.forearm import ELBOW_INSET
from robot import frames as F
from tests import built
from tests.source_checks import runs_its_model
from tests.totals import solids_and_volume
from tools.robot import derive as RF

CAD_DIR = pathlib.Path(__file__).resolve().parent.parent
ROBOT_DIR = CAD_DIR / "robot"
URDF, SRDF, SDF = ROBOT_DIR / "arm.urdf", ROBOT_DIR / "arm.srdf", ROBOT_DIR / "arm.sdf"
MJCF = ROBOT_DIR / "arm.xml"
PHYSICAL_LINKS = [l for l in F.LINK_ORDER if F.LINKS[l]]
_link_inertial = functools.cache(RF.link_inertial)


@pytest.fixture
def inertials_from_shared_parts(monkeypatch):
    """tools/robot/derive.py's link inertials over tests/built.py's parts (it only measures them), each link's computed
    once per process - two tests read them all."""
    monkeypatch.setattr(RF, "place_world_at",
                        lambda part, world, into=None: built.part(part).moved(placement_at(part, world, into)))
    monkeypatch.setattr(RF, "link_inertial", _link_inertial)


# --- fast: structure ---------------------------------------------------------------------------
def test_every_physical_link_has_a_runnable_model():
    """robot/links/ holds exactly one model file per physical link, and each ends with the
    `__main__` call of its model - without it `./cadtool gen robot/links/<link>.py` builds nothing."""
    files = {p.stem: p for p in (ROBOT_DIR / "links").glob("*.py") if p.stem != "__init__"}
    assert sorted(files) == sorted(PHYSICAL_LINKS)
    for link, path in files.items():
        assert f'@step(out="{link}.step")\ndef {link}():' in path.read_text(encoding="utf-8"), (
            f"{path.name}: expected `@step(out=\"{link}.step\") def {link}()`")
        assert runs_its_model(path, link), f"{path.name}: must end with `if __name__ == \"__main__\": {link}()`"



def test_links_partition_every_placement_once():
    from assemblies._occurrences import module_bodies, split_key

    keys = F.all_keys()
    assert len(keys) == len(set(keys)), "a placement key is in two links"
    whole = sorted({split_key(k)[0] for k in keys})
    assert whole == sorted(P.keys(kind="part") + P.keys(kind="module", designed=True))
    for mkey in P.keys(kind="module", designed=True):    # a designed module: whole once, or every body once
        used = [split_key(k)[1] for k in keys if split_key(k)[0] == mkey]
        bodies = module_bodies(P.OCCURRENCES[mkey]["part"])
        assert used == [None] or (None not in used and sorted(b for b in used if b is not None) == sorted(bodies)), (mkey, used)
    assert "cycloidal_drive#1:stator" in F.LINKS["shoulder_link"]   # housing + motor ride with the holder
    assert "cycloidal_drive#1:rotor" in F.LINKS["upper_arm_link"]    # output hub + pins ride with j1_link
    assert "forearm_roll_drive#1:stator" in F.LINKS["elbow_link"]    # the elbow block rides with the elbow pulley
    assert "forearm_roll_drive#1:rotor" in F.LINKS["forearm_link"]   # the roll shaft IS the forearm's elbow end


def test_world_rows_expands_a_designed_module_whole_or_per_body():
    from assemblies import cycloidal_drive
    from assemblies._occurrences import world_rows

    rows = {body: world_rows(f"cycloidal_drive#1:{body}") for body in cycloidal_drive.BODIES}
    whole = world_rows("cycloidal_drive#1")
    assert len(whole) == len(cycloidal_drive.OCCURRENCES) == sum(len(r) for r in rows.values())
    assert {p for p, _, _ in rows["rotor"]} == cycloidal_drive.ROTOR
    assert {r[:2] for r in whole} == {r[:2] for body_rows in rows.values() for r in body_rows}
    for bad in ("base#1:rotor", "gripper#1:rotor", "cycloidal_drive#1:nope"):
        with pytest.raises(ValueError):
            world_rows(bad)


def test_joint_tree_is_a_tree_rooted_at_base_link():
    children = {j.child for j in F.JOINTS}
    assert len(children) == len(F.JOINTS), "a link has two parent joints"
    assert "base_link" not in children
    for j in F.JOINTS:
        assert j.parent in F.LINK_ORDER and j.child in F.LINK_ORDER
    assert set(F.LINK_ORDER) == children | {"base_link"}


def test_joint_frames_are_orthonormal_with_z_on_the_axis():
    for j in F.JOINTS:
        M = RF.matrix(F.joint_frame_world(j.name))
        cols = [[M[i][c] for i in range(3)] for c in range(3)]
        for a in range(3):
            assert math.isclose(sum(v * v for v in cols[a]), 1.0, abs_tol=1e-9)
            for b in range(a + 1, 3):
                assert abs(sum(x * y for x, y in zip(cols[a], cols[b], strict=True))) < 1e-9
        assert all(abs(z - a) < 1e-5 for z, a in zip(cols[2], j.axis_w, strict=True)), j.name
        # right-handed: x cross y == z
        x, y, z = cols
        cross = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0])
        assert all(abs(c - v) < 1e-9 for c, v in zip(cross, z, strict=True)), j.name


def test_rpy_round_trip():
    for j in F.JOINTS:
        RF.joint_origin(j)   # asserts internally that R(rpy) reproduces the matrix


def test_joint_origins_sit_on_their_shifted_records():
    """The origins beyond a link follow its SHIFTS and TURNS (lib/placements.py): each is its record's world origin - the
    elbow's the retired j3_coupler#1's (the forearm, j2_link#1, sits ELBOW_ROLL_OFFSET across it), the roll's
    FOREARM_ROLL_AXIS_Z along N from j2_link#1's before its turn (the turn is about the roll axis)."""
    for origin, key in ((F.ELBOW_ORIGIN, "j3_coupler#1"), (F.WRIST_PITCH_ORIGIN, "j3_coupler#2"),
                        (F.WRIST_ROLL_ORIGIN, "gt2_pulley_20t#1")):
        assert math.dist(origin, tuple(P.location(key, "world").position)) < 0.01, key
    j2 = tuple(P.location("j2_link#1", "world", turned=False).position)
    roll = tuple(o + PARAMS.FOREARM_ROLL_AXIS_Z * n for o, n in zip(j2, F.N, strict=True))
    assert math.dist(F.FOREARM_ROLL_ORIGIN, roll) < 0.01
    # the elbow offset: the roll origin ELBOW_ROLL_OFFSET across the elbow axis, FOREARM_ROLL_AXIS_Z along it from the
    # capture's elbow origin less the elbow inset (the forearm that much nearer the upper arm)
    d = [b - a for a, b in zip(F.ELBOW_ORIGIN, F.FOREARM_ROLL_ORIGIN, strict=True)]
    along = sum(x * n for x, n in zip(d, F.N, strict=True))
    assert math.isclose(along, PARAMS.FOREARM_ROLL_AXIS_Z - ELBOW_INSET, abs_tol=0.01)
    assert math.isclose(math.sqrt(sum(x * x for x in d) - along ** 2), PARAMS.ELBOW_ROLL_OFFSET, abs_tol=0.05)


def test_meshes_exist_and_are_referenced_by_the_urdf():
    """Each physical link's visual is its mesh, its collision exactly its convex pieces (robot/collision/<link>_<n>.stl,
    tools/robot/export_collision_pieces.py), in the URDF and in the SDF alike; a frame-only link has neither."""
    from tools.robot.export_collision_pieces import piece_files

    root = ET.parse(URDF).getroot()
    sdf_links = {l.get("name"): l for l in ET.parse(ROBOT_DIR / "arm.sdf").getroot().iter("link")}
    for link in F.LINK_ORDER:
        el = root.find(f"link[@name='{link}']")
        assert el is not None, link
        if F.LINKS[link]:
            mesh = ROBOT_DIR / "meshes" / f"{link}.stl"
            assert mesh.exists() and mesh.stat().st_size > 84 * 2, mesh
            m = el.find("visual/geometry/mesh")
            assert m is not None and m.get("filename") == f"meshes/{link}.stl"
            assert m.get("scale") == "0.001 0.001 0.001"
            pieces = [f"collision/{p.name}" for p in piece_files(link)]
            assert pieces, f"{link} has no collision pieces: tools/robot/export_collision_pieces.py --links {link}"
            urdf = [(c.get("filename"), c.get("scale")) for c in el.findall("collision/geometry/mesh")]
            assert urdf == [(p, "0.001 0.001 0.001") for p in pieces], f"{link}'s <collision> elements: --urdf"
            assert all(o.get("xyz") == "0 0 0" and o.get("rpy") == "0 0 0" for o in el.findall("collision/origin"))
            sdf = [c.findtext("geometry/mesh/uri") for c in sdf_links[link].findall("collision")]
            assert sdf == pieces, f"{link}'s SDF <collision> elements: --sdf"
        else:
            assert el.find("visual") is None and el.find("inertial") is None, f"{link} is frame-only"
            assert el.find("collision") is None, f"{link} is frame-only"


def _piece_planes(vertices: np.ndarray, triangles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A convex piece's face planes (unit normals turned outward, offsets): inside is normals @ x <= offsets."""
    corners = vertices[triangles]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    keep = lengths > 1e-9
    normals, corners = normals[keep] / lengths[keep, None], corners[keep]
    offsets = np.einsum("ij,ij->i", normals, corners[:, 0])
    inward = normals @ vertices.mean(axis=0) > offsets   # the centre on a face's outer side: that face points in
    normals[inward], offsets[inward] = -normals[inward], -offsets[inward]
    return normals, offsets


@pytest.mark.parametrize("link", PHYSICAL_LINKS)
def test_collision_pieces_are_convex_and_hold_the_whole_link(link):
    """MoveIt and MuJoCo see the link only through its pieces (MuJoCo collides convex shapes alone): each piece is
    convex - every corner within PIECE_TOL_MM of every face's inner side - and every corner of the link's mesh lies
    inside one of them, within INSIDE_TOL_MM, so no part of the arm can pass through anything unseen. A mesh
    re-exported without its pieces can poke out of them and fail here (Recipe C step 8)."""
    from tools.robot.export_collision_pieces import piece_files, read_stl

    PIECE_TOL_MM = 0.01   # float noise of the STL's single precision
    # CoACD caps a piece's hull at 256 corners, shaving a sharp edge by a hair: a handful of the meshes' corners lie up
    # to about a tenth of a millimetre outside, under what the printer reproduces
    INSIDE_TOL_MM = 0.2
    corners, _ = read_stl(ROBOT_DIR / "meshes" / f"{link}.stl")
    outside = np.full(len(corners), np.inf)
    for path in piece_files(link):
        vertices, triangles = read_stl(path)
        normals, offsets = _piece_planes(vertices, triangles)
        assert (vertices @ normals.T - offsets).max() <= PIECE_TOL_MM, f"{path.name} is not convex"
        outside = np.minimum(outside, np.maximum((corners @ normals.T - offsets).max(axis=1), 0.0))
    worst = float(outside.max())
    assert worst <= INSIDE_TOL_MM, f"{link}: a corner of its mesh lies {worst:.2f} mm outside every piece"


def test_urdf_srdf_sdf_are_consistent():
    urdf = ET.parse(URDF).getroot()
    srdf = ET.parse(SRDF).getroot()
    sdf = ET.parse(SDF).getroot().find("model")
    assert urdf.get("name") == srdf.get("name") == sdf.get("name") == F.ROBOT_NAME
    ulinks = {l.get("name") for l in urdf.findall("link")}
    ujoints = {j.get("name") for j in urdf.findall("joint")}
    assert ulinks == set(F.LINK_ORDER) and ujoints == {j.name for j in F.JOINTS}
    assert {l.get("name") for l in sdf.findall("link")} == ulinks
    assert {j.get("name") for j in sdf.findall("joint")} == ujoints
    mjcf = ET.parse(MJCF).getroot()   # MuJoCo's: a body per physical link, a site per frame-only one, the moving joints
    assert mjcf.get("model") == F.ROBOT_NAME
    assert {b.get("name") for b in mjcf.iter("body")} | {s.get("name") for s in mjcf.iter("site")} == ulinks
    assert {j.get("name") for j in mjcf.find("worldbody").iter("joint")} == {j.name for j in F.JOINTS if j.type != "fixed"}
    for el in srdf.iter():
        if el.tag in ("joint", "passive_joint") and el.get("name"):
            assert el.get("name") in ujoints, el.get("name")
        if el.tag == "link":
            assert el.get("name") in ulinks
        if el.tag == "disable_collisions":
            assert el.get("link1") in ulinks and el.get("link2") in ulinks
    chain = srdf.find("group[@name='arm']/chain")
    assert chain.get("base_link") == "base_link" and chain.get("tip_link") == "tool0"


def test_urdf_limits_track_params():
    root = ET.parse(URDF).getroot()
    lim = root.find("joint[@name='base_yaw']/limit")
    assert math.isclose(float(lim.attrib["upper"]), math.radians(PARAMS.BASE_YAW_LIMIT_DEG), abs_tol=1e-6)
    lim = root.find("joint[@name='shoulder_pitch']/limit")
    lower, upper = PARAMS.SHOULDER_PITCH_LIMITS_DEG
    assert math.isclose(float(lim.attrib["lower"]), math.radians(lower), abs_tol=1e-6)
    assert math.isclose(float(lim.attrib["upper"]), math.radians(upper), abs_tol=1e-6)
    lim = root.find("joint[@name='wrist_pitch']/limit")
    lower, upper = PARAMS.WRIST_PITCH_LIMITS_DEG
    assert math.isclose(float(lim.attrib["lower"]), math.radians(lower), abs_tol=1e-6)
    assert math.isclose(float(lim.attrib["upper"]), math.radians(upper), abs_tol=1e-6)
    lim = root.find("joint[@name='forearm_roll']/limit")
    assert math.isclose(float(lim.attrib["upper"]), math.radians(PARAMS.FOREARM_ROLL_LIMIT_DEG), abs_tol=1e-6)
    lim = root.find("joint[@name='jaw_a']/limit")
    assert math.isclose(float(lim.attrib["upper"]), PARAMS.JAW_TRAVEL_MM * 1e-3, abs_tol=1e-9)
    mimic = root.find("joint[@name='jaw_b']/mimic")
    assert mimic.get("joint") == "jaw_a" and float(mimic.attrib["multiplier"]) == -1.0


CONTROL_CONFIG = CAD_DIR.parent / "software" / "control" / "src" / "robotic_arm" / "config.py"


def _control_config():
    """software/control's config.py, loaded by its path: cad never depends on the motor-control package, and the file
    imports only the standard library (software/control/tests/test_config.py keeps it so)."""
    spec = importlib.util.spec_from_file_location("_control_config", CONTROL_CONFIG)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module   # its dataclass looks its module up while it is made
    try:
        spec.loader.exec_module(module)
    finally:
        del sys.modules[spec.name]
    return module


def test_the_motor_control_table_matches_the_cad():
    """software/control's JOINTS are the URDF's revolute joints in chain order, each with the CAD's reduction (its
    gear_ratio the reciprocal: output turns per motor turn), hard limits and home angle (robot/AGENTS.md)."""
    table = {j.name: j for j in _control_config().JOINTS}
    assert list(table) == [j.name for j in F.JOINTS if j.type == "revolute"]

    def sym(limit):
        return (-limit, limit)

    cad = {   # name: (motor turns per output turn, limits deg, home deg)
        "base_yaw": (PARAMS.BASE_YAW_RATIO, sym(PARAMS.BASE_YAW_LIMIT_DEG), PARAMS.BASE_YAW_HOME_DEG),
        "shoulder_pitch": (PARAMS.CYCLOIDAL_RATIO, PARAMS.SHOULDER_PITCH_LIMITS_DEG, PARAMS.SHOULDER_PITCH_HOME_DEG),
        "elbow_pitch": (PARAMS.ELBOW_RATIO, PARAMS.ELBOW_PITCH_LIMITS_DEG, PARAMS.ELBOW_PITCH_HOME_DEG),
        "forearm_roll": (PARAMS.FOREARM_ROLL_RATIO, sym(PARAMS.FOREARM_ROLL_LIMIT_DEG), PARAMS.FOREARM_ROLL_HOME_DEG),
        "wrist_pitch": (PARAMS.GT2_RATIO, PARAMS.WRIST_PITCH_LIMITS_DEG, PARAMS.WRIST_PITCH_HOME_DEG),
        "wrist_roll": (PARAMS.WRIST_ROLL_RATIO, sym(PARAMS.WRIST_ROLL_LIMIT_DEG), PARAMS.WRIST_ROLL_HOME_DEG),
    }
    assert sorted(cad) == sorted(table)
    for name, (ratio, limits, home) in cad.items():
        row = table[name]
        assert math.isclose(row.gear_ratio * ratio, 1.0, rel_tol=1e-9), (
            f"{name}: gear_ratio {row.gear_ratio}, the CAD's reduction {ratio}:1 - it takes 1 / {ratio}")
        assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(row.limits_deg, limits, strict=True)), (
            f"{name}: limits {row.limits_deg}, the CAD's {limits}")
        assert math.isclose(row.home_deg, home, abs_tol=1e-6), f"{name}: home {row.home_deg}, the CAD's {home}"


@pytest.mark.slow
def test_each_joints_plus_is_its_motor_turning_cw_seen_from_the_shaft_end():
    """A joint's + is its motor turning clockwise seen from the motor's shaft end (lib/params.py JOINT_DIRECTION, the
    URDF's axis 0 0 direction). Every drive turns its output the way its motor turns (robot/AGENTS.md), so motor CW - a
    turn about -shaft - is the joint's + where -shaft runs along its + axis (direction x axis_w). The shaft points from
    the motor's body toward the part on it: its 20T, or the cycloidal drive's shell."""
    from assemblies import _occurrences as O

    def centre(rows):
        boxes = [O.place_world_at(part, world).bounding_box().center() for part, _, world in rows]
        return np.mean([[c.X, c.Y, c.Z] for c in boxes], axis=0)

    def rows(key, needle=None):
        found = O.world_rows(key)
        return found if needle is None else [r for r in found if needle in r[0]][:1]

    shafts = {   # joint: (its motor, the part on the motor's shaft)
        "base_yaw": (rows("nema17_48mm#1"), rows("gt2_pulley_20t#3")),
        "shoulder_pitch": (rows("cycloidal_drive#1:stator", "nema17"), rows("cycloidal_drive#1:rotor")),
        "elbow_pitch": (rows("nema17_40mm#2"), rows("gt2_pulley_20t_8mm#1")),
        "forearm_roll": (rows("forearm_roll_drive#1", "nema17"), rows("forearm_roll_drive#1", "20t")),
        "wrist_pitch": (rows("nema17_40mm#3"), rows("gt2_pulley_20t#4")),
        "wrist_roll": (rows("wrist_roll_drive#1", "pancake"), rows("wrist_roll_drive#1", "20t")),
    }
    joints = {j.name: j for j in F.JOINTS}
    assert sorted(shafts) == sorted(PARAMS.JOINT_DIRECTION) == sorted(j for j in joints if joints[j].type == "revolute")
    for name, (motor, driven) in shafts.items():
        assert motor and driven, name
        shaft = centre(driven) - centre(motor)
        shaft /= np.linalg.norm(shaft)
        j = joints[name]
        assert j.direction == PARAMS.JOINT_DIRECTION[name], name
        plus = j.direction * np.asarray(j.axis_w)
        assert float(shaft @ plus) < -0.99, f"{name}: its motor's CW turns it toward - (direction {j.direction})"


def _hom(xyz, rpy):
    R = RF.matrix_from_rpy(*rpy)
    return [[*R[i], xyz[i]] for i in range(3)] + [[0, 0, 0, 1]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def test_forward_kinematics_at_zero_reproduces_the_capture_frames():
    """Composing the URDF joint origins (all joints 0) from base_link must land on every link's
    world frame in the SolidWorks capture - the 'zero pose = capture pose' contract."""
    root = ET.parse(URDF).getroot()
    origins = {j.get("name"): (RF._floats(j.find("origin").get("xyz")), RF._floats(j.find("origin").get("rpy")))
               for j in root.findall("joint")}
    Mb = RF.matrix(F.base_frame())
    world = {"base_link": [[*Mb[i][:3], Mb[i][3] * 1e-3] for i in range(3)] + [[0, 0, 0, 1]]}
    for j in F.JOINTS:  # JOINTS is in tree order (parents first)
        xyz, rpy = origins[j.name]
        world[j.child] = _mul(world[j.parent], _hom(xyz, rpy))
    # The URDF carries six decimals (1 um / 1 urad per joint origin); composing the five joints
    # down to the wrist legitimately accumulates a few um, so this is a per-chain tolerance
    # (tools/robot/derive.py --check holds every joint to 1e-6 individually).
    tol = 5e-6
    for link in F.LINK_ORDER:
        M = RF.matrix(F.link_frame_world(link))
        want = [[*M[i][:3], M[i][3] * 1e-3] for i in range(3)]
        got = world[link]
        for i in range(3):
            for k in range(4):
                assert abs(got[i][k] - want[i][k]) < tol, f"{link} [{i}][{k}]: {got[i][k]} vs {want[i][k]}"


# --- slow: geometry ----------------------------------------------------------------------------
def _stl_facts(path: pathlib.Path) -> dict:
    """Enclosed volume (mm^3), its centroid and the vertex bbox of a binary STL."""
    data = path.read_bytes()
    n = int(np.frombuffer(data, "<u4", count=1, offset=80)[0])
    assert len(data) == 84 + 50 * n, f"{path.name}: not a binary STL"
    record = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    tris = np.frombuffer(data, record, count=n, offset=84)["v"].astype(np.float64)
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    vol = np.einsum("ij,ij->i", v0, np.cross(v1, v2)) / 6.0
    pts = tris.reshape(-1, 3)
    return {"volume": vol.sum(), "centroid": ((v0 + v1 + v2) / 4.0 * vol[:, None]).sum(axis=0) / vol.sum(),
            "bbox": np.concatenate([pts.min(axis=0), pts.max(axis=0)])}


@pytest.mark.slow
@pytest.mark.parametrize("link", PHYSICAL_LINKS)
def test_link_builds_from_its_occurrences_and_matches_its_mesh(link, tmp_path):
    """The link as tools/robot/export_link_meshes.py builds and exports it (robot/_links.py build_link): its solids and
    volume are what its occurrences add up to, and robot/meshes/<link>.stl is what the tool writes for it today, so a
    geometry change that skipped the re-export (Recipe C step 8) fails here. The meshes are compared by what they
    enclose, not byte for byte: OCCT triangulates the same geometry a little differently per machine - measured
    against the committed meshes, at most 4.2e-5 relative volume and 0.0033 mm centroid (shoulder_link), bbox
    identical."""
    from assemblies._occurrences import split_key
    from tools.robot.export_link_meshes import export_link

    fresh = tmp_path / f"{link}.stl"
    shape, ok = export_link(link, fresh)
    assert ok and shape.label == link
    solids = volume = 0.0
    for k in F.LINKS[link]:
        okey, body = split_key(k)
        o = P.OCCURRENCES[okey]
        if o.get("designed"):     # a code-driven module: its own totals lock (whole or one rigid body)
            expected = importlib.import_module(f"assemblies.{o['part']}").EXPECTED
            lock = expected["bodies"][body] if body else expected
            solids += lock["solids"]
            volume += lock["solid_volume"]
        else:                     # a SolidWorks record, or the part's own build once converted (tests.totals)
            s, v = solids_and_volume(okey)
            solids += s
            volume += v
    assert len(shape.solids()) == solids
    assert abs(R.solid_volume(shape) - volume) <= 0.5
    now, committed = _stl_facts(fresh), _stl_facts(ROBOT_DIR / "meshes" / f"{link}.stl")
    stale = f"robot/meshes/{link}.stl is stale: ./cadtool python tools/robot/export_link_meshes.py --links {link}"
    assert abs(now["volume"] / committed["volume"] - 1.0) <= 5e-4, stale
    assert np.linalg.norm(now["centroid"] - committed["centroid"]) <= 0.02, stale
    assert np.abs(now["bbox"] - committed["bbox"]).max() <= 0.05, stale


@pytest.mark.slow
def test_link_masses_add_up(inertials_from_shared_parts):
    """Every part of every link counted once: SolidWorks part keys from placements.json, the
    designed module's parts from a fresh build."""
    from assemblies._occurrences import world_rows

    expected_g = 0.0
    for k in P.keys(kind="part") + P.keys(kind="module", designed=True):
        for part, _, _ in world_rows(k):
            mod = parts.load(part)
            if parts.bought(part):
                expected_g += mod.MASS_G
            elif P.OCCURRENCES[k]["kind"] == "part":
                expected_g += PARAMS.PETG_DENSITY * solids_and_volume(k)[1]
            else:
                expected_g += PARAMS.PETG_DENSITY * R.solid_volume(built.part(part))
    total = sum(RF.link_inertial(l)[0] for l in PHYSICAL_LINKS)
    assert math.isclose(total, expected_g * 1e-3, rel_tol=1e-6)


@pytest.mark.slow
def test_urdf_sdf_and_mjcf_match_the_frames_and_cad(inertials_from_shared_parts):
    assert RF.check_urdf(URDF) == []
    assert RF.check_sdf(SDF) == []
    assert RF.check_mjcf(MJCF) == []


@pytest.mark.slow
@pytest.mark.parametrize("target", ["robot/arm.urdf", "robot/arm.srdf"])
def test_plugin_validators_pass(target):
    """cad's urdf/srdf validators (strict) accept the checked-in files (arm.sdf has none: cad 0.11.15 removed its SDF
    reader, so `test_urdf_and_sdf_match_the_frames_and_cad` is its check)."""
    args = ["./cadtool", "validate", target, "--strict"]
    proc = subprocess.run(args, cwd=CAD_DIR, capture_output=True, text=True, check=False)
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
