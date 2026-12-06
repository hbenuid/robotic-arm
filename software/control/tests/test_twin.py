"""The arm's model from cad/robot/arm.urdf (kinematics.py) and the dashboard's Twin tab (dashboard/twin.py, the
bench's twin view, the server's routes). On the simulated boards only."""

from __future__ import annotations

import http.client
import json
import math
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

from robotic_arm import config, kinematics
from robotic_arm.can_interface import CANInterface
from robotic_arm.dashboard import server, twin
from robotic_arm.dashboard.bench import Bench
from robotic_arm.dashboard.rig import Rig
from robotic_arm.fake import FakeBoards

ELBOW = 3


def wait_until(pred: Callable[[], object], timeout: float = 3.0, page: Rig | None = None) -> None:
    """`page`: touch it meanwhile, as the page's polls do (past 2 s of silence the dashboard stops every motor)."""
    deadline = time.monotonic() + timeout
    while not pred():
        if time.monotonic() > deadline:
            raise AssertionError("condition not met in time")
        if page is not None:
            page.touch()
        time.sleep(0.01)


def ready(b: Bench) -> bool:
    """A first reading, and the board's automatic Set zero done: moves may go out."""
    return b.readout.counts is not None and not b._zero_pending and not b._zeroing


@pytest.fixture(scope="module")
def model() -> kinematics.Model:
    return kinematics.load()


def near(a: tuple[float, ...], b: tuple[float, ...], tol: float = 1e-9) -> bool:
    return all(abs(x - y) <= tol for x, y in zip(a, b, strict=True))


# --- the model ------------------------------------------------------------------------------------------------------

def test_the_urdf_is_the_arm_config_drives(model):
    assert [j.name for j in model.driven()] == [c.name for c in config.JOINTS] + ["jaw_a"]
    for c in config.JOINTS:
        j = model.joint(c.name)
        assert j.kind == "revolute"
        assert j.lower is not None and j.upper is not None
        assert math.degrees(j.lower) == pytest.approx(c.limits_deg[0], abs=1e-3)
        assert math.degrees(j.upper) == pytest.approx(c.limits_deg[1], abs=1e-3)
    assert model.joint("jaw_b").mimic == ("jaw_a", -1.0, 0.0)
    assert model.root == "base_link"


def test_every_mesh_the_model_names_is_in_the_repo(model):
    meshes = model.meshes()
    assert sorted(meshes) == sorted(f"{name}.stl" for name, visuals in model.links.items() if visuals)
    assert all(path.is_file() for path in meshes.values())


def test_an_origins_rpy_turns_about_the_fixed_axes_roll_then_pitch_then_yaw(tmp_path):
    urdf = tmp_path / "t.urdf"
    urdf.write_text("""<robot name="t"><link name="a"/><link name="b"/><link name="c"/>
      <joint name="j" type="fixed"><parent link="a"/><child link="b"/>
        <origin xyz="1 2 3" rpy="1.5707963267948966 0 1.5707963267948966"/></joint>
      <joint name="k" type="fixed"><parent link="b"/><child link="c"/><origin xyz="0 0 1"/></joint></robot>""")
    m = kinematics.load(urdf)
    # Rx(90) takes z to -y, then Rz(90) takes -y to +x: c sits 1 m along +x from b.
    assert near(kinematics.position(m, {}, "b"), (1.0, 2.0, 3.0))
    assert near(kinematics.position(m, {}, "c"), (2.0, 2.0, 3.0))


def test_forward_kinematics_turns_each_joint_about_its_axis(model):
    assert near(kinematics.position(model, {}, "shoulder_link"), (0.0, 0.0, 0.19051))
    x, y, z = kinematics.position(model, {})
    # base_yaw's axis is the URDF's -Z: +90 deg takes the tip from +x to -y, at the same height.
    assert near(kinematics.position(model, {"base_yaw": 90.0}), (y, -x, z), 1e-9)
    # A pitch joint swings the tip on a circle about its own origin.
    pivot = kinematics.position(model, {}, "upper_arm_link")
    reach = [math.dist(kinematics.position(model, {"shoulder_pitch": a}), pivot) for a in (-60.0, 0.0, 40.0)]
    assert max(reach) - min(reach) < 1e-9
    assert kinematics.position(model, {"shoulder_pitch": 40.0}) != pytest.approx((x, y, z))


def test_the_jaws_open_in_millimetres_and_jaw_b_follows_jaw_a(model):
    closed = kinematics.forward(model, {})
    opened = kinematics.forward(model, {"jaw_a": 5.0})
    a0, a1 = (f["jaw_a_link"] for f in (closed, opened))
    b0, b1 = (f["jaw_b_link"] for f in (closed, opened))
    moved_a = tuple(a1[i][3] - a0[i][3] for i in range(3))
    moved_b = tuple(b1[i][3] - b0[i][3] for i in range(3))
    assert math.hypot(*moved_a) == pytest.approx(0.005)
    assert near(moved_b, tuple(-v for v in moved_a))


def test_a_joint_the_model_lacks_or_a_missing_file_raises(model, tmp_path):
    with pytest.raises(KeyError, match="gripper"):
        kinematics.forward(model, {"gripper": 1.0})
    with pytest.raises(FileNotFoundError):
        kinematics.load(tmp_path / "none.urdf")
    bad = tmp_path / "bad.urdf"
    bad.write_text('<robot name="t"><link name="a"/><link name="b"/>'
                   '<joint name="j" type="planar"><parent link="a"/><child link="b"/></joint></robot>')
    with pytest.raises(ValueError, match="planar"):
        kinematics.load(bad)


def test_the_page_model_names_each_mesh_by_its_file_name(model):
    page = twin.page_model()
    assert page["ok"] is True and page["tip_link"] == "tool0" and page["root"] == "base_link"
    assert {v["mesh"] for link in page["links"] for v in link["visuals"]} == set(model.meshes())
    assert twin.mesh_file("base_link.stl") == model.meshes()["base_link.stl"]
    assert twin.mesh_file("../arm.urdf") is None and twin.mesh_file("arm.urdf") is None


# --- the bench's twin view and the rig's tip ------------------------------------------------------------------------

@pytest.fixture
def sim(channel: str) -> Iterator[FakeBoards]:
    with server.fake_boards(channel) as boards:
        yield boards


@pytest.fixture
def rig(channel: str, sim: FakeBoards) -> Iterator[Rig]:
    can = CANInterface(channel, "virtual", bitrate=None)
    r = Rig(can, joint_speed=60.0)
    r.add_motor("elbow_pitch", ELBOW)
    wait_until(lambda: ready(r.bench()))
    yield r
    r.close()
    can.close()


def test_a_card_carries_the_joints_angle_target_and_limits(rig):
    b = rig.bench()
    view = b.card()["twin"]
    assert view == {"deg": 0.0, "target_deg": None, "min_deg": None, "max_deg": None}   # no reference: from zero
    b.set_reference(10.0)
    b.set_limit("max", 50.0)
    b.enable(True)
    b.move_to(40.0, 30.0, 200)
    view = b.card()["twin"]
    assert view["target_deg"] == pytest.approx(40.0, abs=0.01) and view["max_deg"] == pytest.approx(50.0, abs=0.01)
    assert 10.0 <= view["deg"] <= 40.0
    wait_until(lambda: b.motion is None and b.card()["twin"]["target_deg"] is None, 5.0, page=rig)
    assert b.card()["twin"]["deg"] == pytest.approx(40.0, abs=0.05)
    b.stop()
    b.set_mode("bench")
    assert b.card()["twin"]["deg"] is None   # a motor on the bench is no joint of the arm


def test_the_state_carries_the_tip_at_the_angles_and_at_the_targets(rig, model):
    b = rig.bench()
    b.set_reference(0.0)
    tip = rig.state(active=rig.active)["twin"]
    assert tip["target_tip_mm"] is None
    assert tip["tip_mm"] == pytest.approx([v * 1000 for v in kinematics.position(model, {})], abs=0.05)
    b.enable(True)
    b.move_to(30.0, 20.0, 2)
    tip = rig.state(active=rig.active)["twin"]
    goal = kinematics.position(model, {"elbow_pitch": 30.0})
    assert tip["target_tip_mm"] == pytest.approx([v * 1000 for v in goal], abs=0.05)
    b.stop()


def test_the_tip_takes_each_joints_first_card_with_an_angle():
    cards = [{"joint": "elbow_pitch", "twin": {"deg": None, "target_deg": None}},
             {"joint": "elbow_pitch", "twin": {"deg": 20.0, "target_deg": 35.0}},
             {"joint": "base_yaw", "twin": {"deg": 5.0, "target_deg": None}},
             {"joint": "base_yaw", "twin": {"deg": 9.0, "target_deg": None}}]
    assert twin.angles(cards) == {"elbow_pitch": 20.0, "base_yaw": 5.0}
    assert twin.angles(cards, target=True) == {"elbow_pitch": 35.0, "base_yaw": 5.0}


# --- the server -----------------------------------------------------------------------------------------------------

def test_the_server_serves_the_twin_its_model_and_only_the_models_meshes(rig, model):
    srv = server.make_server(rig, port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    port = srv.server_address[1]
    try:
        def get(path: str, headers: dict[str, str] | None = None) -> tuple[int, bytes, str]:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", path, headers=headers or {})
            res = conn.getresponse()
            return res.status, res.read(), res.getheader("Content-Type", "")

        status, page, _ = get("/")
        assert b'data-tab="twin"' in page and b'<script src="/twin.js" type="module">' in page
        token = page.decode().split('name="dashboard-token" content="')[1].split('"')[0]
        for path in ("/twin.js", "/vendor/three/three.module.js", "/vendor/three/three.core.js",
                     "/vendor/three/orbit_controls.js", "/vendor/three/stl_loader.js"):
            status, body, ctype = get(path)
            assert status == 200 and ctype.startswith("text/javascript") and body, path
        assert get("/api/twin")[0] == 403                                   # the model is an API call: the token
        status, body, _ = get("/api/twin", {"X-Dashboard-Token": token})
        assert status == 200 and json.loads(body)["ok"] is True
        status, body, ctype = get("/mesh/wrist_roll_link.stl")
        assert (status, ctype) == (200, "model/stl") and body == model.meshes()["wrist_roll_link.stl"].read_bytes()
        for path in ("/mesh/arm.urdf", "/mesh/../arm.urdf", "/mesh/%2e%2e/arm.urdf", "/mesh/nothing.stl"):
            assert get(path)[0] == 404, path
        assert get("/mesh/base_link.stl", {"Host": "evil.example:80"})[0] == 403
    finally:
        srv.shutdown()
        srv.server_close()


def test_every_static_file_the_server_names_exists_and_the_addons_import_the_local_three():
    static = Path(server.__file__).parent / "static"
    for name, _ in server.STATIC.values():
        assert (static / name).is_file(), name
    for name in ("orbit_controls.js", "stl_loader.js"):
        text = (static / "vendor" / "three" / name).read_text()
        assert "} from 'three';" not in text and "} from './three.module.js';" in text   # no import map: the CSP
    assert "from './three.core.js'" in (static / "vendor" / "three" / "three.module.js").read_text()
