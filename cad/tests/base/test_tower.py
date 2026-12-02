"""The base's stiffened tower (lib/base/params.py TowerParams, CAP_CLEAR; lib/base/body.py _walls, _tower_under,
_corner_slopes): the cap thickened down to the running gap over the 120T, the inside a prism from the plate's top up to
the cap (no chamfer), the sides carried on to the joint face, the step back to the wall under the plate from post to
post, the corners at the joint face sloped - probed on the built part, and its clearances to what turns inside it
measured."""
import math

import pytest

from lib.base import DEFAULT, LEGACY, inner_r, outer_r, slit_band
from lib.base.params import CAP_CLEAR, YAW_BELT_Y
from lib.pulley import YAW
from tests import built
from tests.helpers import is_inside

T, C, P, J, S = DEFAULT.tower, DEFAULT.cap, DEFAULT.plate, DEFAULT.joint, DEFAULT.shell
FLANGE_TOP = YAW_BELT_Y + YAW.band_y1 / 2.0 + YAW.flange_t     # the 120T's flange on the cap's side: the belt centred on its band


def test_the_numbers():
    """The cap's underside CAP_CLEAR (the running gap) over the 120T's flange: 12.9 thick, 9.9 under the thrust groove
    (the SolidWorks 8.9 and 5.9); the inside well off the 120T's flange; LEGACY keeps the SolidWorks tower."""
    assert LEGACY.tower is None and DEFAULT.tower is not None
    assert C.underside_y - FLANGE_TOP == pytest.approx(CAP_CLEAR) == pytest.approx(1.5)
    assert C.top_y - C.underside_y == pytest.approx(12.907252, abs=1e-6)
    assert C.groove_y0 - C.underside_y == pytest.approx(9.907252, abs=1e-6)
    assert LEGACY.cap.top_y - LEGACY.cap.underside_y == pytest.approx(8.907252, abs=1e-6)
    assert T.inside - YAW.flange_dia / 2.0 == pytest.approx(8.356814, abs=1e-6)
    assert T.inside < inner_r(DEFAULT, C.underside_y) and T.sides_to_joint
    assert 0.0 < T.under_deg <= 45.0 + 1e-9 and T.corner_deg == 25.0     # the step prints unsupported; the user's slope


@pytest.fixture(scope="module")
def base():
    return built.part("base")


@pytest.mark.slow
def test_the_inside_runs_straight_up(base):
    """The inside a prism `inside` off the axis from the plate's top up to the cap: the sides (at the round's end and at
    the joint face), the round half's flat on -X; solid outside it, open inside, no chamfer under the cap."""
    for y in (P.y[1] + 0.5, (P.y[1] + C.underside_y) / 2.0, C.underside_y - 0.5):
        for x in (0.5, J.split_x - 1.0):
            for sz in (1.0, -1.0):
                assert is_inside(base, x, y, sz * (T.inside + 0.5)) and not is_inside(base, x, y, sz * (T.inside - 0.5))
        assert is_inside(base, -(T.inside + 0.5), y, 0.0) and not is_inside(base, -(T.inside - 0.5), y, 0.0)
    x = (31.8 + T.inside) / 2.0                                       # between the boss and the inside
    assert is_inside(base, x, C.underside_y + 0.3, 0.0) and not is_inside(base, x, C.underside_y - 0.3, 0.0)


@pytest.mark.slow
def test_the_sides_reach_the_joint_face_and_the_corners_slope(base):
    """The sides above the plate run out to the joint face; outside the cap's octagon there they slope down from its
    +X diagonal flats at corner_deg - 10.2 down at the joint face's corner."""
    k = math.tan(math.radians(T.corner_deg))
    for sz in (1.0, -1.0):
        x, z = J.split_x - 5.0, sz * 55.0
        d = (x + abs(z)) / math.sqrt(2.0)                              # out across the diagonal flat
        y = C.top_y - k * (d - S.r)                                    # the slope there
        assert is_inside(base, x, y - 0.4, z) and not is_inside(base, x, y + 0.4, z)
        assert is_inside(base, 20.0, C.top_y - 0.3, sz * 50.0)         # inside the octagon: the cap's top face as it was
    drop = k * ((J.split_x + S.r) / math.sqrt(2.0) - S.r)
    assert drop == pytest.approx(10.203, abs=1e-3)
    assert is_inside(base, J.split_x - 0.5, P.y[1] + 3.0, outer_r(DEFAULT, P.y[1] + 3.0) - 1.0)   # the side at the joint face


@pytest.mark.slow
def test_the_step_runs_post_to_post(base):
    """Under the inside, all round from one joint post to the other, the inside steps back to the wall at under_deg,
    ended flat under_slit_clear over the slits' band: where the plate is open (its sector, the round half) from the
    plate's top down, where the plate is under its underside - round the rest of the round half and along both
    straight sides up to the posts' back faces, so the step has no end face."""
    t = math.tan(math.radians(T.under_deg))
    under = (6.0, 9.0)                                                # under the plate's underside and over the flat end
    assert P.y[1] - P.y[0] < min(under) and P.y[1] - max(under) > slit_band(DEFAULT)[1] + T.under_slit_clear
    assert P.open_deg[1] < 270.0                                      # the plate is there at 270: the step runs on under it
    for deg, drops in ((135.0, (2.0, 6.0)), (180.0, (2.0, 6.0)), (225.0, (2.0, 6.0)), (270.0, under)):
        u = (math.cos(math.radians(deg)), math.sin(math.radians(deg)))
        for drop in drops:
            y, r = P.y[1] - drop, T.inside + drop / t
            assert is_inside(base, (r + 0.5) * u[0], y, (r + 0.5) * u[1]) and not is_inside(base, (r - 0.5) * u[0], y, (r - 0.5) * u[1])
    post = J.split_x - J.post_t                                       # the posts' back faces: the step ends in them
    for x in (20.0, post - 1.0):
        for sz in (1.0, -1.0):
            for drop in under:
                y, r = P.y[1] - drop, T.inside + drop / t
                assert is_inside(base, x, y, sz * (r + 0.5)) and not is_inside(base, x, y, sz * (r - 0.5))
    y_end = slit_band(DEFAULT)[1] + T.under_slit_clear
    r = inner_r(DEFAULT, y_end) - 0.5
    assert is_inside(base, -r, y_end + 0.3, 0.0) and not is_inside(base, -r, y_end - 0.3, 0.0)


@pytest.mark.slow
def test_what_turns_inside_keeps_clear(base):
    """The 120T (turning) CAP_CLEAR or more off the base; the belt 3 or more (the cap over its strands on the open side)."""
    pulley = built.placed("gt2_pulley_120t#1", into="base#1")
    belt = built.placed("yaw_belt#1", into="base#1")
    assert base.distance_to(pulley) >= CAP_CLEAR - 0.01
    assert base.distance_to(belt) >= 3.0
