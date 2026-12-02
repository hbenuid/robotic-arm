"""base, parametric (lib/base/): the LEGACY configuration reproduces the SolidWorks part feature by feature (the
volume / bbox match is tests/test_reference_match.py's; here the features are probed by name so a regression names
what moved), the interface values lib/params.py and lib/datum.py take from it are the ones the rest of the arm
uses (the base_yaw motor's seat, the bottom face), and DEFAULT - what the part builds - changes the bearing bore (the
6806-2RS pair's seats and lip, the wrist's) and the seat ring (inside the thrust bearing's bore), lowers the bottom
face under the base_yaw motor's board, fills the plate's curved slot, cuts the motor lobe off at the joint face (base_motor_mount, its seat
slotted where the stock belt puts the motor: tests/base/test_motor_mount.py), and leans the walls out along
j1_coupler's cone onto the flared foot (tests/base/test_foot.py)."""
import math
from dataclasses import replace

import pytest
from build123d import Location

from lib import mounts
from lib import params as PARAMS
from lib import placements as P
from lib.base import DEFAULT, LEGACY, chamfer_inset, motor_face_y, motor_holes, side_stub_x
from lib.base.params import _SW_BELT_Y, RING_CLEAR, YAW_BELT_Y
from lib.bearings import BEARING_6806_OD, BEARING_6806_WIDTH, THRUST_BORE, THRUST_OD
from lib.datum import BASE_BOTTOM_Y, to_location
from lib.forearm import DEFAULT as FOREARM
from lib.motors import NEMA17_BOLT_SP, NEMA17_FACE
from lib.pulley.params import YAW_HUB_CUT
from lib.style import SIDES
from tests import built
from tests.helpers import is_inside


def test_layout():
    assert len(motor_holes(LEGACY)) == 4
    assert side_stub_x(LEGACY) == pytest.approx(22.547607, abs=1e-6)       # the stubs' flat end (measured)
    assert chamfer_inset(LEGACY) == pytest.approx(10.0)
    m = LEGACY.motor
    assert m.slot_x1 == pytest.approx(m.centre[0] + m.rim_half)             # the belt slot runs to the rim's +X inside
    assert 2.0 * m.rim_half > NEMA17_FACE                                    # the rim takes the motor's face
    assert LEGACY.motor.travel == 0.0 == DEFAULT.motor.travel                       # round holes both (DEFAULT's idler tensions the belt)


def test_interface_values_come_from_the_base():
    assert PARAMS.BASE_MOTOR_PATTERN_CENTRE == (DEFAULT.motor.centre[0], motor_face_y(), DEFAULT.motor.centre[1])
    assert motor_face_y() == pytest.approx(DEFAULT.plate.y[0] - DEFAULT.motor.pad_t) and motor_face_y(LEGACY) == LEGACY.plate.y[0]
    assert BASE_BOTTOM_Y == DEFAULT.shell.y0 < LEGACY.shell.y0 == P.OCCURRENCES["base#1"]["world_bbox_min"][1]
    # deeper, on the cone, faceted (docs/design_language.md)
    assert DEFAULT.shell == replace(LEGACY.shell, y0=DEFAULT.shell.y0, r=DEFAULT.shell.r, draft=DEFAULT.shell.draft, sides=SIDES)
    assert LEGACY.shell.sides is None
    assert P.OCCURRENCES["base#1"]["world"]["position"] == [0.0, 0.0, 0.0]   # the part frame IS the capture frame


def test_motor_holes_are_the_base_yaw_motors_bolts():
    """The 48 mm motor (lib/mounts.py nema17_48mm#1: face on the underside of the pad under the motor mount's plate, in
    the base's frame) has its 4 bolts on the NEMA 17 square in its own frame (face z = 0): each one is a hole's axis."""
    frame = to_location(mounts.BY_KEY["nema17_48mm#1"].frame)
    half = NEMA17_BOLT_SP / 2.0
    bolts = [(frame * Location((sx * half, sy * half, 0.0))).position for sx in (1, -1) for sy in (1, -1)]
    assert sorted((round(p.X, 6), round(p.Z, 6)) for p in bolts) == sorted((round(x, 6), round(z, 6)) for x, z in motor_holes(DEFAULT))
    assert all(p.Y == pytest.approx(motor_face_y()) for p in bolts)


@pytest.fixture(scope="module")
def legacy():
    return built.legacy("base")


@pytest.fixture(scope="module")
def base():
    return built.part("base")


@pytest.fixture(scope="module")
def tower():
    return built.part("base_tower")


@pytest.mark.slow
def test_legacy_features(legacy):
    leg = legacy
    assert leg.is_valid and len(leg.solids()) == 1
    assert is_inside(leg, -51, -60, 0) and not is_inside(leg, -47, -60, 0)           # the wall's round half, the cavity
    assert is_inside(leg, 112, -60, 30) and is_inside(leg, 50, -60, -51)             # the flat +X end, a straight side
    assert not is_inside(leg, 112, -90, 0) and is_inside(leg, 112, -90, 20)          # the cable notch
    assert not is_inside(leg, 112, -74, 0) and is_inside(leg, 112, -72, 0)           # ... up to notch_y1
    assert is_inside(leg, -51, -30, 0) and is_inside(leg, 21, -30, 51)               # above the plate: the round half, a stub
    assert not is_inside(leg, 24, -30, 51) and not is_inside(leg, 60, -30, 0)        # ... which stops; open over the plate
    assert is_inside(leg, 60, -42, 30) and not is_inside(leg, 0, -42, 0)             # the plate, its central opening
    assert not is_inside(leg, -30, -42, 36) and is_inside(leg, -7.8, -42, -44.3)     # open to the wall on -X; the sliver
    assert is_inside(leg, 45, -42, 0) and not is_inside(leg, 49.34, -42, 0)          # the curved slot ...
    assert not is_inside(leg, 34.3, -42, 35.46) and is_inside(leg, 30, -42, 40)      # ... its round end
    for x, z in motor_holes(LEGACY):
        assert not is_inside(leg, x, -42, z)                                         # the motor's holes
    assert not is_inside(leg, 79, -42, 15) and not is_inside(leg, 60, -42, 0)        # the window, the belt slot
    assert is_inside(leg, 52, -42, 0)                                                # the bridge: curved slot .. belt slot
    assert is_inside(leg, 101.3, -48, 0) and not is_inside(leg, 99, -48, 0)          # the rim, its pocket
    assert is_inside(leg, 50, -48, 22.5) and not is_inside(leg, 47, -48, 22.5)       # the rim's end on the outer round
    assert not is_inside(leg, 101.3, -52.5, 0)                                       # ... 7 deep
    assert is_inside(leg, -45, -20, 0) and not is_inside(leg, -43, -20, 0)           # the chamfer under the cap
    assert is_inside(leg, 50, -14, 0) and not is_inside(leg, 50, -15, 0)             # the cap's flat underside on +X
    assert is_inside(leg, 0, -20, 31) and not is_inside(leg, 0, -20, 32.2)           # the boss
    assert not is_inside(leg, 0, -10, 21) and is_inside(leg, 0, -10, 21.4)           # the upper seat
    assert is_inside(leg, 0, -13.8, 16.2) and not is_inside(leg, 0, -13.8, 15.6)     # the lip
    assert not is_inside(leg, 0, -18, 21.5) and is_inside(leg, 0, -18, 22)           # the lower seat
    assert is_inside(leg, 0, -7, 30) and not is_inside(leg, 0, -7, 40)               # the ring, the groove
    assert is_inside(leg, 0, -5.3, 30) and not is_inside(leg, 0, -5.3, 50)           # the ring proud of the top face
    assert is_inside(leg, 0, -5.7, 50)


def test_default_plate_rises_with_the_belt():
    """The 120T lost its plain hub (lib/pulley/params.py YAW_HUB_CUT): the belt rose that much toward the cap, and the
    plate with it - the SolidWorks plate's height under the belt, its shape the SolidWorks one less the curved slot -,
    so the bottom face too."""
    rise = YAW_BELT_Y - _SW_BELT_Y
    assert rise == pytest.approx(YAW_HUB_CUT) == pytest.approx(6.5)
    assert replace(DEFAULT.plate, y=LEGACY.plate.y, arc_slot=True) == LEGACY.plate
    assert LEGACY.plate.arc_slot and not DEFAULT.plate.arc_slot
    assert DEFAULT.plate.y == pytest.approx(tuple(y + rise for y in LEGACY.plate.y))
    assert YAW_BELT_Y - DEFAULT.plate.y[1] == pytest.approx(_SW_BELT_Y - LEGACY.plate.y[1]) == pytest.approx(8.8)
    assert BASE_BOTTOM_Y == pytest.approx(-105.5)


def test_default_bore_takes_the_6806_pair():
    b = DEFAULT.bore
    assert replace(DEFAULT, shell=LEGACY.shell, bore=LEGACY.bore, cap=LEGACY.cap, motor=LEGACY.motor, plate=LEGACY.plate,
                   tower=None, joint=None, mount=None, key=None, foot=None, idler=None, slits=None, home=None,
                   split=None) == LEGACY
    assert (b.upper_dia, b.lower_dia, b.lip_dia) == (FOREARM.boss.seat_dia, FOREARM.boss.seat_dia, FOREARM.boss.lip_dia)
    assert b.upper_dia > BEARING_6806_OD and LEGACY.bore.lower_dia - BEARING_6806_OD > 1.0   # the SolidWorks lower seat: 1.4 over
    c = DEFAULT.cap
    assert c.ring_top_y - b.lip_y[1] > BEARING_6806_WIDTH                     # a bearing fits each side - the lower seat
    assert b.lip_y[0] - c.boss_y0 == pytest.approx(BEARING_6806_WIDTH)        # exactly one deep: the boss flush with the bearing


def test_default_ring_centres_the_thrust_bearing():
    """The seat ring inside the thrust bearing's bore (the SolidWorks Ø65.1 was over it), the groove round the stack;
    the boss under the cap ends flush with the lower 6806 (the SolidWorks one ran 1 on, over the 120T's web); the cap's
    underside lower (tests/base/test_tower.py)."""
    ring, groove = DEFAULT.cap.groove_r
    assert DEFAULT.cap == replace(LEGACY.cap, groove_r=(ring, LEGACY.cap.groove_r[1]), boss_y0=DEFAULT.cap.boss_y0,
                                  underside_y=DEFAULT.cap.underside_y)
    assert DEFAULT.cap.boss_y0 == pytest.approx(DEFAULT.bore.lip_y[0] - BEARING_6806_WIDTH) == pytest.approx(LEGACY.cap.boss_y0 + 1.0)
    assert THRUST_BORE / 2.0 - ring == pytest.approx(RING_CLEAR) and LEGACY.cap.groove_r[0] > THRUST_BORE / 2.0
    assert groove > THRUST_OD / 2.0


@pytest.mark.slow
def test_default_changes_the_bore_and_the_ring_and_ends_at_the_joint(base, tower, legacy):
    """The bore and the ring - in the tower, the base's second print over the cut at the plate's top (DEFAULT.split) -,
    the plate in the base."""
    assert base.is_valid and len(base.solids()) == 1
    foot = DEFAULT.foot.r
    assert tuple(base.bounding_box().min) == pytest.approx((-foot, DEFAULT.shell.y0, -foot), abs=1e-6)   # deeper, on the foot
    lmax = legacy.bounding_box().max
    x_keys = DEFAULT.joint.split_x + DEFAULT.key.depth                       # the lobe is the mount's; the joint's keys stand past the face
    assert tuple(base.bounding_box().max) == pytest.approx((x_keys, DEFAULT.plate.y[1], foot), abs=1e-6)
    assert tower.bounding_box().max.Y == pytest.approx(lmax.Y, abs=1e-6)          # the tower up to the ring's top
    assert is_inside(tower, 0, -10, 21.15) and not is_inside(legacy, 0, -10, 21.15)   # the upper seat Ø42.4 -> Ø42.2
    assert is_inside(tower, 0, -18, 21.5) and not is_inside(legacy, 0, -18, 21.5)     # the lower seat Ø43.4 -> Ø42.2
    assert not is_inside(tower, 0, -13.8, 17) and is_inside(legacy, 0, -13.8, 17)     # the lip Ø31.73 -> Ø37.65
    assert is_inside(tower, 0, -13.8, 19) and not is_inside(tower, 0, -10, 21.05)
    assert not is_inside(tower, 0, -7, 32.45) and is_inside(legacy, 0, -7, 32.45)     # the ring Ø65.1 -> Ø64.8
    assert is_inside(tower, 0, -7, 32.3)
    y_plate, y_legacy = (sum(c.plate.y) / 2.0 for c in (DEFAULT, LEGACY))           # the plate YAW_HUB_CUT higher
    assert is_inside(base, 52, y_plate, 30) and is_inside(legacy, 52, y_legacy, 30)    # the plate's neck as before
    assert is_inside(base, 54, y_plate, 0) and not is_inside(legacy, 54, y_legacy, 0)  # its belt slot is the mount's
    for deg in (0.0,):                                       # the curved slot filled (at +/-40 the plate is gone: the band)
        x, z = (LEGACY.plate.arc_slot_r * f(math.radians(deg)) for f in (math.cos, math.sin))
        assert is_inside(base, x, y_plate, z) and not is_inside(legacy, x, y_legacy, z)
