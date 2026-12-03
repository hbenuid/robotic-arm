"""base_tower - the base's tower, printed apart from the base (parametric build123d, lib/base/body.py
build_base_tower): the base cut across at the motor plate's top (lib/base/params.py TowerSplitParams), everything over
the cut - the walls from the plate up to the cap, the D's sides out to the joint face, the cap.

The cap holds the base_yaw bearing bore (the 6806-2RS pair) in its boss, the thrust bearing's groove and seat ring on
top (j1_coupler turns on it); the inside under the cap a prism off the axis (TowerParams.inside) with a 45 degree chamfer
up into the cap's underside (TowerParams.cap_chamfer), the corners at the joint face sloped. It stands on the base's
plate and on the band under it, held by 7 M4 SHCS (base_tower_bolts) down from counterbores in the cap's top face
through its walls into M4 nuts pressed into the base from under the band (base_tower_nuts); their holes are the
measured upright snug, so the bolts line the two prints up. Every number: lib/base/params.py (BaseConfig: TowerParams,
TowerSplitParams). Frame: the base's part frame (origin on the base_yaw axis, +Y up it). Prints on its cut face, the
cap up.

In the arm: x1 (base_tower#1, a mount on base#1 at identity - lib/mounts.py BASE_TOWER_MOUNTS).

No SolidWorks export and NO reference file (lib/reference.py NO_REFERENCE): designed here, its own test locks its
numbers - tests/base/test_tower.py.
"""
import pathlib

from cad import step

from lib.base import DEFAULT
from lib.base.body import build_base_tower
from lib.datum import IDENTITY

NAME = pathlib.Path(__file__).stem
REFERENCE = None              # no reference file: tests/base/test_tower.py holds its numbers
CONVERTED = True
LOCAL_FROM_REF = IDENTITY     # modelled in the base's part frame


@step(out="base_tower.step")
def base_tower():
    """The tower in the base's part frame; the assembly owns placement."""
    part = build_base_tower(DEFAULT)
    part.label = NAME
    return part


if __name__ == "__main__":
    base_tower()   # build: writes the sibling base_tower.step
