"""base_tower_nuts - purchased (COTS) part: the 7 M4 hex nuts (ISO 4032) the tower's bolts (base_tower_bolts) run into,
in the base (base).

In the arm (lib/mounts.py BASE_TOWER_MOUNTS, hosted on base_tower_bolts#1): each nut home in its hex pocket in the base,
pressed up into it from under the band (lib/base/params.py TowerSplitParams.nut_pocket_af: a press, so they stay when
the tower is off), its bearing face on the pocket's roof, a flat toward the axis; the bolts' tips flush with their
undersides.

No catalog model (none adopted), no SolidWorks export and NO reference file: a pattern part with no reference
(lib/reference.py NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py hex_nut(): no thread, the bore at the
nominal diameter) and tests/base/test_tower.py locks its numbers. Frame: axis on Z, the nuts' bearing faces on z=0,
standing in +Z; the seven at lib/base/layout.py tower_bolt_points() as (x, y) = the base's (x, z), each a flat across
its point's outward normal.
"""
import math
import pathlib

from cad import step

from lib.base import DEFAULT, tower_bolt_points
from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import hex_nut
from lib.params import BASE_TOWER_NUTS_MASS_G

SPLIT = DEFAULT.split
POINTS = tower_bolt_points(DEFAULT)

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = BASE_TOWER_NUTS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SPLIT.nut.d:g} hex nut (ISO 4032)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = "pressed up into the hex pockets under the base's band from below, before the tower goes on"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The seven plain nuts, a flat across each one's outward normal as its pocket holds it: the geometry until a
    vendor model exists."""
    return pattern([hex_nut(SPLIT.nut, math.radians(deg + 30.0), (x, z)) for x, z, deg in POINTS])


@step(out="base_tower_nuts.step")
def base_tower_nuts():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    base_tower_nuts()   # build: writes the sibling base_tower_nuts.step
