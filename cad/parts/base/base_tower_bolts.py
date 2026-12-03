"""base_tower_bolts - purchased (COTS) part: the 7 M4 socket head cap screws (ISO 4762) that hold the base's tower
(base_tower) on the base (base).

In the arm (lib/mounts.py BASE_TOWER_MOUNTS, hosted on base_tower#1): the heads in the counterbores in the cap's top
face, the shanks down through the tower's walls and the cut into the M4 nuts pressed into the base from under the band
(base_tower_nuts), the tips flush with the nuts' undersides. Turned from above, the tower on. Length:
lib/base/params.py TowerSplitParams.bolt_len.

No catalog model (none adopted), no SolidWorks export and NO reference file: a pattern part with no reference
(lib/reference.py NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py shcs(): no thread, the head's hex
socket) and tests/base/test_tower.py locks its numbers. Frame: axis on Z, the heads' bearing faces on z=0, the heads in
-Z and the shanks in +Z; the seven at lib/base/layout.py tower_bolt_points() as (x, y) = the base's (x, z) - the mount
turns +Z down the base's -Y.
"""
import pathlib

from cad import step

from lib.base import DEFAULT, tower_bolt_points
from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import shcs
from lib.params import BASE_TOWER_BOLTS_MASS_G

SPLIT = DEFAULT.split
POINTS = tower_bolt_points(DEFAULT)

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = BASE_TOWER_BOLTS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SPLIT.bolt.d:g} x {SPLIT.bolt_len:g} socket head cap screw (ISO 4762)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = "the base's tower down onto the base, into the M4 nuts pressed into the base from under its band (base_tower_nuts)"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The seven plain screws: the geometry until a vendor model exists."""
    return pattern([shcs(SPLIT.bolt, SPLIT.bolt_len, (x, z)) for x, z, _deg in POINTS])


@step(out="base_tower_bolts.step")
def base_tower_bolts():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    base_tower_bolts()   # build: writes the sibling base_tower_bolts.step
