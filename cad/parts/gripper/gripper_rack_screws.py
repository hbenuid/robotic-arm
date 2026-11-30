"""gripper_rack_screws - purchased (COTS) part: the 2 M3 socket head cap screws (ISO 4762) that clamp one rack onto its
jaw.

Each up from the rack bar's counterbore (RackParams head_r / head_z: PapaBravo's, its head head_h - head_z proud of the
bar, over nothing at any travel) through the split post - which it clamps in the base's slot - and the jaw's arm into the
nut on its boss pocket's floor (gripper_rack_nuts), the tip past the nut (FastenerParams.rack_len). Put in before the
gripper goes together: the rack on the plate, the jaw under it, the nuts in the bosses.

In the arm: x2 in the gripper module (assemblies/gripper.py, roles a and b - each jaw's body with its rack and jaw:
jaw_a_link / jaw_b_link). Length (under the head): lib/gripper/params.py FastenerParams.rack_len.

No catalog model (the catalog has single fasteners only, vendor/README.md), no SolidWorks export and NO reference
file: a pattern part with no reference (lib/reference.py NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py
shcs(): no thread, the head's hex socket) and tests/gripper/test_fasteners.py locks its numbers. Frame: the rack's own
(lib/gripper/params.py RackParams), the heads' bearing face on z=0 - the counterbores' floor is head_z higher in it: the
module's row (lib/gripper/layout.py rows()) puts it there -, the heads in -Z, the shanks in +Z (toward the posts' tips);
the two on the posts' holes (lib/gripper/layout.py rack_screw_points()).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import shcs
from lib.gripper import DEFAULT as GRIPPER
from lib.gripper.layout import rack_screw_points
from lib.params import GRIPPER_RACK_SCREWS_MASS_G

SCREW = GRIPPER.fasteners.screw
LENGTH = GRIPPER.fasteners.rack_len
POINTS = tuple(rack_screw_points(GRIPPER))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_RACK_SCREWS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SCREW.d:g} x {LENGTH:g} socket head cap screw (ISO 4762)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern: one rack's)
PURCHASE_NOTE = ("each rack onto its jaw: heads in the rack bar's counterbores, through its split posts (in the base's "
                 "slots) and the jaw's arm into the nuts in its bosses")
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The two plain screws: the geometry until a vendor model exists."""
    return pattern(shcs(SCREW, LENGTH, xy) for xy in POINTS)


@step(out="gripper_rack_screws.step")
def gripper_rack_screws():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_rack_screws()   # build: writes the sibling gripper_rack_screws.step
