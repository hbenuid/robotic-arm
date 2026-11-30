"""gripper_rack_nuts - purchased (COTS) part: the 2 M3 hex nuts (ISO 4032) in one jaw's bosses, for its rack's screws
(gripper_rack_screws).

Each in its boss's hex pocket (JawParams nut_af across flats, its flats along x - they hold it from turning), its
bearing face on the pocket's floor (JawParams.t over the arm's face) where the screw pulls it. Push them in from the
bosses' ends before the jaw goes under the base.

In the arm: x2 in the gripper module (assemblies/gripper.py, roles a and b - each jaw's body: jaw_a_link / jaw_b_link).

No catalog model, no SolidWorks export and NO reference file: a pattern part with no reference (lib/reference.py
NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py hex_nut()) and tests/gripper/test_fasteners.py locks its
numbers. Frame: its rack screws' (gripper_rack_screws: the rack's own, the jaw's too), each nut's bearing face on z=0,
the nut in +Z, a corner along x; the module's row puts the bearing faces on the pockets' floors (lib/gripper/layout.py
rows()).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import hex_nut
from lib.gripper import DEFAULT as GRIPPER
from lib.gripper.layout import rack_screw_points
from lib.params import GRIPPER_RACK_NUTS_MASS_G

NUT = GRIPPER.fasteners.nut
POINTS = tuple(rack_screw_points(GRIPPER))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_RACK_NUTS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{NUT.d:g} hex nut (ISO 4032)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern: one jaw's)
PURCHASE_NOTE = "in the jaws' bosses, for the racks' screws: pushed into the hex pockets"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The two plain nuts, a corner along x (as the pockets): the geometry until a vendor model exists."""
    return pattern(hex_nut(NUT, 0.0, xy) for xy in POINTS)


@step(out="gripper_rack_nuts.step")
def gripper_rack_nuts():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_rack_nuts()   # build: writes the sibling gripper_rack_nuts.step
