"""gripper_cage_nuts - purchased (COTS) part: the 4 M3 hex nuts (ISO 4032) in the gripper cage's back plate, for its screws
onto the connector (gripper_cage_screws).

Each in its slot through the back plate's middle (CageParams nut_af / nut_h, from the nearest free edge: the -x pair's
along x, the +x pair's across - lib/gripper/body.py build_cage), pulled by its screw to the slot's connector side. Slide
them in from the back plate's edges before the cage goes on.

In the arm: x1 in the gripper module (assemblies/gripper.py - its base body: wrist_roll_link).

No catalog model, no SolidWorks export and NO reference file: a pattern part with no reference (lib/reference.py
NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py hex_nut()) and tests/gripper/test_fasteners.py locks its
numbers. Frame: its screws' (gripper_cage_screws), each nut's bearing face on z=0, the nut in +Z, turned as its slot holds
it (lib/gripper/layout.py cage_nut_turns()); the module's row puts the bearing faces on the slots' connector side
(lib/gripper/layout.py rows()).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import hex_nut
from lib.gripper import DEFAULT as GRIPPER
from lib.gripper.layout import cage_nut_turns, cage_screw_points
from lib.params import GRIPPER_CAGE_NUTS_MASS_G

NUT = GRIPPER.fasteners.nut
POINTS = tuple(cage_screw_points(GRIPPER))
TURNS = tuple(cage_nut_turns(GRIPPER))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_CAGE_NUTS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{NUT.d:g} hex nut (ISO 4032)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = "in the cage's back plate, for its screws onto the connector: slid into the slots from the plate's edges"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The four plain nuts, each turned as its slot: the geometry until a vendor model exists."""
    return pattern(hex_nut(NUT, turn, xy) for xy, turn in zip(POINTS, TURNS, strict=True))


@step(out="gripper_cage_nuts.step")
def gripper_cage_nuts():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_cage_nuts()   # build: writes the sibling gripper_cage_nuts.step
