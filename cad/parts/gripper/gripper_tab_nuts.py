"""gripper_tab_nuts - purchased (COTS) part: the 4 M3 hex nuts (ISO 4032) in the gripper base's posts, for the tab screws
(gripper_tab_screws).

Each in its post's nut trap (BaseParams nut_y / nut_z / nut_x: a slot from the post's outer face, its flats across y),
pulled up to the trap's top by its screw. Slide them in from the posts' outer faces before the tabs go on. The
modelled nut's sharp corners reach 0.075 past the traps' ends (tests/gripper/test_module.py BUDGET): a real nut's
corners are chamfered.

In the arm: x1 in the gripper module (assemblies/gripper.py - its base body: wrist_roll_link).

No catalog model, no SolidWorks export and NO reference file: a pattern part with no reference (lib/reference.py
NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py hex_nut()) and tests/gripper/test_fasteners.py locks its
numbers. Frame: its screws' (gripper_tab_screws), each nut's bearing face on z=0, the nut in +Z, a corner along x; the
module's row puts the bearing faces on the traps' tops (lib/gripper/layout.py rows()).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import hex_nut
from lib.gripper import DEFAULT as GRIPPER
from lib.gripper.layout import tab_screw_points
from lib.params import GRIPPER_TAB_NUTS_MASS_G

NUT = GRIPPER.fasteners.nut
POINTS = tuple(tab_screw_points(GRIPPER))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_TAB_NUTS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{NUT.d:g} hex nut (ISO 4032)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = "in the base's posts, for the tab screws: slid into the traps from the posts' outer faces"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The four plain nuts, a corner along x (their flats across the traps): the geometry until a vendor model exists."""
    return pattern(hex_nut(NUT, 0.0, xy) for xy in POINTS)


@step(out="gripper_tab_nuts.step")
def gripper_tab_nuts():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_tab_nuts()   # build: writes the sibling gripper_tab_nuts.step
