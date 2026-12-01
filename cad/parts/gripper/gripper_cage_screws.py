"""gripper_cage_screws - purchased (COTS) part: the 4 M3 socket head cap screws (ISO 4762) that hold the gripper's cage on
gripper_j3_connector's plate.

Each from the connector's pulley side - its head flush in a counterbore there (ConnectorParams cage_head_*) - through
the connector into the nut in the cage back plate's slot (gripper_cage_nuts), pulled to the slot's connector side; the
tip just short of the nut's far face (FastenerParams.cage_len: a longer one would reach the servo's back). The servo sits
right over them, so they go in from the connector's side only: the cage goes onto the connector on the bench, before
the connector goes onto the wrist roll pulley's face (which then covers the heads).

In the arm: x1 in the gripper module (assemblies/gripper.py - its base body: wrist_roll_link). Length (under the head):
lib/gripper/params.py FastenerParams.cage_len.

No catalog model, no SolidWorks export and NO reference file: a pattern part with no reference (lib/reference.py
NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py shcs()) and tests/gripper/test_fasteners.py locks its
numbers. Frame: axis on Z, the heads' bearing face on z=0, the heads in -Z, the shanks in +Z; the four on the
connector's holes as the module has them, the row turning the pattern over about x (lib/gripper/layout.py
cage_screw_points(): the base's y mirrored).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import shcs
from lib.gripper import DEFAULT as GRIPPER
from lib.gripper.layout import cage_screw_points
from lib.params import GRIPPER_CAGE_SCREWS_MASS_G

SCREW = GRIPPER.fasteners.screw
LENGTH = GRIPPER.fasteners.cage_len
POINTS = tuple(cage_screw_points(GRIPPER))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_CAGE_SCREWS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SCREW.d:g} x {LENGTH:g} socket head cap screw (ISO 4762)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = ("the cage onto gripper_j3_connector, on the bench: heads in the counterbores in the connector's pulley "
                 "side, into the nuts in the cage's back plate")
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The four plain screws: the geometry until a vendor model exists."""
    return pattern(shcs(SCREW, LENGTH, xy) for xy in POINTS)


@step(out="gripper_cage_screws.step")
def gripper_cage_screws():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_cage_screws()   # build: writes the sibling gripper_cage_screws.step
