"""gripper_horn_screw - purchased (COTS) part: the MG996R's own horn screw (an M3 pan head, ISO 7045), which holds the
gripper's pinion on the servo's spline.

Its head flush in the pinion's recess (PinionParams head_r / head_z: the head's k), through the pinion into the
spline's thread (the vendor servo model has none: tests/gripper/test_module.py BUDGET). It comes in the servo's bag -
nothing to buy -, its length an estimate (FastenerParams.horn_len; docs/open_issues.md).

In the arm: x1 in the gripper module (assemblies/gripper.py - its base body with the pinion: wrist_roll_link).

No catalog model, no SolidWorks export and NO reference file: a part with no reference (lib/reference.py NO_REFERENCE) -
its envelope IS the geometry (lib/fasteners.py pan_screw(): no thread, the head's cross recess) and
tests/gripper/test_fasteners.py locks its numbers. Frame: axis on Z, the head's bearing face on z=0, the head in -Z, the
shank in +Z (the pinion's frame, lib/gripper/params.py PinionParams, head_z further along: the module's row).
"""
import pathlib

from cad import step

from lib.cots import hybrid
from lib.datum import IDENTITY
from lib.fasteners import pan_screw
from lib.gripper import DEFAULT as GRIPPER
from lib.params import GRIPPER_HORN_SCREW_MASS_G

SCREW = GRIPPER.fasteners.horn
LENGTH = GRIPPER.fasteners.horn_len

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_HORN_SCREW_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SCREW.d:g} x {LENGTH:g} pan head screw (ISO 7045) - the MG996R's horn screw"
PURCHASE_QTY = 1    # pieces per occurrence
PURCHASE_NOTE = "comes with the MG996R (its horn screw) - nothing to buy; its length an estimate"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The plain screw: the geometry until a vendor model exists."""
    return pan_screw(SCREW, LENGTH)


@step(out="gripper_horn_screw.step")
def gripper_horn_screw():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_horn_screw()   # build: writes the sibling gripper_horn_screw.step
