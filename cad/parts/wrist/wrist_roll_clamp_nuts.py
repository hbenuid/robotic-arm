"""wrist_roll_clamp_nuts - purchased (COTS) part: the wrist roll rotor's 4 M4 hex nuts (ISO 4032), in the gripper's connector.

The rotor's M4s (wrist_roll_clamp_screws) run into them from the shaft's rear end. Each is pressed into its pocket in
gripper_j3_connector's gripper face (lib/wrist/layout.py clamp_nut_pocket: a closed hex open on that face, a flat toward
the bore - its flats hold it from turning), turned as its pocket (lib/geom.py flat_toward_axis), its bearing face on the
pocket's floor (nut_floor over the pulley's face), 2 pitches short of the screw's tip. Press them in on the bench before
the cage goes onto the connector (its back plate then covers them).

In the arm: x1, in wrist_roll_drive (its row in assemblies/wrist_roll_drive.py, the rotor - wrist_roll_link).

No catalog model, no SolidWorks export and NO reference file: a pattern part with no reference (lib/reference.py
NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py hex_nut()) and tests/wrist/test_roll_screws.py locks its
numbers. Frame: axis on Z, each nut's bearing face on z=0 (toward the screw's head), its far face at z = h, a flat
toward the axis; the four on the rotor's circle (lib/wrist/layout.py clamp_points(), as the module has them: the row is
a translation).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import hex_nut
from lib.geom import flat_toward_axis
from lib.params import WRIST_ROLL_CLAMP_NUTS_MASS_G
from lib.wrist import DEFAULT as WRIST
from lib.wrist.layout import clamp_points

NUT = WRIST.roll.nut
POINTS = tuple(clamp_points(WRIST))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = WRIST_ROLL_CLAMP_NUTS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{NUT.d:g} hex nut (ISO 4032)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = "in the gripper's connector, for the wrist roll rotor's M4s: pressed into the pockets in its gripper face"
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The four plain nuts, a flat toward the axis as their pockets: the geometry until a vendor model exists."""
    return pattern(hex_nut(NUT, flat_toward_axis(x, y), (x, y)) for x, y in POINTS)


@step(out="wrist_roll_clamp_nuts.step")
def wrist_roll_clamp_nuts():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    wrist_roll_clamp_nuts()   # build: writes the sibling wrist_roll_clamp_nuts.step
