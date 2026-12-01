"""wrist_roll_clamp_screws - purchased (COTS) part: the wrist roll rotor's 4 M4 socket head cap screws (ISO 4762).
From behind - the heads flush in counterbores in the wrist roll shaft's rear end (wrist_roll_shaft; in wrist_link's bay,
the back panel off) - through the shaft, both 6806 inner rings and the pulley (wrist_roll_pulley) into the nuts pressed
into gripper_j3_connector's gripper face (wrist_roll_clamp_nuts): the shaft, the pulley and the connector one block, the
gripper on it (the forearm roll's through M4s, one joint further out). The gripper goes on before them: its cage is
bolted to the connector first, on the bench.
In the arm: x1, in wrist_roll_drive (its row in assemblies/wrist_roll_drive.py, the rotor - wrist_roll_link): the heads
on the counterbores' floor (z_clamp_head), clamp_head_clear inside the shaft's rear face, the tips 2 pitches past the
nuts (z_clamp_tip, 0.15 under the connector's gripper face). Length (under the head): WristRollParams.clamp_screw_len.
No catalog model (the catalog has single fasteners only, vendor/README.md), no SolidWorks export and NO reference
file: a pattern part with no reference (lib/reference.py NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py
shcs(): no thread, the head's hex socket) and tests/wrist/test_roll_screws.py locks its numbers. Frame: axis on Z, the
heads' bearing face on z=0 (the heads in -Z, toward the shaft's rear), the shanks in +Z; the four on the rotor's circle
(lib/wrist/layout.py clamp_points(), as the module has them: the row is a translation).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import shcs
from lib.params import WRIST_ROLL_CLAMP_SCREWS_MASS_G
from lib.wrist import DEFAULT as WRIST
from lib.wrist.layout import clamp_points

SCREW = WRIST.roll.clamp_screw
LENGTH = WRIST.roll.clamp_screw_len
POINTS = tuple(clamp_points(WRIST))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = WRIST_ROLL_CLAMP_SCREWS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SCREW.d:g} x {LENGTH:g} socket head cap screw (ISO 4762)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = ("the wrist roll rotor and the gripper: from behind, heads in the shaft's rear end, through both 6806s "
                 "and the pulley into the nuts in the gripper's connector")
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The four plain screws: the geometry until a vendor model exists."""
    return pattern(shcs(SCREW, LENGTH, xy) for xy in POINTS)


@step(out="wrist_roll_clamp_screws.step")
def wrist_roll_clamp_screws():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    wrist_roll_clamp_screws()   # build: writes the sibling wrist_roll_clamp_screws.step
