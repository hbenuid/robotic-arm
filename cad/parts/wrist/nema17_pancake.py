"""nema17_pancake - purchased (COTS) part; source of truth is vendor/nema17_pancake.step.

NEMA 17 pancake stepper. The SolidWorks model is a 7-part sub-assembly of the motor's
internals (stator, rotor, plates, connector, 2x 625ZZ, 4x M3); tools/reference/extract_placements.py
flattens it into vendor/nema17_pancake.step (11 solids) in the sub-assembly's own frame.

SolidWorks product: 'nema17_pancake'
Source export:      (extracted from the full-assembly STEP)
Reference: mm units, 11 solid(s), volume 33013.8 mm^3,
           bbox size (41.5, 47, 43) mm, bbox min (-20.75, -13.591, 12.659) mm.
In the arm: x1 (nema17_pancake#1).

COTS convention (parts/_templates/cots.py): nema17_pancake() returns the vendor STEP when present,
else the parametric envelope below - both in the SolidWorks frame placements.json assumes.
"""
import pathlib

import build123d as bd
from cad import step

from lib.cots import hybrid
from lib.datum import IDENTITY
from lib.params import PANCAKE_BODY_D, PANCAKE_BODY_H, PANCAKE_BODY_W, PANCAKE_MASS_G

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = PANCAKE_MASS_G   # [ESTIMATE] see lib/params.py
PURCHASE_SPEC = "NEMA 17 pancake stepper, 42 x 42 x 23 mm body, 0.8 A, 0.16 N.m, 1.8 deg (42?DB0012NY on its label)"
PURCHASE_QTY = 1    # pieces per occurrence
PURCHASE_NOTE = ("the arm's own, read off its label (one letter of the model worn away: 42?DB0012NY 24B Q1): 4.2 ohm, "
                 "4.3 mH, leads black A+ / green A- / red B+ / blue B-; its MKS board's working current (0x83) is its "
                 "0.8 A, not the board's 1600 mA default; MASS_G stays an estimate until it is weighed")
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
# Rigid transform vendor-file frame -> the SolidWorks frame placements.json assumes (identity while
# vendor/<name>.step is the SolidWorks re-export; set it after swapping in a step.parts model).
VENDOR_TO_REF = IDENTITY


def _envelope():
    """Parametric stand-in used only when the vendor STEP is missing."""
    # Envelope: body box from lib.params at the reference bounding box.
    return bd.Box(PANCAKE_BODY_W, PANCAKE_BODY_D, PANCAKE_BODY_H, align=(bd.Align.MIN, bd.Align.MIN, bd.Align.MIN)).moved(bd.Location((-20.75, -13.591, 12.659)))


@step(out="nema17_pancake.step")
def nema17_pancake():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    nema17_pancake()   # build: writes the sibling nema17_pancake.step
