"""mks_servo57d_76mm - purchased (COTS) part; source of truth is vendor/mks_servo57d_76mm.step.

MKS SERVO57D closed-loop stepper as MKS sells it finished: a NEMA 23 with a 76 mm body, the SERVO57D board behind
its rear face under a 56.4 square cover - one part, the motor and its board together (unlike the NEMA 17 kits, split
into parts/joints/nema17_40mm + mks_servo42d). Modelled, not placed: a stronger motor to have at hand, the NEMA 23
that docs/open_issues.md names for the shoulder's torque. The vendor file is MKS's own model, trimmed and re-framed
by tools/reference/trim_mks_servo57d.py: the motor, its 1 mm rear plate, the cover, and of the board only the PCB and
what shows through the cover - the two screw-terminal blocks (+-X), the 4-pin header (-Y), the three buttons, the
DIP switch and the display (+Y); the rest of the board is sealed under the cover.

Frame: like the kit motors - the mounting face z=0, the body and the board in -Z (the rear face at
-MKS_SERVO57D_BODY_LEN, the cover face MKS_SERVO57D_STACK behind it), the Ø38 x 1.8 pilot and the Ø8 shaft +Z, its
D-flat +Y, the shaft's axis on Z. The square and its four Ø5 holes (47.4 square) sit MKS_SERVO57D_BODY_OFFSET off
the axis, as in the export. Interface values: lib/motors.py MKS_SERVO57D_*.

Source export:      "3D Model of 57D (57-76mm) Finished Motor.STEP" (lib.reference.MKS57_EXPORT_NAME: MKS's GitHub)
Reference: mm units, 16 solid(s), bbox size (56.4, 56.4, 116.7) mm, bbox min (-28.257, -28.255, -91.3) mm.
In the arm: not placed (UNPLACED).

COTS convention (parts/_templates/cots.py): mks_servo57d_76mm() returns the vendor STEP when present,
else the parametric envelope below - both in the frame above.
"""
import pathlib

import build123d as bd
from cad import step

from lib.cots import hybrid
from lib.datum import IDENTITY
from lib.geom import cylinder, single_solid
from lib.params import (
    MKS_SERVO57D_BODY_LEN,
    MKS_SERVO57D_BODY_OFFSET,
    MKS_SERVO57D_MASS_G,
    MKS_SERVO57D_PILOT_DIA,
    MKS_SERVO57D_PILOT_H,
    MKS_SERVO57D_SHAFT_DIA,
    MKS_SERVO57D_SHAFT_LEN,
    MKS_SERVO57D_STACK,
    MKS_SERVO57D_W,
    NUDGE,
)

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = MKS_SERVO57D_MASS_G   # [ESTIMATE] see lib/motors.py
PURCHASE_SPEC = "MKS SERVO57D_CAN closed-loop stepper, the 57-76mm finished motor (NEMA 23 x 76 mm, Ø8 D-shaft, board + cover fitted)"
PURCHASE_QTY = 1    # pieces per occurrence: one finished motor
PURCHASE_NOTE = "the CAN version, like the arm's SERVO42D boards (software/control); confirm the shaft and the mass on the unit in hand"
UNPLACED = ("a NEMA 23 to have at hand - no joint is designed for it yet (the shoulder's torque row in docs/open_issues.md "
            "names one); a joint built round it places it")
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
# Rigid transform vendor-file frame -> the part frame (identity: trim_mks_servo57d.py writes the vendor file already
# re-framed; set it after swapping in a differently oriented catalog model).
VENDOR_TO_REF = IDENTITY


def _envelope():
    """Parametric stand-in used only when the vendor STEP is missing: the motor and cover square, the pilot and the
    shaft, at the vendor geometry's bounding box."""
    dx, dy = MKS_SERVO57D_BODY_OFFSET
    body = bd.Pos(dx, dy, 0.0) * bd.Box(MKS_SERVO57D_W, MKS_SERVO57D_W, MKS_SERVO57D_BODY_LEN + MKS_SERVO57D_STACK,
                                        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX))
    pilot = cylinder(MKS_SERVO57D_PILOT_DIA / 2.0, MKS_SERVO57D_PILOT_H + NUDGE, z0=-NUDGE)
    shaft = cylinder(MKS_SERVO57D_SHAFT_DIA / 2.0, MKS_SERVO57D_SHAFT_LEN - MKS_SERVO57D_PILOT_H + NUDGE,
                     z0=MKS_SERVO57D_PILOT_H - NUDGE)
    return single_solid(body + pilot + shaft)


@step(out="mks_servo57d_76mm.step")
def mks_servo57d_76mm():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    mks_servo57d_76mm()   # build: writes the sibling mks_servo57d_76mm.step
