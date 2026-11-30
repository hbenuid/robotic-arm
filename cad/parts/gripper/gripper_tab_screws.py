"""gripper_tab_screws - purchased (COTS) part: the 4 M3 socket head cap screws (ISO 4762) that clamp the cage's ears and
the MG996R's tabs onto the gripper base's posts.

Each down through an ear (CageParams.ear_t - the clamp itself, too thin for a counterbore: the head sits on it) and a
tab into the post's hole and the nut pulled up to its trap's top (gripper_tab_nuts), the tip past the nut
(FastenerParams.tab_len). A key reaches each head down through the cage's back plate (CageParams.access_dia): the servo
into the cage, the base on its tabs, these screws - then the cage onto the connector.

In the arm: x1 in the gripper module (assemblies/gripper.py - its base body: wrist_roll_link). Length (under the head):
lib/gripper/params.py FastenerParams.tab_len.

No catalog model, no SolidWorks export and NO reference file: a pattern part with no reference (lib/reference.py
NO_REFERENCE) - its envelope IS the geometry (lib/fasteners.py shcs()) and tests/gripper/test_fasteners.py locks its
numbers. Frame: axis on Z, the heads' bearing face on z=0, the heads in -Z, the shanks in +Z; the four on the posts' holes
as the module has them, the row turning the pattern over about x (lib/gripper/layout.py tab_screw_points(): the base's
y mirrored).
"""
import pathlib

from cad import step

from lib.cots import hybrid, pattern
from lib.datum import IDENTITY
from lib.fasteners import shcs
from lib.gripper import DEFAULT as GRIPPER
from lib.gripper.layout import tab_screw_points
from lib.params import GRIPPER_TAB_SCREWS_MASS_G

SCREW = GRIPPER.fasteners.screw
LENGTH = GRIPPER.fasteners.tab_len
POINTS = tuple(tab_screw_points(GRIPPER))

NAME = pathlib.Path(__file__).stem
COTS = True
MASS_G = GRIPPER_TAB_SCREWS_MASS_G   # [ESTIMATE] the modelled steel (lib/params.py)
PURCHASE_SPEC = f"M{SCREW.d:g} x {LENGTH:g} socket head cap screw (ISO 4762)"
PURCHASE_QTY = len(POINTS)   # pieces per occurrence (the whole pattern)
PURCHASE_NOTE = ("the cage's ears and the MG996R's tabs onto the base's posts: a key down through the cage's back plate "
                 "(its access holes), into the nuts in the posts; before the cage goes on")
VENDOR_STEP = pathlib.Path(__file__).resolve().parents[2] / "vendor" / f"{NAME}.step"
VENDOR_TO_REF = IDENTITY


def _envelope():
    """The four plain screws: the geometry until a vendor model exists."""
    return pattern(shcs(SCREW, LENGTH, xy) for xy in POINTS)


@step(out="gripper_tab_screws.step")
def gripper_tab_screws():
    """Vendor geometry if present, else the envelope - always a labelled shape."""
    return hybrid(NAME, VENDOR_STEP, VENDOR_TO_REF, _envelope)


if __name__ == "__main__":
    gripper_tab_screws()   # build: writes the sibling gripper_tab_screws.step
