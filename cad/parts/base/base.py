"""base - the arm's foot and the base_yaw housing (parametric build123d, lib/base/body.py build_base(cfg), in the
SolidWorks part frame - origin on the base_yaw axis, +Y up it, the bottom face at y = -100.9, the round half on -X).

A D-shaped wall (r 53.34 round half, straight sides to the flat +X end, 5 thick) from the bottom face up to a 5 mm
motor plate at y -44.9..-39.9; above the plate the round half and the sides' stubs carry on up to the cap, open over
the plate on the +X side (the base_yaw belt's room). The cap: a 45 degree chamfer under it, the bearing bore on the
axis (the upper seat from the seat ring's top, the lip, the lower seat through a Ø63.47 boss - DEFAULT: Ø42.2 / Ø37.65
/ Ø42.2 for the 6806-2RS pair, the wrist's; LEGACY: Ø42.4 / Ø31.73 / Ø43.4), an annular groove round the raised seat
ring for the base_yaw thrust bearing j1_coupler turns on (DEFAULT: the ring Ø64.8 inside the bearing's Ø65 bore;
LEGACY: Ø65.1). The plate: a central opening that runs out to the
wall on the -X side, a curved slot on +X, and the 48 mm base_yaw motor's seat on its underside (4 holes on the NEMA 17
square, the pilot window, the belt slot toward the axis, a U rim round the motor's face; lib/mounts.py places
nema17_48mm#1 on it). A cable notch through the +X end at the bottom. Every number: lib/base/params.py (BaseConfig;
measured on the reference 2026-09-25).

What DEFAULT builds: its motor plate, and everything under it, sits nearer the cap - the base_yaw belt rose with the
120T's plain hub gone (lib/base/params.py YAW_BELT_Y) and the plate keeps the SolidWorks height under the belt; its
bottom face (the mounting face, lib/datum.py BASE_BOTTOM_Y) sits BOARD_CLEAR under the base_yaw motor's board, which
hung 6.1 below the SolidWorks one. It ends at the joint face x = split_x
(JointParams), just past the round, in two posts inside the side walls, from the bottom face up to the plate's neck:
the lobe beyond it is gone, the motor sits in base_motor_mount - the base's D carried on to a round end, its foot round
it - bolted to the posts by 4x M4 through its own posts into the M4 nuts pressed into the base's (hex pockets from the
posts' back faces, a corner up); a tapered key on each of its posts' joint faces goes into a pocket in the mount's
(KeyParams), which lines the two up. The window between the posts is the mount's inside: the cables come through it into
the base (their way out of the base: docs/open_issues.md). A band of upright slits runs through the walls under the
plate, the mount's too (SlitParams: round the round half and along the sides, none at the posts). The base keeps the
tower, the plate's neck - solid, without the curved slot (PlateParams.arc_slot) -, and the D walls up to the joint face.
Its walls are j1_coupler's cone carried on down (ShellParams.r / draft: flush under the coupler's rim, leaning out
at BASE_DRAFT, 10.8 degrees, going down; the SolidWorks Ø106.7 stood under the coupler's Ø116), the inside leaning with
them, the cap a full disc; at the table a Ø200 foot (FootParams): a flange, a straight chamfer up the wall, 6 screw
holes through the flange with spot-faces in the chamfer, for fixing the base down (the stretched arm's centre of mass
is 131 mm off the axis). Over the plate the tower is stiffened (TowerParams, CAP_CLEAR): the cap thickened down to the
running gap over the 120T, the D's sides carried on up to the cap out to the joint face (the end between them open
for the belt), the inside a prism from the plate's top up to the cap - chamfered at 45 degrees into the cap's
underside -, and the corners at the joint face sloped down from the cap's octagon.

DEFAULT prints in two parts (TowerSplitParams): this part is everything under the cut at the plate's top - the foot,
the walls, the plate and under it a 45 degree band all round from one joint post to the other, the ledge the tower
stands on -; the tower over it is base_tower, held down by 7 M4 (base_tower_bolts) into nuts pressed up into hex
pockets in the band (base_tower_nuts). The plate inside the band is cut away along its slope up to the joint posts'
back faces, where its last post_t runs on across the end - the tie bar - over a frame between the posts (as deep as
they are, 12) round the window into the mount. The base_yaw home sensor is modelled but not placed (YawHomeParams):
the plate has no holes for its bracket. Prints foot down.

SolidWorks product: 'base of robot arm 62126'
Source export:      step/base of robot arm 62126.STEP
Reference: mm units, 1 solid(s), volume 286169.1 mm^3,
           bbox size (168.178, 95.807, 106.679) mm, bbox min (-53.339, -100.9, -53.339) mm.
In the arm: x1 (base#1).

Conversion: build_base(LEGACY) reproduces the reference (REFERENCE_BUILD - tests/test_reference_match.py); the
model builds DEFAULT (tests/base/ lock what DEFAULT changes).
"""
import pathlib

from cad import step

from lib.base import DEFAULT, LEGACY
from lib.base.body import build_base
from lib.datum import IDENTITY

NAME = pathlib.Path(__file__).stem
REFERENCE = NAME              # reference/solidworks/<NAME>.step
CONVERTED = True
LOCAL_FROM_REF = IDENTITY     # modelled in the SolidWorks part frame


def REFERENCE_BUILD():
    """The configuration that reproduces the SolidWorks part (the reference-match lock)."""
    return build_base(LEGACY)


@step(out="base.step")
def base():
    """The base at its local origin (the base_yaw axis); the assembly owns placement."""
    part = build_base(DEFAULT)
    part.label = NAME
    return part


if __name__ == "__main__":
    base()   # build: writes the sibling base.step
