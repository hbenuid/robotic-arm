"""forearm_roll_block - the forearm roll drive's STATOR - the roll frame (the elbow block), which the elbow's output
flange (elbow_flange, its own part) bolts to, ONE body round the roll motor: seen along the elbow axis an octagon about
it (its flats r 42 off it, round j1_link's round end) hulled up to the TOWER round the roll axis (ELBOW_ROLL_OFFSET above
the elbow axis; seen along the roll axis the forearm flange's octagon, its top corners faceted, and the front face's long
edges faceted 45 deg, straight end to end - front_facet), from its underside (6.0 over j1_link's flat
top: ELBOW_INSET; under it the SPIGOT - an octagon about the elbow axis, spigot_af across flats, spigot_h tall - in the
elbow flange's recess: the elbow 90T bolts up through the flange and the spigot into 4x M4 nuts in hex channels that
open up into the motor's pocket; j3_coupler#1 is retired) to its side (+N) face, closed. The 40 mm kit motor sits on the
elbow axis in the POCKET between the floor and the side wall, open down through the bottom (the motor slides up into it;
its board's side plugs in a groove inside each wall, their cables down out through the bottom) and at the back - under
the back panel the frame's rear drops straight down, the MKS board and its side terminals out past it -, its front wall
the PLATE (the pilot hole and the motor's 4 M3 holes, the screws' heads flush in counterbores - roll_motor_screws; whole
under the pilot hole: the motor + board slide in from behind along the motor's axis), whose face is the frame's one front face, nothing proud of it - the frame prints flat
on it (the roll belt tensioner's spacer is its own part, roll_idler_spacer); the tower carries the 6806 pair back to back
on a 12 mm spacer (the lip) - bearing 1's seat open into the shaft's BAY behind it (bored on through the frame's back),
bearing 2's seat open through the front face (bearing 2's front face on it, 4 mm of
wall inside the facets), the pulley's core turning over it; the rear face stepped for the removable BACK PANEL
(forearm_roll_back_panel, proud of the step, held by magnets in pockets in the step's floor) down to just under the
bay's bore; the bottom trimmed up under the motor, its corners faceted at 45 deg.

NATIVE part (lib/reference.py NATIVE): designed here in build123d (lib/forearm/roll.py build_block(cfg), every number
lib/forearm/params.py RollDriveParams, in the drive's MODULE frame at its stack station - assemblies/forearm_roll_drive.py
places it at 0); its reference is its accepted build, reference/native/forearm_roll_block.step (tools/reference/import_native.py).
PETG. In the arm: x1, inside forearm_roll_drive#1 - elbow_link (the stator rides with the elbow pulley, clamped to it
through the elbow flange).
"""
import pathlib

from cad import step

from lib.datum import IDENTITY
from lib.forearm import DEFAULT, ForearmConfig
from lib.forearm.roll import build_block

NAME = pathlib.Path(__file__).stem
REFERENCE = NAME              # reference/native/<NAME>.step - the accepted build
CONVERTED = True
LOCAL_FROM_REF = IDENTITY
REF_VOL_TOL = 1e-4
REF_BBOX_TOL = 0.02


def build(cfg: ForearmConfig = DEFAULT):
    return build_block(cfg)


@step(out="forearm_roll_block.step")
def forearm_roll_block():
    """The part in the module frame at its stack station (the module owns placement)."""
    part = build()
    part.label = NAME
    return part


if __name__ == "__main__":
    forearm_roll_block()   # build: writes the sibling forearm_roll_block.step
