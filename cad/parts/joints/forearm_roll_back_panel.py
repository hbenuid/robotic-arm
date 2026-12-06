"""forearm_roll_back_panel - the forearm roll frame's removable back panel: a plate standing proud of the frame's
slanted rear face (the rear line) over a step cut across the face's full width, from the tower's top down to just under
the shaft's bay - it covers the bay alone; lift it off and the roll shaft and its clamp nuts are open to reach. A plate lifted off the step, the room behind it closed by a skirt - its sides the frame's side faces carried
on, its top end and corners the tower's facets, its outer outline chamfered -, clear of the turning shaft, held by 4
magnet pairs (roll_back_magnets: one disc in a pocket in the frame's step, one in a pocket in a post under the plate),
no locating rim. A grill of straight slots up the face is cut through it over the bay, inside its bore - the turning
shaft shows behind it (lib/forearm/roll.py back_grill). A keyhole lets the cables out (lib/forearm/roll.py
back_keyhole): cable_w wide, its round end on the roll axis, down out through its bottom edge - they leave the rotor's
bore straight back and turn down in it, and the panel lifts off over them still plugged in.

Designed here, no reference: tests/forearm/test_roll_back_panel.py holds its numbers (lib/forearm/roll.py
build_back_panel(cfg), every number lib/forearm/params.py BackPanelParams, in the drive's MODULE frame at its station -
assemblies/forearm_roll_drive.py places it at 0). PETG, printed outer face down. In the arm: x1, inside
forearm_roll_drive#1 - elbow_link (the stator).
"""
import pathlib

from cad import step

from lib.forearm import DEFAULT, ForearmConfig
from lib.forearm.roll import build_back_panel

NAME = pathlib.Path(__file__).stem
ACCENT = True                 # the accent colour, lib/style.py: a cover
REFERENCE = None
CONVERTED = True


def build(cfg: ForearmConfig = DEFAULT):
    return build_back_panel(cfg)


@step(out="forearm_roll_back_panel.step")
def forearm_roll_back_panel():
    """The part in the module frame at its station (the module owns placement)."""
    part = build()
    part.label = NAME
    return part


if __name__ == "__main__":
    forearm_roll_back_panel()   # build: writes the sibling forearm_roll_back_panel.step
