"""wrist_back_panel - the wrist frame's removable back panel (the forearm roll frame's, one joint further out): a plate
standing proud of wrist_link's slanted rear over the tower, over a step and the shaft's bay bored through the rear - lift
it off and the wrist roll shaft and its clamp nuts are open to reach, and the shaft goes in or out along the roll axis.
A plate lifted off the step, the room behind it closed by a skirt, its outer outline chamfered so the frame's outline
chamfer runs on out; held by 4 magnet pairs (wrist_back_magnets: one disc in a pocket in the frame's step, one in a
pocket in a post under the plate), no locating rim; a keyhole from the roll axis out through its edge toward the
motor lets the cables straight out of the rotor's bore (lib/wrist/roll.py cable_keyhole), a notch clears the MKS board's
near side plug where one reaches under it. A grill of straight slots is cut through it over
the bay - the turning shaft shows behind it (lib/wrist/roll.py back_grill).

Designed here, no reference: tests/wrist/test_back_panel.py holds its numbers (lib/wrist/roll.py build_back_panel(cfg),
every number lib/wrist/params.py WristBackPanelParams, in the drive's MODULE frame at its station -
assemblies/wrist_roll_drive.py places it at 0). PETG, printed outer face down. In the arm: x1, inside wrist_roll_drive#1 -
wrist_pitch_link (the stator).
"""
import pathlib

from cad import step

from lib.wrist import DEFAULT, WristConfig
from lib.wrist.roll import build_back_panel

NAME = pathlib.Path(__file__).stem
ACCENT = True                 # the accent colour, lib/style.py: a cover
REFERENCE = None
CONVERTED = True


def build(cfg: WristConfig = DEFAULT):
    return build_back_panel(cfg)


@step(out="wrist_back_panel.step")
def wrist_back_panel():
    """The part in the module frame at its station (the module owns placement)."""
    part = build()
    part.label = NAME
    return part


if __name__ == "__main__":
    wrist_back_panel()   # build: writes the sibling wrist_back_panel.step
