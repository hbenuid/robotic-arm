"""gripper - the rack & pinion gripper (PapaBravo's "Rack & Pinion Robotic Gripper Jaw", Printables, CC BY 4.0), a
code-driven module like the wrist roll drive; the arm places it through lib/mounts.py MODULE_MOUNTS ("gripper#1" on
wrist_link#1, on the wrist roll's axis R' at gripper_j3_connector's plate).

gripper_j3_connector bolts to the wrist roll pulley's face; the cage (gripper_cage) bolts onto its plate and holds the
MG996R upside down by its tabs on the base's posts (gripper_base), the pinion (gripper_pinion) pressed on its spline
over the base's plate; the two racks (gripper_rack, a and b - b half a turn round the axis) run on the plate between
its ribs and walls, their posts down through its slots into the jaws (gripper_jaw, a and b) under it: the pinion drives
them apart and together. Its fasteners (lib/gripper/params.py FastenerParams), each in a hole, pocket or counterbore
the parts already have: each rack's 2 M3 onto its jaw + their nuts (gripper_rack_screws / _nuts, a and b: they move
with the jaw), the 4 M3 clamping the cage's ears and the servo's tabs onto the posts + their nuts (gripper_tab_screws /
_nuts), the cage's 4 M3 onto the connector's plate + their nuts (gripper_cage_screws / _nuts) and the servo's horn screw
holding the pinion (gripper_horn_screw). MODULE FRAME (lib/gripper/layout.py): origin on R' on the connector's plate's
gripper face, +Z along R' toward the fingertips, +Y along the jaws' travel; at zero the racks are centred (the jaws 23
apart). Every placement comes from lib/gripper/layout.py rows() - never type one here.
"""
from cad import step

from assemblies._occurrences import located_children
from lib import reference as R
from lib.assembly import assembly
from lib.gripper.layout import rows
from lib.models import raw

# (part, role | None, placement in the module frame): lib/gripper/layout.py rows()
OCCURRENCES = rows()

# The module's rigid bodies (robot/frames.py LINKS: "gripper#1:base" in wrist_roll_link - the pinion turns, but with
# the jaws it drives, not on a joint of its own -, ":jaw_a" / ":jaw_b" in the jaw links); a member is a part, or a
# part:role when the module has the part twice.
BODIES = {
    "base": frozenset({"gripper_j3_connector", "gripper_cage", "mg996r_servo", "gripper_base", "gripper_pinion",
                       "gripper_tab_screws", "gripper_tab_nuts", "gripper_cage_screws", "gripper_cage_nuts",
                       "gripper_horn_screw"}),
    "jaw_a": frozenset({"gripper_rack:a", "gripper_jaw:a", "gripper_rack_screws:a", "gripper_rack_nuts:a"}),
    "jaw_b": frozenset({"gripper_rack:b", "gripper_jaw:b", "gripper_rack_screws:b", "gripper_rack_nuts:b"}),
}

# Totals lock (tests/test_assembly.py, test_robot.py; robot/ inertials sum the same rows): whole module + per body.
# Re-derive with totals() / totals("base") after any geometry change.
EXPECTED = {
    "leaves": 18, "solids": 37, "solid_volume": 89908.95,
    "bodies": {"base": {"leaves": 10, "solids": 25, "solid_volume": 71812.103},
               "jaw_a": {"leaves": 4, "solids": 6, "solid_volume": 9048.424},
               "jaw_b": {"leaves": 4, "solids": 6, "solid_volume": 9048.424}},
}


def in_body(label: str, body: str) -> bool:
    """Whether a child labelled `label` (part or part:role) is in BODIES[body]."""
    return label in BODIES[body] or label.split(":")[0] in BODIES[body]


@step(out="gripper.step")
def gripper():
    """The gripper in its module frame, every part in its colour as in the arm (_occurrences.colour())."""
    return assembly("gripper", located_children(OCCURRENCES, tint=True))


def totals(body: str | None = None, *, shape=None) -> dict:
    """(leaves, solids, solid_volume) of a fresh in-process build - or of `shape`, a build of it already made - the
    whole module or one of BODIES."""
    module = raw(gripper) if shape is None else shape
    leaves = [c for c in module.children if body is None or in_body(c.label, body)]
    return {"leaves": len(leaves), "solids": sum(len(c.solids()) for c in leaves),
            "solid_volume": round(sum(R.solid_volume(c) for c in leaves), 3)}


if __name__ == "__main__":
    gripper()   # build: writes the sibling gripper.step
