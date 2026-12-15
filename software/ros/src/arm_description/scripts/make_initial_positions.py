"""Where ros2_control's hardware starts each joint, written at build from arm_description's ROS SRDF:

    python make_initial_positions.py <arm.srdf> <initial_positions.yaml>

Every arm joint at the SRDF's "homed" pose (where the real arm stands after the user's homing) and the jaws at its
"open" one. urdf/arm.ros2_control.xacro reads the file (xacro.load_yaml) for each joint's initial_value, the pose
mock hardware starts from. A mimic joint (jaw_b) is not in it: it follows its leader.

arm_description's CMakeLists.txt runs it at build, again whenever the SRDF or this script changed.
"""

from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

POSES = ("homed", "open")
NOTICE = ("Written at build by arm_description/scripts/make_initial_positions.py from the ROS SRDF's \"homed\" and"
          " \"open\" poses: edit those (cad/robot/arm.srdf, the arm's saved settings), never this file.")


def group_state(srdf_text: str, name: str) -> dict[str, float]:
    """The SRDF's group state `name`: each joint's value, in the SRDF's order."""
    for state in ET.fromstring(srdf_text).iter("group_state"):
        if state.get("name") == name:
            return {j.get("name", ""): float(j.get("value", "nan")) for j in state.iter("joint")}
    raise ValueError(f'the SRDF has no "{name}" group state')


def initial_positions(srdf_text: str) -> dict[str, float]:
    """The arm's joints at "homed", then the jaws at "open"."""
    positions: dict[str, float] = {}
    for pose in POSES:
        positions |= group_state(srdf_text, pose)
    return positions


def yaml_text(positions: dict[str, float]) -> str:
    return f"# {NOTICE}\n" + "".join(f"{name}: {value:.6f}\n" for name, value in positions.items())


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    srdf, out = (Path(a) for a in argv)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml_text(initial_positions(srdf.read_text(encoding="utf-8"))), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
