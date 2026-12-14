"""The ROS SRDF: cad/robot/arm.srdf with its "home" pose - the CAD's zero, which the arm's saved limits exclude -
left out and a "homed" pose in its place: the arm where it stands homed, every joint at its 0 (its preset), through
its saved URDF mapping (the user's choice, software/ros/plan.md step 2).

    python make_srdf.py <cad/robot/arm.srdf> <arm_settings.json> <out.srdf>

arm_description's CMakeLists.txt runs it at build, again whenever an input changed. cad/robot/arm.srdf stays the one
source: nothing here writes back.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from robotic_arm import settings as arm_settings
from robotic_arm.settings import ArmSettings

DROPPED = "home"      # the CAD's zero pose
HOMED = "homed"
GROUP = "arm"
NOTICE = (" Written at build by arm_description/scripts/make_srdf.py from cad/robot/arm.srdf and the arm's saved"
          " settings (software/control/src/robotic_arm/arm_settings.json): edit those, never this file. ")


def homed_rad(saved: ArmSettings) -> dict[str, float]:
    """Every arm joint's URDF angle, radians, with the arm homed: its saved urdf_offset_deg (its 0 mapped)."""
    return {name: math.radians(joint.to_urdf(0.0)) for name, joint in saved.joints.items()}


def ros_srdf(srdf_text: str, saved: ArmSettings) -> str:
    """`srdf_text` for ROS: the "home" state left out, a "homed" state of the arm group added after the others."""
    root = ET.fromstring(srdf_text)   # the SRDF's comments are left out
    for state in root.findall("group_state"):    # a list: removing as it goes is safe
        if state.get("name") == DROPPED:
            root.remove(state)
    homed = ET.Element("group_state", {"name": HOMED, "group": GROUP})
    for name, value in homed_rad(saved).items():
        ET.SubElement(homed, "joint", {"name": name, "value": f"{value:.6f}"})
    kept = root.findall("group_state")
    at = list(root).index(kept[-1]) + 1 if kept else len(root)
    root.insert(at, homed)
    root.insert(0, ET.Comment(NOTICE))
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    srdf, settings_path, out = (Path(a) for a in argv)
    text = ros_srdf(srdf.read_text(encoding="utf-8"), arm_settings.load(settings_path))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
