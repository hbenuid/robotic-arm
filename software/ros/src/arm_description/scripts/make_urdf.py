"""The ROS robot description: cad/robot/arm.urdf with its mesh paths turned into package:// URIs and each arm joint's
limits replaced by the arm's saved ones (arm_settings.json, through the joint's saved URDF mapping).

    python make_urdf.py <cad/robot/arm.urdf> <arm_settings.json> <out.urdf>

arm_description's CMakeLists.txt runs it at build (`pixi run build`), again whenever either input changed.
cad/robot/arm.urdf stays the one source: nothing here writes back, and a joint side with no saved limit keeps the
URDF's (the CAD's) limit there.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from robotic_arm import settings as arm_settings
from robotic_arm.settings import ArmSettings, JointSettings

PACKAGE = "arm_description"
NOTICE = (" Written at build by arm_description/scripts/make_urdf.py from cad/robot/arm.urdf and the arm's saved"
          " settings (software/control/src/robotic_arm/arm_settings.json): edit those, never this file. ")


def saved_limits_rad(joint: JointSettings) -> tuple[float | None, float | None]:
    """The joint's saved limits as URDF radians, (lower, upper); None for a side with no saved limit. A joint whose +
    turns against the URDF's (urdf_direction -1) has its saved min at the URDF's upper end."""
    ends = [None if deg is None else math.radians(joint.to_urdf(deg)) for deg in (joint.min_deg, joint.max_deg)]
    lower, upper = ends if joint.urdf_dir() > 0 else ends[::-1]
    return lower, upper


MESH_FOLDERS = ("meshes/", "collision/")   # cad/robot's visual meshes and collision pieces, installed alike


def ros_urdf(urdf_text: str, saved: ArmSettings) -> str:
    """`urdf_text` for ROS: every `meshes/...` (visual) and `collision/...` (collision piece) path as
    package://arm_description/..., and every joint the settings know limited by its saved limits where saved."""
    root = ET.fromstring(urdf_text)   # the URDF's comments (its ledger) are left out
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith(MESH_FOLDERS):
            mesh.set("filename", f"package://{PACKAGE}/{filename}")
    for joint in root.iter("joint"):
        name = joint.get("name", "")
        if name not in saved.joints:
            continue
        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"joint {name} has no <limit> in the URDF")
        for side, value in zip(("lower", "upper"), saved_limits_rad(saved.joint(name)), strict=True):
            if value is not None:
                limit.set(side, f"{value:.6f}")
    root.insert(0, ET.Comment(NOTICE))
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    urdf, settings_path, out = (Path(a) for a in argv)
    text = ros_urdf(urdf.read_text(encoding="utf-8"), arm_settings.load(settings_path))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
