"""The fake arm's MoveIt files, written at build from arm_description's ROS URDF / SRDF and the arm's saved settings:

    python make_moveit_files.py <arm.urdf> <arm.srdf> <arm_settings.json> <out dir>

- joint_limits.yaml: each arm joint's top speed and acceleration for MoveIt's time parameterization - its saved
  normal speed (speed_dps) and the acceleration of its saved board ramp (settings.ramp_dps2), the user's choices
  (software/ros/plan.md). Its position limits are the URDF's, which are the saved ones already.
- arm_fake.urdf: the URDF with a ros2_control block - ros2_control's mock hardware, each arm joint commanded by
  position and starting at the SRDF's "homed" pose, the jaws held at its "open" one (no command: they are fixed
  until the gripper has firmware).

arm_moveit_config's CMakeLists.txt runs it at build, again whenever an input changed.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from robotic_arm import config, settings
from robotic_arm.settings import ArmSettings

HARDWARE = "mock_components/GenericSystem"
NOTICE = ("Written at build by arm_moveit_config/scripts/make_moveit_files.py from arm_description's URDF / SRDF and"
          " the arm's saved settings (software/control/src/robotic_arm/arm_settings.json): edit those, never"
          " this file.")


def joint_limits_yaml(saved: ArmSettings) -> str:
    """MoveIt's joint_limits.yaml: every arm joint's saved normal speed and its saved ramp's acceleration, radians
    (the URDF's angles turn as the joint's, so a rate is the same in both). A joint with no ramp (acc 0) has no
    acceleration limit: MoveIt falls back to its default there."""
    lines = [f"# {NOTICE}", "default_velocity_scaling_factor: 1.0", "default_acceleration_scaling_factor: 1.0",
             "joint_limits:"]
    for joint in config.JOINTS:
        s = saved.joint(joint.name)
        lines += [f"  {joint.name}:", "    has_velocity_limits: true",
                  f"    max_velocity: {math.radians(s.speed_dps):.6f}"]
        ramp = settings.ramp_dps2(joint, s.acc)
        if math.isinf(ramp):
            lines.append("    has_acceleration_limits: false")
        else:
            lines += ["    has_acceleration_limits: true", f"    max_acceleration: {math.radians(ramp):.6f}"]
    return "\n".join(lines) + "\n"


def group_state(srdf_text: str, name: str) -> dict[str, float]:
    for state in ET.fromstring(srdf_text).iter("group_state"):
        if state.get("name") == name:
            return {j.get("name", ""): float(j.get("value", "nan")) for j in state.iter("joint")}
    raise ValueError(f'the SRDF has no "{name}" group state')


def fake_urdf(urdf_text: str, srdf_text: str) -> str:
    """`urdf_text` with a ros2_control block of mock hardware: the arm joints commanded by position from the SRDF's
    "homed" pose, the jaws' joints read only, at its "open" pose (a mimic joint follows its leader by itself)."""
    root = ET.fromstring(urdf_text)
    root.insert(0, ET.Comment(f" {NOTICE} "))
    block = ET.SubElement(root, "ros2_control", {"name": "FakeArm", "type": "system"})
    ET.SubElement(ET.SubElement(block, "hardware"), "plugin").text = HARDWARE

    def joint(name: str, start: float, *, commanded: bool) -> None:
        element = ET.SubElement(block, "joint", {"name": name})
        if commanded:
            ET.SubElement(element, "command_interface", {"name": "position"})
        position = ET.SubElement(element, "state_interface", {"name": "position"})
        ET.SubElement(position, "param", {"name": "initial_value"}).text = f"{start:.6f}"
        if commanded:
            ET.SubElement(element, "state_interface", {"name": "velocity"})

    for name, start in group_state(srdf_text, "homed").items():
        joint(name, start, commanded=True)
    for name, start in group_state(srdf_text, "open").items():
        joint(name, start, commanded=False)
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def main(argv: list[str]) -> int:
    if len(argv) != 4:
        print(__doc__, file=sys.stderr)
        return 2
    urdf, srdf, settings_path, out = (Path(a) for a in argv)
    out.mkdir(parents=True, exist_ok=True)
    (out / "joint_limits.yaml").write_text(joint_limits_yaml(settings.load(settings_path)), encoding="utf-8")
    (out / "arm_fake.urdf").write_text(fake_urdf(urdf.read_text(encoding="utf-8"), srdf.read_text(encoding="utf-8")),
                                       encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
