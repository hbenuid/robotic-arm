"""MoveIt's joint limits, written at build from the arm's saved settings:

    python make_moveit_files.py <arm_settings.json> <out dir>

- joint_limits.yaml: each arm joint's top speed and acceleration for MoveIt's time parameterization - its saved
  normal speed (speed_dps) and the acceleration of its saved board ramp (settings.ramp_dps2), the user's choices
  (software/ros/plan.md). Its position limits are the URDF's, which are the saved ones already.

arm_moveit_config's CMakeLists.txt runs it at build, again whenever an input changed. (The robot description with
its ros2_control block is arm_description's arm.urdf.xacro.)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

from robotic_arm import config, settings
from robotic_arm.settings import ArmSettings

NOTICE = ("Written at build by arm_moveit_config/scripts/make_moveit_files.py from the arm's saved settings"
          " (software/control/src/robotic_arm/arm_settings.json): edit those, never this file.")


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


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    settings_path, out = (Path(a) for a in argv)
    out.mkdir(parents=True, exist_ok=True)
    (out / "joint_limits.yaml").write_text(joint_limits_yaml(settings.load(settings_path)), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
