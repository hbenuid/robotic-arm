"""The robotic-arm's motor control: its MKS SERVO42D boards over CAN, in layers (docs/architecture.md).

can_interface (CAN frames) -> motor_driver (the MKS protocol, one board) -> joint (degrees <-> counts, limits) ->
arm (every board on the bus); config holds the arm's constants, settings the arm's saved settings every program uses
(arm_settings.json: limits, speeds, ramps), fake simulates boards for tests. On top: dashboard
(`pixi run dashboard`: every board on the bus in the browser - drive it, test it, bring it up).
"""

from robotic_arm.arm import Arm
from robotic_arm.can_interface import CANInterface, Frame
from robotic_arm.joint import Joint, JointLimits, JointSample, LimitError
from robotic_arm.motor_driver import Checksum, Cmd, MotorDriver, Reply
from robotic_arm.settings import ArmSettings, JointSettings, SettingsError

__all__ = [
    "Arm",
    "ArmSettings",
    "CANInterface",
    "Checksum",
    "Cmd",
    "Frame",
    "Joint",
    "JointLimits",
    "JointSample",
    "JointSettings",
    "LimitError",
    "MotorDriver",
    "Reply",
    "SettingsError",
]
