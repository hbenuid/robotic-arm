"""This arm's hardware constants: the CAN bus, the MKS boards and the joint table.

The joint table must agree with the CAD (cad/robot/AGENTS.md "The reductions the software must match" and "The home
angles the software must match"): the joints are cad/robot/arm.urdf's, the reductions, limits and home angles
cad/lib/params.py's. cad/tests/test_robot.py loads this file by its path and checks every number against the CAD, so
it imports nothing outside the standard library.

What is not confirmed yet (cad/docs/open_issues.md): which board carries which CAN id, each joint's `sign`, and the
MKS firmware the boards run.
"""

from __future__ import annotations

from dataclasses import dataclass

# --- CAN bus --------------------------------------------------------------------------------------------------------
# The dashboard's defaults (it finds the CANable's serial port itself, or takes --channel). The package itself takes
# the channel and the python-can interface as parameters: "slcan" (a CANable with slcan firmware, a serial port) or
# "socketcan" (candleLight firmware on Linux, the bitrate set by `ip link`, not here).
CAN_INTERFACE = "slcan"
CAN_BITRATE = 500_000                   # the MKS factory default (CanRate 500K)

# --- MKS boards -----------------------------------------------------------------------------------------------------
ENCODER_COUNTS_PER_REV = 0x4000   # 16384 counts per motor turn (the 0x31 coordinate)
REPLY_TIMEOUT_S = 1.0             # how long a blocking request waits for its reply

# --- motion -----------------------------------------------------------------------------------------------------------
DEFAULT_ACC = 2       # the board's ramp a stop takes before any move set one: 0-255, low = a gentle ramp


@dataclass(frozen=True)
class JointConfig:
    """One driven joint of the arm.

    gear_ratio: output (joint) revolutions per motor revolution - the reciprocal of the CAD's reduction
    (cad/lib/params.py, motor revolutions per output revolution).
    sign: +1 when the board's encoder counts up as the joint turns positive, -1 when it counts down. A joint's positive
    (the URDF's direction) is its motor turning clockwise seen from the motor's shaft end (cad/lib/params.py
    JOINT_DIRECTION). Measured on base_yaw (-1). forearm_roll, wrist_pitch and wrist_roll are -1 by the user's call on
    the arm: under +1 the dashboard's + jog turned each the other way to the + they use, which need not be the URDF's
    (the saved urdf_direction maps it for the Twin). Unconfirmed on the others: +1 until measured on the arm (the
    dashboard's Direction check).
    limits_deg: the CAD's limits (the URDF's), kept here for cad/tests/test_robot.py. They cap no move: the arm's
    limits are its saved settings (settings.py), set on the real arm - the user's choice.
    home_deg: the CAD's angle for where the joint's home magnet stands over the sensor's chip - the middle of the
    switch's zone, where centre homing puts it (the board's own homing, 0x91, stops at the zone's first edge, a few
    degrees off). Kept for cad/tests/test_robot.py (and --fake places its boards' switches by it); the software does
    not use it: a joint's home angle is its saved home_deg (settings.py), set on the real arm, 0 until one is saved -
    the user's choice.
    can_id: the board's CanID; None = no board on the bus for this joint.
    """

    name: str
    can_id: int | None
    gear_ratio: float
    sign: int
    limits_deg: tuple[float, float]
    home_deg: float


# Base to tip, in the URDF's chain order. CAN ids 1-6 in that order are what each board's CanID menu should be set to;
# that the boards carry them is unconfirmed.
JOINTS: tuple[JointConfig, ...] = (
    #           name              can_id  gear_ratio  sign  limits_deg         home_deg
    JointConfig("base_yaw",       0x01,   1 / 6,      -1,   (-175.0, 175.0),   170.45),  # BASE_YAW_RATIO 120T/20T belt; the limit an [ESTIMATE]; sign measured: + turned it counter-clockwise from above under +1
    JointConfig("shoulder_pitch", 0x02,   1 / 21,     +1,   (-120.0, 67.0),    -118.0),  # CYCLOIDAL_RATIO
    JointConfig("elbow_pitch",    0x03,   1 / 22.5,   +1,   (-47.0, 144.0),    -41.0),   # ELBOW_RATIO 5:1 gearbox, then 90T/20T
    JointConfig("forearm_roll",   0x04,   1 / 4.5,    -1,   (-166.0, 166.0),   162.5),   # FOREARM_ROLL_RATIO 90T/20T; sign the user's call: + turned it the wrong way under +1
    JointConfig("wrist_pitch",    0x05,   1 / 4.5,    -1,   (-150.0, 36.5),    -144.0),  # GT2_RATIO 90T/20T; sign the user's call: + turned it the wrong way under +1
    JointConfig("wrist_roll",     0x06,   1 / 2,      -1,   (-166.0, 166.0),   165.0),   # WRIST_ROLL_RATIO 40T/20T; sign the user's call: + turned it the wrong way under +1
)
