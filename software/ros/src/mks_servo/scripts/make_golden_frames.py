"""The frames robotic_arm puts on the bus, written at build for mks_servo's test to match byte for byte (the user's
choice, software/ros/plan.md step 4.4: the C++ driver and the Python one must never drift apart):

    python make_golden_frames.py <golden_frames.txt>

One line per case: the command, the board's CAN id, the check method, the command's arguments, "|", then the frame's
bytes in hex - robotic_arm's own (motor_driver's request builders and checksum()). Replies too: a board's reply
frame, and what robotic_arm decodes from it. The cases cover every command mks_servo sends, both check methods, the
ids' and the arguments' extremes.

mks_servo's CMakeLists.txt runs it at build, again whenever it or robotic_arm's motor_driver.py changed.
"""

from __future__ import annotations

import sys
from pathlib import Path

from robotic_arm.motor_driver import (
    INT24_MAX,
    MAX_ACC,
    MAX_SPEED_RPM,
    Checksum,
    Cmd,
    Reply,
    checksum,
    decode_encoder,
    decode_version,
    emergency_stop_request,
    encode_uint32,
    move_to_axis_request,
)

IDS = (1, 6, 0x7FF)
METHODS = {"sum8": Checksum.SUM8, "fixed": Checksum.FIXED}


def frame(can_id: int, body: bytes, method: Checksum) -> bytes:
    """`body` as robotic_arm sends it to `can_id`: its check byte appended (MotorDriver.encode)."""
    return body + bytes([checksum(can_id, body, method)])


def bodies() -> list[tuple[str, list[int], bytes]]:
    """Every command mks_servo sends, its arguments and robotic_arm's bytes for it, before the check byte."""
    out: list[tuple[str, list[int], bytes]] = []
    for position, speed, acc in ((0, 0, 0), (12345, 600, 2), (-12345, 3000, 255),
                                 (INT24_MAX, MAX_SPEED_RPM, MAX_ACC), (-INT24_MAX, 1, 1)):
        out.append(("move_to_axis", [position, speed, acc], move_to_axis_request(position, speed, acc)))
    out += [("read_encoder", [], bytes([Cmd.READ_ENCODER])), ("read_status", [], bytes([Cmd.READ_STATUS])),
            ("read_enabled", [], bytes([Cmd.READ_ENABLED])), ("read_version", [], bytes([Cmd.READ_VERSION]))]
    out += [("enable", [on], bytes([Cmd.ENABLE, on])) for on in (0, 1)]
    out += [("emergency_stop", [p], emergency_stop_request(bool(p))) for p in (0, 1)]
    out += [("set_heartbeat", [ms], bytes([Cmd.SET_HEARTBEAT]) + encode_uint32(ms)) for ms in (0, 100, 0xFFFF_FFFF)]
    return out


def commands() -> list[tuple[str, int, str, list[int], bytes]]:
    return [(command, can_id, name, args, frame(can_id, body, method))
            for can_id in IDS for name, method in METHODS.items() for command, args, body in bodies()]


def replies() -> list[tuple[str, int, str, list[int], bytes]]:
    """Reply frames and what robotic_arm reads from them: encoder values (int48, both signs, the extremes) and
    versions (V1.0.6's, with no boot byte, and V1.0.9's)."""
    cases: list[tuple[str, int, str, list[int], bytes]] = []
    for can_id in IDS:
        for name, method in METHODS.items():
            for value in (0, 1, -1, 0x4000 * 1234 + 5, -(0x4000 * 77), 2**47 - 1, -(2**47)):
                body = bytes([Cmd.READ_ENCODER]) + value.to_bytes(6, "big", signed=True)
                assert decode_encoder(Reply(can_id, body, 0.0)) == value
                cases.append(("reply_encoder", can_id, name, [value], frame(can_id, body, method)))
            for body in (bytes([Cmd.READ_VERSION, 0x12, 0x01, 0x00, 0x06]),
                         bytes([Cmd.READ_VERSION, 0x12, 0x01, 0x00, 0x09, 0x20])):
                version = decode_version(Reply(can_id, body, 0.0))
                assert version is not None
                expected = [int(version.calibrated), version.hardware, *version.firmware,
                            -1 if version.bootloader is None else version.bootloader]
                cases.append(("reply_version", can_id, name, expected, frame(can_id, body, method)))
    return cases


def main(argv: list[str]) -> int:
    if len(argv) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    lines = [f"{command} {can_id} {method} {' '.join(str(a) for a in args)} | {data.hex()}".replace("  ", " ")
             for command, can_id, method, args, data in commands() + replies()]
    out = Path(argv[0])
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
