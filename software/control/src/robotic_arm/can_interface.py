"""Layer 1: raw CAN frames through python-can. Nothing here knows about MKS boards."""

from __future__ import annotations

import collections
import contextlib
import os
import sys
import time
from collections.abc import Callable
from typing import Any, NamedTuple, Self

import can

from robotic_arm.config import CAN_BITRATE

if sys.platform != "win32":
    import fcntl

PENDING_MAX = 1024   # frames kept for a later receive() before the oldest are dropped


def take_adapter(channel: str) -> int | None:
    """Take an slcan adapter's serial device for this program alone - flock(2), as the ROS side's C++ driver
    (`software/ros/src/mks_servo`) takes it - so the dashboard and ROS never both drive the arm, and the second to
    start is told, before it writes a byte (slcan's opening "C" would close the channel of the program using it).
    Returns the descriptor that holds the lock, None where there is nothing to lock: on Windows (a COM port opens once
    anyway) and for a channel that names no file (a pyserial URL). Raises can.CanInitializationError when another
    program holds it. The OS lets it go when the descriptor closes, or the program ends however it ends."""
    path = channel.split("@")[0]   # python-can's "<port>@<tty baudrate>"
    if sys.platform == "win32" or not os.path.exists(path):
        return None
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise can.CanInitializationError(
            f"the CAN adapter {path} is in use by another program (ROS, or another dashboard?): close it first"
        ) from None
    return fd


class Frame(NamedTuple):
    """A received standard CAN frame."""

    can_id: int
    data: bytes
    timestamp: float   # python-can's receive timestamp, seconds - the interface's clock (socketcan: the kernel's)


class CANInterface:
    """One CAN bus through python-can: send frames, receive them with their timestamps.

    `interface` is python-can's name for the adapter's driver: "slcan" (a serial port), "socketcan" (a Linux CAN
    netdev such as can0; its bitrate is the netdev's, set with `ip link`), "virtual" (in-process, for tests).
    `bitrate=None` leaves the bitrate out of the bus's arguments; any other keyword goes to `can.Bus` as it is.

    A frame that one receive() passes over is kept, and a later receive() that wants it gets it (oldest first), so
    replies from several boards can be collected one at a time. At most PENDING_MAX are kept; the oldest go first.
    Not thread-safe: one thread per instance.
    """

    def __init__(self, channel: str, interface: str, bitrate: int | None = CAN_BITRATE, **kwargs: Any):
        if bitrate is not None:
            kwargs["bitrate"] = bitrate
        self._args: dict[str, Any] = {"channel": channel, "interface": interface, **kwargs}
        self._lock: int | None = None
        self._open()
        self._pending: collections.deque[Frame] = collections.deque(maxlen=PENDING_MAX)

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def send(self, can_id: int, data: bytes) -> None:
        """Send a standard frame (11-bit id, up to 8 data bytes)."""
        if not 0 <= can_id <= 0x7FF:
            raise ValueError(f"standard CAN id out of range: {can_id:#x}")
        if len(data) > 8:
            raise ValueError(f"a CAN frame carries at most 8 data bytes, got {len(data)}")
        self._bus.send(can.Message(arbitration_id=can_id, data=bytes(data), is_extended_id=False))

    def receive(
        self,
        can_id: int | None = None,
        timeout: float = 1.0,
        match: Callable[[Frame], bool] | None = None,
    ) -> Frame | None:
        """The first frame from `can_id` (any id if None) that `match` accepts, or None after `timeout` seconds.

        Kept frames come first; frames read from the bus that are not wanted are kept for a later call.
        """

        def wanted(frame: Frame) -> bool:
            return (can_id is None or frame.can_id == can_id) and (match is None or match(frame))

        for i, frame in enumerate(self._pending):
            if wanted(frame):
                del self._pending[i]
                return frame
        deadline = time.monotonic() + timeout
        while True:
            msg = self._bus.recv(timeout=max(0.0, deadline - time.monotonic()))
            if msg is None:
                return None
            if not msg.is_error_frame and not msg.is_remote_frame:
                frame = Frame(msg.arbitration_id, bytes(msg.data), msg.timestamp)
                if wanted(frame):
                    return frame
                self._pending.append(frame)
            if time.monotonic() >= deadline:
                return None

    def discard(self, match: Callable[[Frame], bool]) -> int:
        """Drop the kept frames `match` accepts; returns how many."""
        keep = [f for f in self._pending if not match(f)]
        dropped = len(self._pending) - len(keep)
        self._pending.clear()
        self._pending.extend(keep)
        return dropped

    def reopen(self) -> None:
        """Shut the bus down and open it again with the same arguments: an adapter that dropped off (unplugged, its
        USB reset) and is back. Raises as the constructor does while it is still gone; the kept frames are dropped."""
        with contextlib.suppress(Exception):   # a bus whose device is gone may fail to shut down: replaced anyway
            self._bus.shutdown()
        self._pending.clear()
        self._release()   # the old lock is on the device that went: the one back is taken afresh
        self._open()

    def close(self) -> None:
        """Shut the bus down and let the adapter go; a send after it raises can.CanOperationError."""
        try:
            self._bus.shutdown()
        finally:
            self._release()

    def _open(self) -> None:
        """Take the adapter (slcan), then open the bus on it; the adapter let go again if the bus does not open."""
        if self._args["interface"] == "slcan":
            self._lock = take_adapter(self._args["channel"])
        try:
            self._bus = can.Bus(**self._args)
        except BaseException:
            self._release()
            raise

    def _release(self) -> None:
        if self._lock is not None:
            os.close(self._lock)
            self._lock = None
