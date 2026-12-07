"""The live joint angles for another program on this computer: a one-way stream (the user's choices, 2026-12-06: one
way, always on, each joint's angle, its URDF angle, the reading's time and whether it is homed).

Every SHARE_S the dashboard sends one UDP datagram to 127.0.0.1:`port` (DEFAULT_PORT; the dashboard's --angles-port,
0 for none) with every joint on the page. One way only: the dashboard never reads that socket, so nothing comes back
through it - no key, no command, nothing that can move, home, zero or change a setting - and sending is not the page:
it never touches the rig, so the page-silence stop still fires when the page goes quiet. Nobody listening costs
nothing: a send that fails is dropped. Only one program can listen on the port.

Each datagram is a JSON object, `VERSION` 1:

    {"v": 1, "t_ns": <when it was sent, time.time_ns()>, "simulated": <a --fake dashboard>,
     "joints": {"<joint>": {"deg": <the joint's angle, as the page shows it>,
                            "urdf_deg": <that angle in the URDF's terms: arm_settings.json's urdf_offset_deg +
                                         urdf_direction x deg>,
                            "t_ns": <the encoder reading's receive time, time.time_ns()'s clock>,
                            "homed": <homed by a homing run>, "referenced": <homed, or a reference set by hand>,
                            "online": <its board answering>}}}

`deg`, `urdf_deg` and `t_ns` are null before a reading and in bench mode. Without a reference `deg` counts from the
encoder's zero, not the joint's: use it only where `referenced` (or `homed`) is true.
"""

from __future__ import annotations

import contextlib
import json
import socket
import threading
import time
from typing import TYPE_CHECKING, Any

from robotic_arm.dashboard.bench import Refused

if TYPE_CHECKING:
    from robotic_arm.dashboard.rig import Rig

VERSION = 1
DEFAULT_PORT = 8766     # the dashboard's own page is 8765
SHARE_S = 0.05          # 20 a second: a reading is at most this old when it goes, besides its own age


class AngleStream:
    """Sends `rig`'s joint angles to 127.0.0.1:`port` every SHARE_S, on a thread of its own, until close()."""

    def __init__(self, rig: Rig, port: int = DEFAULT_PORT, *, simulated: bool = False, host: str = "127.0.0.1"):
        self.rig, self.address, self.simulated = rig, (host, port), simulated
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="dashboard-angle-stream", daemon=True)

    def start(self) -> AngleStream:
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._sock.close()

    def message(self) -> dict[str, Any]:
        """One datagram's content: every joint on the page now (the module's notes)."""
        joints: dict[str, dict[str, Any]] = {}
        for key in self.rig.ordered():
            try:
                bench = self.rig.bench(key)
            except Refused:   # taken off the page meanwhile
                continue
            joints[bench.joint_config.name] = bench.share_view()
        return {"v": VERSION, "t_ns": time.time_ns(), "simulated": self.simulated, "joints": joints}

    def _run(self) -> None:
        while not self._stop.wait(SHARE_S):
            data = json.dumps(self.message(), separators=(",", ":")).encode()
            with contextlib.suppress(OSError):   # nobody listening, or the port closed meanwhile: the next one goes
                self._sock.sendto(data, self.address)
