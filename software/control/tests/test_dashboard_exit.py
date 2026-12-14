"""The dashboard's own process (`dashboard --fake`): it closes in full however many quit signals it gets."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time

import pytest


@pytest.mark.skipif(sys.platform == "win32", reason="SIGTERM ends a Windows process at once: no handler runs")
def test_a_second_quit_signal_does_not_cut_the_closing_short(tmp_path):
    # `pixi run` passes a SIGTERM on to the dashboard, which can get the same signal straight too: two at once
    env = os.environ | {"XDG_CONFIG_HOME": str(tmp_path)}   # its settings folder: not this machine's
    proc = subprocess.Popen(
        [sys.executable, "-m", "robotic_arm.dashboard.server", "--fake", "--no-browser", "--no-scan", "--port", "0",
         "--angles-port", "0"],   # no angles for a program that may be listening on this machine
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
    try:
        assert proc.stdout is not None
        deadline = time.monotonic() + 30
        for line in proc.stdout:
            if line.startswith("Dashboard:"):
                break
            assert time.monotonic() < deadline, "the dashboard did not start"
        else:
            raise AssertionError("the dashboard ended before it served")
        os.kill(proc.pid, signal.SIGTERM)
        end = time.monotonic() + 5
        while proc.poll() is None and time.monotonic() < end:   # more while it closes (two at once merge into one)
            time.sleep(0.002)
            try:
                os.kill(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                break
        out, _ = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
    assert "Traceback" not in out, out
    assert out.rstrip().endswith("CAN bus closed."), out
