"""The service process shuts down cleanly on SIGTERM (what `systemctl stop` sends)."""

import os
import signal
import subprocess
import sys
import time

from .conftest import COPTER_MODES
from .test_vehicle_link import FakeCopter, free_port


def run_and_stop(tmp_path, settle=0.0, **fc_kw):
    """Start the service against a FakeCopter, SIGTERM it once running."""
    port = free_port()
    proc = subprocess.Popen(
        [sys.executable, "-m", "companion", "--connect", f"udpin:127.0.0.1:{port}",
         "--no-dashboard", "--log-dir", str(tmp_path)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        cwd=os.path.dirname(os.path.dirname(__file__)),
    )
    fc = FakeCopter(port, **fc_kw)
    fc.start()
    try:
        deadline = time.monotonic() + 15
        out = ""
        while "Running" not in out:
            assert time.monotonic() < deadline, f"service did not start:\n{out}"
            line = proc.stdout.readline()
            assert line, f"service exited early:\n{out}"
            out += line
        time.sleep(settle)  # let the service see the vehicle state first
        proc.send_signal(signal.SIGTERM)
        rest, _ = proc.communicate(timeout=20)
        out += rest
    finally:
        fc.stop.set()
        if proc.poll() is None:
            proc.kill()
    return proc, fc, out


def test_sigterm_closes_log_and_exits_cleanly(tmp_path):
    proc, fc, out = run_and_stop(tmp_path)
    assert proc.returncode == 0, out
    assert "SIGTERM received" in out
    assert "Flight log:" in out
    assert list(tmp_path.glob("flight_*.csv"))
    assert fc.mode == COPTER_MODES["STABILIZE"]  # on the ground: nothing commanded


def test_sigterm_in_flight_hands_vehicle_back_with_rtl(tmp_path):
    # A GUIDED position target has no timeout in ArduPilot: stopping the
    # companion must not leave the copter hovering with nobody in charge
    proc, fc, out = run_and_stop(tmp_path, settle=1.0, flying=True)
    assert proc.returncode == 0, out
    assert fc.mode == COPTER_MODES["RTL"], out
    assert "returning home" in out
