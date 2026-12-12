"""The service process shuts down cleanly on SIGTERM (what `systemctl stop` sends)."""

import os
import signal
import subprocess
import sys
import time

from .test_vehicle_link import FakeCopter, free_port


def test_sigterm_closes_log_and_exits_cleanly(tmp_path):
    port = free_port()
    proc = subprocess.Popen(
        [sys.executable, "-m", "companion", "--connect", f"udpin:127.0.0.1:{port}",
         "--no-dashboard", "--log-dir", str(tmp_path)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        cwd=os.path.dirname(os.path.dirname(__file__)),
    )
    fc = FakeCopter(port)
    fc.start()
    try:
        deadline = time.monotonic() + 15
        out = ""
        while "Running" not in out:
            assert time.monotonic() < deadline, f"service did not start:\n{out}"
            line = proc.stdout.readline()
            assert line, f"service exited early:\n{out}"
            out += line
        proc.send_signal(signal.SIGTERM)
        rest, _ = proc.communicate(timeout=10)
        out += rest
    finally:
        fc.stop.set()
        if proc.poll() is None:
            proc.kill()

    assert proc.returncode == 0, out
    assert "SIGTERM received" in out
    assert "Flight log:" in out
    assert list(tmp_path.glob("flight_*.csv"))
