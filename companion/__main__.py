"""Entry point:  python -m companion --connect udp:127.0.0.1:14550 [--mission FILE]"""

from __future__ import annotations

import argparse
import logging
import signal
import threading

from .config import Config
from .dashboard import create_app
from .flight_log import FlightLogger
from .mission import MissionRunner, load_mission
from .safety import SafetyMonitor
from .vehicle import Vehicle


def parse_args() -> argparse.Namespace:
    d = Config()
    p = argparse.ArgumentParser(prog="companion", description="UAV companion computer service")
    p.add_argument("--connect", default=d.connection, help="MAVLink connection string")
    p.add_argument("--mission", help="JSON mission to fly after connecting")
    p.add_argument("--battery-rtl", type=int, default=d.battery_rtl_percent, metavar="PCT")
    p.add_argument("--fence-radius", type=float, default=d.fence_radius_m, metavar="M")
    p.add_argument("--fence-alt", type=float, default=d.fence_max_alt_m, metavar="M")
    p.add_argument("--port", type=int, default=d.dashboard_port, help="dashboard port")
    p.add_argument("--no-dashboard", action="store_true")
    p.add_argument("--log-dir", default=d.log_dir)
    p.add_argument("-v", "--verbose", action="store_true")
    return p.parse_args()


def _exit_on_sigterm(signum, frame) -> None:
    # systemd stops services with SIGTERM: unwind like Ctrl+C so the finally
    # block closes the flight log and the MAVLink link. No logging or other I/O
    # here: the handler can interrupt a write in progress (reentrant stderr).
    raise SystemExit(0)


def main() -> None:
    a = parse_args()
    signal.signal(signal.SIGTERM, _exit_on_sigterm)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    cfg = Config(connection=a.connect, battery_rtl_percent=a.battery_rtl,
                 fence_radius_m=a.fence_radius, fence_max_alt_m=a.fence_alt,
                 dashboard_port=a.port, log_dir=a.log_dir)

    vehicle = Vehicle(cfg)
    vehicle.connect()
    stop = threading.Event()

    logger = FlightLogger(cfg.log_dir, cfg.log_rate_hz)
    safety = SafetyMonitor(cfg)
    workers = [
        threading.Thread(target=logger.run, args=(vehicle.telemetry, stop), name="logger"),
        threading.Thread(target=safety.run, args=(vehicle, stop), name="safety"),
    ]
    for w in workers:
        w.start()

    if not a.no_dashboard:
        app = create_app(vehicle.telemetry)
        threading.Thread(target=app.run, name="dashboard", daemon=True,
                         kwargs=dict(host=cfg.dashboard_host, port=cfg.dashboard_port,
                                     use_reloader=False, threaded=True)).start()
        logging.info("Dashboard on http://%s:%d", cfg.dashboard_host, cfg.dashboard_port)

    try:
        if a.mission:
            try:
                ok = MissionRunner(vehicle).run(load_mission(a.mission))
                logging.info("Mission %s", "completed" if ok else "aborted")
            except Exception:
                # Keep the service (and its failsafes) alive if the mission fails
                logging.exception("Mission failed")
                vehicle.telemetry.add_event("critical", "Mission failed, see log")
        logging.info("Running; Ctrl+C to exit")
        # Wake up regularly: Python runs signal handlers only in the main thread,
        # and a signal delivered to another thread would not interrupt a bare wait()
        while not stop.wait(0.5):
            pass
    except KeyboardInterrupt:
        pass
    except SystemExit:
        logging.info("SIGTERM received, shutting down")
    finally:
        stop.set()
        for w in workers:
            w.join(timeout=3)
        vehicle.close()
        if logger.path:
            logging.info("Flight log: %s", logger.path)


if __name__ == "__main__":
    main()
