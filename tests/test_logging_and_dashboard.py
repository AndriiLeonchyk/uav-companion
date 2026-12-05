import csv
import time

from companion.dashboard import create_app
from companion.flight_log import FIELDS, FlightLogger
from companion.plot import plot
from companion.telemetry import TelemetryStore

from .conftest import flying


def test_logger_writes_csv_and_plot(tmp_path):
    lg = FlightLogger(tmp_path)
    path = lg.open()
    for i in range(20):
        lg.write(flying(timestamp=1000 + i, alt_rel=float(i), lat=50 + i * 1e-5,
                        mode="GUIDED" if i < 10 else "RTL", gps_sats=None))
    lg.close()
    rows = list(csv.DictReader(path.open()))
    assert list(rows[0]) == FIELDS
    assert len(rows) == 20
    assert rows[0]["armed"] == "1" and rows[0]["gps_sats"] == ""
    png = plot(path)
    assert png.exists() and png.stat().st_size > 10_000


def test_dashboard_api():
    store = TelemetryStore()
    store.snapshot = lambda: flying(last_heartbeat=time.time())
    store.add_event("critical", "FAILSAFE: test")
    client = create_app(store).test_client()
    assert b"UAV Companion" in client.get("/").data
    d = client.get("/api/state").get_json()
    assert d["link_ok"] is True
    assert d["telemetry"]["mode"] == "GUIDED"
    assert d["dist_home"] == 0
    assert d["events"][0]["text"] == "FAILSAFE: test"
    assert d["track"] == [[50.0, 30.0]]
