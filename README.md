# UAV Companion Computer

[![tests](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml/badge.svg)](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml)

Companion-computer service for ArduPilot drones, written in Python. It runs on a
Raspberry Pi next to the flight controller (or on a PC against the SITL simulator)
and connects over MAVLink.

- **Telemetry:** GPS, altitude, speed, battery and flight mode, read with `pymavlink`.
- **Independent failsafes:** low battery, GPS loss and a geofence (radius / max
  altitude) trigger **RTL**. If RTL is rejected, for example with no position fix,
  it falls back to **LAND**.
- **Missions:** arm → take off → waypoints → land/RTL in GUIDED mode. A mission
  aborts as soon as a failsafe fires or the pilot changes mode.
- **Flight logs:** CSV logs at 2 Hz, plus a plotting tool.
- **Web dashboard:** a read-only page with live values, events and the flight track.

```
┌──────────────┐  MAVLink (UART / UDP)  ┌──────────────────────────────────────┐
│ ArduPilot FC │ ◄────────────────────► │ companion (Raspberry Pi)             │
│  or SITL     │                        │  vehicle.py   link + commands        │
└──────────────┘                        │  telemetry.py thread-safe state      │
                                        │  safety.py    battery/GPS/fence→RTL  │
                                        │  mission.py   GUIDED waypoint flight │
                                        │  flight_log.py CSV → plot.py PNG     │
                                        │  dashboard.py Flask :8080            │
                                        └──────────────────────────────────────┘
```

A single reader thread owns the MAVLink link. Commands send a message, then wait
for `COMMAND_ACK` or for the telemetry state to change, so commands never compete
for `recv_match`.

## Quick start

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements-dev.txt
pytest                       # 35 tests, no simulator needed
```

### Run against ArduPilot SITL (Linux)

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
sim_vehicle.py -v ArduCopter --console --map -w   # first run builds (~5-10 min)
```

SITL (through MAVProxy) streams MAVLink on `udp:127.0.0.1:14550`. In another terminal:

```bash
python -m companion --connect udp:127.0.0.1:14550 \
    --mission missions/sitl_square.json --fence-radius 150 --fence-alt 60
```

Then open http://localhost:8080, and afterwards plot the log:

```bash
python -m companion.plot logs/flight_YYYYMMDD_HHMMSS.csv
```

To trigger the failsafes, run these in the MAVProxy console during flight:

| Scenario | MAVProxy command | Expected |
|---|---|---|
| GPS loss | `param set SIM_GPS1_ENABLE 0` (older builds: `SIM_GPS_DISABLE 1`) | `FAILSAFE: GPS lost` → RTL rejected → LAND |
| Low battery | `param set BATT_CAPACITY 300` (drains % quickly) | `FAILSAFE: battery low` → RTL |
| Fence | run with `--fence-radius 20` | `FAILSAFE: geofence` → RTL |

### On a Raspberry Pi

Connect the FC TELEM port to the Pi UART (TX↔RX, GND), set `SERIALx_PROTOCOL=2`
and `SERIALx_BAUD=921` on the FC, then run:

```bash
python -m companion --connect /dev/serial0,921600
```

## Options

```
--connect STR      MAVLink connection (default udp:127.0.0.1:14550)
--mission FILE     JSON mission to fly after connecting
--battery-rtl PCT  RTL at or below this battery % (default 25)
--fence-radius M   max distance from home, 0 = off
--fence-alt M      max altitude above home, 0 = off
--port N           dashboard port (default 8080)
--no-dashboard
```

The remaining thresholds, such as the GPS minimum satellites and the debounce
time, are set in `companion/config.py`.

Mission format (`alt` is optional and defaults to `takeoff_alt`):

```json
{"takeoff_alt": 15, "end": "land",
 "waypoints": [{"lat": -35.3628, "lon": 149.1652}, {"lat": -35.3632, "lon": 149.1656, "alt": 20}]}
```

## Tests

| File | What it covers |
|---|---|
| `test_telemetry.py` | MAVLink message parsing, unit scaling, "unknown" sentinels |
| `test_safety.py` | failsafe rules, debounce, geofence, RTL→LAND fallback |
| `test_mission.py` | mission file validation, step order, abort on failsafe / pilot takeover |
| `test_vehicle_link.py` | real UDP MAVLink against a fake ArduCopter: connect, ACKs, modes, arming |
| `test_logging_and_dashboard.py` | CSV format, plot output, dashboard API |

CI: GitHub Actions runs `pytest` on Python 3.10 and 3.12 for every push.

## Roadmap

- [x] Telemetry, failsafes, geofence, guided missions, CSV logs, plots, dashboard
- [ ] End-to-end tests against SITL in pytest + CI (battery 20% → RTL, fence breach → abort)
- [ ] systemd service on the Raspberry Pi
- [ ] STM32 sensor over UART → injected into telemetry/logs (C, later FreeRTOS)
- [ ] Demo video from SITL
