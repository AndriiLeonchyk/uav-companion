# UAV Companion Computer

[![tests](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml/badge.svg)](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml)

Companion-computer service for ArduPilot drones, written in Python. It runs on a
Raspberry Pi next to the flight controller (or on a PC against the SITL simulator)
and connects over MAVLink.

- **Telemetry:** GPS, altitude, speed, battery and flight mode, read with `pymavlink`.
- **Independent failsafes:** low battery, weak GPS and a geofence (radius / max
  altitude) trigger **RTL**. With no GPS fix at all the vehicle **LANDs** in place
  (flying home on a stale estimate is worse); a rejected RTL also falls back to LAND.
- **Predictive geofence:** reacts when the point where the copter *would stop*
  (current speed and acceleration away from home, reaction delay, braking distance)
  is outside the fence, not when it is already outside.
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
pytest                       # 47 tests, no simulator needed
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

To trigger the failsafes by hand, run these in the MAVProxy console during flight:

| Scenario | MAVProxy command | Expected |
|---|---|---|
| Weak GPS | `param set SIM_GPS1_NUMSATS 4` | `FAILSAFE: GPS lost` → RTL |
| GPS loss | `param set SIM_GPS1_ENABLE 0` | `FAILSAFE: GPS lost` → LAND in place |
| Low battery | `batreset 1 20` | `FAILSAFE: battery low` → RTL |
| Fence | run with `--fence-radius 30` | `FAILSAFE: geofence` → RTL |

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

Three levels: pure logic, a fake autopilot over real UDP MAVLink, and full
flights in ArduPilot SITL.

| File | What it covers |
|---|---|
| `test_telemetry.py` | MAVLink message parsing, unit scaling, "unknown" sentinels |
| `test_safety.py` | failsafe rules, debounce, geofence, RTL→LAND fallback |
| `test_mission.py` | mission file validation, step order, abort on failsafe / pilot takeover |
| `test_vehicle_link.py` | real UDP MAVLink against a fake ArduCopter: connect, ACKs, modes, arming, params |
| `test_logging_and_dashboard.py` | CSV format, plot output, dashboard API |

| `sitl/test_failsafe_sitl.py` | end-to-end flights in SITL with injected faults (below) |

CI: GitHub Actions runs `pytest` on Python 3.10 and 3.12 for every push.

### Failsafe tests in SITL

Each test takes off, flies out, injects one fault through SITL parameters or
MAVLink commands, and checks what the companion does:

```bash
# terminal 1 (ardupilot checkout): SITL without MAVProxy, the test is the only client
Tools/autotest/sim_vehicle.py -v ArduCopter --no-mavproxy -w
# terminal 2
UAV_SITL=tcp:127.0.0.1:5760 pytest tests/sitl -v -s       # ~5 min
```

| Test | Fault injected | Requirement | Result (SITL) |
|---|---|---|---|
| low battery | `MAV_CMD_BATTERY_RESET` to 20% | RTL after the 3 s debounce, land at home | RTL after 3.2 s, landed 0.01 m from home |
| short battery dip | 20% for 1 s, then back to 90% | no reaction | flight continues |
| weak GPS | `SIM_GPS1_NUMSATS=4` | RTL, land at home | RTL after 3.8 s, landed 0.05 m from home |
| total GPS loss | `SIM_GPS1_ENABLE=0` | LAND in place, never RTL | LAND after 3.6 s |
| geofence 30 m | fly towards a point 150 m away | stay within 5 m of the fence, RTL home | max 31.3 m from home, landed at home |

What the SITL tests found (each now has a regression unit test):

1. **Fence overshoot of 55 m.** The 3 s debounce meant for noisy battery readings
   also delayed the fence. At ~10 m/s that is 30+ m plus braking.
   → separate 1 s fence debounce (35 m), then a **predictive** fence using
   speed away from home and braking distance (8 m), then also the measured
   acceleration, because the copter was still speeding up (1.3 m).
2. **RTL commanded without GPS.** ArduPilot accepted RTL on its dead-reckoning
   estimate; only its own EKF failsafe switched to LAND later.
   → with no fix the companion now LANDs directly.
3. **A test that could not fail.** Events from earlier tests were still in the
   shared store, so the GPS-loss check could pass on an old event.
   → each test only looks at events newer than its own start.

## Roadmap

- [x] Telemetry, failsafes, geofence, guided missions, CSV logs, plots, dashboard
- [x] End-to-end failsafe tests against SITL in pytest (battery, GPS, geofence)
- [ ] Run the SITL tests in CI (Docker)
- [ ] systemd service on the Raspberry Pi
- [ ] STM32 sensor over UART → injected into telemetry/logs (C, later FreeRTOS)
- [ ] Demo video from SITL
