# UAV Companion Computer

[![tests](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml/badge.svg)](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml)

A companion-computer service for ArduPilot copters, written in Python with
pymavlink. It is meant to run on a Raspberry Pi next to the flight controller
and talk to it over MAVLink. I develop and test it against ArduPilot SITL.

What it does:

- reads telemetry (position, altitude, speed, battery, GPS, flight mode);
- flies missions in GUIDED mode: arm, take off, waypoints, land or RTL;
- runs its own failsafes on top of ArduPilot's: low battery and weak GPS
  send the copter home (RTL), no GPS fix at all lands it in place, and a
  geofence brings it back before it crosses the boundary;
- writes a CSV flight log and plots it;
- serves a small web dashboard with live values, events and the flight track.

![Flight plot of the square mission in SITL](docs/flight_plot.png)

*Square mission in SITL: take off to 15 m, four waypoints, climb to 20 m on the
last one, land. Dashed lines are flight mode changes.*

## How it is built

```
┌──────────────┐  MAVLink (UART / UDP / TCP)  ┌───────────────────────────────────┐
│ ArduPilot FC │ ◄──────────────────────────► │ companion                         │
│  or SITL     │                              │  vehicle.py    link + commands    │
└──────────────┘                              │  telemetry.py  thread-safe state  │
                                              │  safety.py     failsafes          │
                                              │  mission.py    GUIDED waypoints   │
                                              │  flight_log.py CSV, plot.py PNG   │
                                              │  dashboard.py  Flask, port 8080   │
                                              └───────────────────────────────────┘
```

A few decisions worth explaining:

- **One reader thread owns the link.** Everything that arrives goes through it
  into `TelemetryStore`. Commands only send and then wait for `COMMAND_ACK`,
  `PARAM_VALUE` or a state change, so two commands never fight over `recv_match`.
- **The failsafe logic is a pure function.** `SafetyMonitor.evaluate(telemetry, now)`
  takes a snapshot and a timestamp and returns a reason or `None`, so it can be
  unit-tested without threads or a simulator.
- **Debounce.** A condition has to hold for 3 s before the battery or GPS failsafe
  acts, so a voltage spike does not abort a flight. The fence uses 1 s, because
  position is not noisy and every second of delay is distance flown outside.
- **Predictive geofence.** The fence check estimates where the copter would stop
  if it reacted now: `d + v·t + ½·a·t² + (v + a·t)² / (2·decel)`, using only the
  velocity component pointing away from home. Flying back towards home near the
  boundary does not trigger it.
- **No GPS fix means LAND, not RTL.** ArduPilot will accept RTL for a few seconds
  on its dead-reckoning estimate, but flying home on a stale position is worse
  than landing where you are.
- **Clean shutdown on SIGTERM**, which is what `systemctl stop` sends: the flight
  log and the link are closed properly. The signal handler does no I/O.

## Running it

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements-dev.txt
pytest                    # 50 tests, no simulator needed
```

### With ArduPilot SITL

Build SITL once (Ubuntu):

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
./waf configure --board sitl && ./waf copter
```

Start the simulator (with MAVProxy it forwards MAVLink to UDP 14550):

```bash
Tools/autotest/sim_vehicle.py -v ArduCopter --console --map
```

Then, in this repository:

```bash
python -m companion --connect udpin:127.0.0.1:14550 \
    --mission missions/sitl_square.json --fence-radius 150 --fence-alt 60
```

Open http://localhost:8080 to watch the flight. Afterwards, plot the log:

```bash
python -m companion.plot logs/flight_YYYYMMDD_HHMMSS.csv
```

To trigger the failsafes by hand, type these in the MAVProxy console during a flight:

| Scenario | MAVProxy command | What happens |
|---|---|---|
| Weak GPS | `param set SIM_GPS1_NUMSATS 4` | `FAILSAFE: GPS lost` → RTL |
| GPS loss | `param set SIM_GPS1_ENABLE 0` | `FAILSAFE: GPS lost` → LAND in place |
| Low battery | `batreset 1 20` | `FAILSAFE: battery low` → RTL |
| Geofence | run with `--fence-radius 30` and fly out | `FAILSAFE: geofence` → RTL |

### On a Raspberry Pi

Wiring: flight controller TELEM port to the Pi UART (FC TX → Pi RX, FC RX → Pi TX,
GND to GND). On the flight controller set `SERIALx_PROTOCOL = 2` (MAVLink 2) and
`SERIALx_BAUD = 921`. On the Pi, enable the UART and disable the serial console
(`raspi-config` → Interface Options → Serial Port).

```bash
python -m companion --connect /dev/serial0,921600
```

To start it on boot, use the systemd unit in [`deploy/uav-companion.service`](deploy/uav-companion.service):

```bash
sudo cp deploy/uav-companion.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now uav-companion
journalctl -u uav-companion -f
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
--log-dir DIR      where flight logs go (default logs/)
```

Other thresholds (GPS minimum satellites, debounce times, braking deceleration)
live in [`companion/config.py`](companion/config.py).

Mission format (`alt` is metres above home, optional, defaults to `takeoff_alt`, must be positive):

```json
{"takeoff_alt": 15, "end": "land",
 "waypoints": [{"lat": -35.3628, "lon": 149.1652}, {"lat": -35.3632, "lon": 149.1656, "alt": 20}]}
```

## Testing

I test on three levels.

| Level | Where | What it checks |
|---|---|---|
| Unit | `test_safety.py`, `test_telemetry.py`, `test_mission.py`, `test_geo.py` | failsafe rules and debounce, MAVLink parsing and "unknown" values, mission validation and abort, geodesy |
| Fake autopilot | `test_vehicle_link.py`, `test_service_shutdown.py` | real UDP MAVLink against a minimal fake ArduCopter: heartbeat, ACKs, modes, arming, parameters; the service process stopping cleanly on SIGTERM |
| SITL | `tests/sitl/test_failsafe_sitl.py` | full flights in ArduPilot SITL with injected faults |

CI (GitHub Actions) runs the unit and fake-autopilot tests on Python 3.10 and 3.12
on every push. The SITL tests need a running simulator:

```bash
# terminal 1, in the ardupilot checkout (no MAVProxy: the test is the only client)
Tools/autotest/sim_vehicle.py -v ArduCopter --no-mavproxy -w
# terminal 2, in this repository (add UAV_DASHBOARD=8080 to watch the flights)
UAV_SITL=tcp:127.0.0.1:5760 pytest tests/sitl -v -s     # about 5 minutes
```

Each SITL test takes off, flies out, injects one fault and checks the result:

| Test | Fault | Requirement | Result |
|---|---|---|---|
| low battery | `MAV_CMD_BATTERY_RESET` to 20% | RTL after the 3 s debounce, land at home | RTL after 3.4 s, landed 0.02 m from home |
| short battery dip | 20% for 1 s, then 90% | no reaction | flight continues |
| weak GPS | `SIM_GPS1_NUMSATS = 4` | RTL, land at home | RTL after 3.8 s, landed 0.05 m from home |
| GPS loss | `SIM_GPS1_ENABLE = 0` | LAND in place, never RTL | LAND after 3.6 s |
| geofence 30 m | head for a point 150 m away | stay within 5 m of the fence, land at home | max 31.3 m from home, landed at home |

### Bugs the tests found

These are the ones I found by testing against the simulator and real processes,
not by reading the code. Each one now has a regression test.

1. **Position 0,0 before GPS fix.** ArduPilot sends lat/lon = 0 until the EKF has
   a position. The flight track started in the Atlantic. Now treated as unknown.
2. **Geofence overshoot of 55 m.** With the same 3 s debounce as the battery, the
   copter flew 55 m past a 30 m fence. A separate 1 s debounce brought it to 35 m,
   predicting the stopping point from speed to 8 m, and adding the measured
   acceleration (the copter was still speeding up) to 1.3 m.
3. **RTL without GPS.** After GPS loss the companion asked for RTL and ArduPilot
   accepted it on dead reckoning; only ArduPilot's own EKF failsafe landed the copter.
   Now the companion lands directly when there is no fix.
4. **Unclean stop on SIGTERM.** At first SIGTERM killed the process without closing
   the flight log. My first handler then hung about half the time: the signal
   arrived while the main thread was writing a log line, the handler logged too,
   the reentrant write raised inside `logging`, and the exit got swallowed. The
   handler now does no I/O.
5. **Two broken tests.** One could pass on an event left over from an earlier test;
   another was flaky because it read the failsafe reason after the monitor had
   already reset it on landing.

## Roadmap

- [x] Telemetry, guided missions, CSV logs, plots, dashboard
- [x] Battery, GPS and predictive geofence failsafes
- [x] End-to-end failsafe tests in SITL
- [x] systemd unit with clean shutdown
- [ ] Run the SITL tests in CI (Docker)
- [ ] Raspberry Pi + flight controller bench test over UART
- [ ] STM32 sensor node over UART (C, later FreeRTOS), data in telemetry and logs

## License

MIT
