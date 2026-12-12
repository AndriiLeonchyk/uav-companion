# UAV Companion Computer

[![tests](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml/badge.svg)](https://github.com/AndriiLeonchyk/uav-companion/actions/workflows/tests.yml)

A companion-computer service for ArduPilot copters, written in Python with
pymavlink. It runs on a Raspberry Pi next to the flight controller and talks to
it over MAVLink.

**Status:** complete. Verified end to end in ArduPilot SITL (5 fault-injection
flight scenarios) with 69 automated tests running in CI.
A detailed project description in Ukrainian: [docs/project-overview.md](docs/project-overview.md).

What it does:

- reads telemetry (position, altitude, speed, battery, GPS, flight mode);
- flies missions in GUIDED mode: arm, take off, waypoints, land or RTL;
- runs its own failsafes on top of ArduPilot's: low battery, weak GPS and a
  lost or silent link send the copter home (RTL), no GPS fix at all lands it
  in place, and a predictive geofence turns it around near the boundary
  (overshoot under 2 m in SITL);
- hands the copter back with RTL if a mission fails or the service stops
  while it is flying in GUIDED;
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
  acts, so a short dip in the reported battery % does not abort a flight. The
  fence uses 1 s, because every second of delay is distance flown outside. Both
  are tuned in SITL and live in the config, so they can be adjusted per airframe
  (real GPS multipath and velocity noise may call for different values).
- **Predictive geofence.** The fence check estimates where the copter would stop
  if it reacted now: `d + v·t + ½·a·t² + (v + a·t)² / (2·decel)`, using only the
  velocity component pointing away from home. Flying back towards home near the
  boundary does not trigger it. `t` (reaction time, 1.5 s) is a config value;
  `decel` is read from the FC's `WPNAV_ACC` at connect (default 2.5 m/s²). Both
  must match the real airframe, or the overshoot grows. Missions whose waypoints
  or altitude lie outside the fence are rejected before arming.
- **No GPS fix means LAND, not RTL.** ArduPilot will accept RTL for a few seconds
  on its dead-reckoning estimate, but flying home on a stale position is worse
  than landing where you are. Too few satellites *with* a 3D fix still means RTL:
  the position is degraded but real, and coming home beats landing somewhere
  unknown. (`gps_min_fix` in the config sets where LAND starts.)
- **Only the autopilot's own messages count.** Telemetry and `COMMAND_ACK` are
  accepted only from the FC's system and component id, so a GCS, a gimbal or a
  second vehicle on a shared link cannot feed the failsafes.
- **Failsafe rules.** Each condition acts once per flight. If the pilot takes over
  afterwards, that condition is not re-applied (it would fight the pilot), but a
  different one, e.g. low battery after a fence trigger, still fires. If the
  vehicle is already in RTL/LAND/SMART_RTL, the failsafe is recorded but nothing
  is sent. If both RTL and LAND are rejected, the command is retried.
- **Clean shutdown on SIGTERM**, which is what `systemctl stop` sends: if the
  copter is armed in GUIDED it gets RTL first, then the flight log and the link
  are closed. The signal handler does no I/O.

### Failure modes

What happens when the companion itself, or its link, goes wrong:

| Failure | Detection | Reaction |
|---|---|---|
| FC link lost (cable, UART, UDP) | no `HEARTBEAT` for 3 s | `FAILSAFE: link lost` → RTL is attempted (it only reaches the FC if the link still works one way) |
| One message stops (e.g. `GPS_RAW_INT`) | not received for 3 s | `FAILSAFE: link lost: no GPS_RAW_INT` → RTL; old values are never trusted |
| Read errors (USB/UART unplugged) | 5 consecutive errors | port reopened with backoff, streams re-requested, critical event |
| Mission error (waypoint timeout, rejected command) | exception in the mission | RTL if still armed in GUIDED; service keeps running |
| SIGTERM / Ctrl+C in flight | signal | RTL if armed in GUIDED, then clean exit |
| Failsafe or link thread dies | main loop checks threads | critical event, exit code 1, systemd restarts the service |
| Restart in flight | starts already armed | HOME_POSITION requested from the FC; warning if the fence has no home |
| No battery % from the FC (no current sensor) | `battery_remaining` unknown | warning: set `--battery-rtl-voltage` |
| Companion crashes hard (power, kernel) | **not by the companion** | nothing commands the vehicle: a GUIDED position target has no timeout in ArduPilot |

The last row is the limit of any companion-side design. ArduPilot has no failsafe
for a lost companion (`FS_GCS` watches the GCS heartbeat, and the companion
identifies as `MAV_TYPE_ONBOARD_CONTROLLER`). Cover it on the FC side: keep a GCS
link with `FS_GCS_ENABLE` on, or run a Lua script on the FC that watches the
companion's heartbeat and switches to RTL.

## Running it

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements-dev.txt
pytest                    # 69 tests, no simulator needed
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

Open http://localhost:8080 to watch the flight. The dashboard has no
authentication and binds to `127.0.0.1` by default; pass `--host 0.0.0.0` only on
a network you trust (it shows live position and home). Afterwards, plot the log:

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

### Deploying on a Raspberry Pi

Wiring: flight controller TELEM port to the Pi UART (FC TX → Pi RX, FC RX → Pi TX,
GND to GND). On the flight controller set `SERIALx_PROTOCOL = 2` (MAVLink 2) and
`SERIALx_BAUD = 921`. On the Pi, enable the UART and disable the serial console
(`raspi-config` → Interface Options → Serial Port). Logic levels are 3.3 V on
both sides; never connect a 5 V TTL adapter to the Pi.

On Pi 3, 4 and Zero W, `/dev/serial0` is the mini-UART while Bluetooth is on. Its
baud rate follows the core clock and is unreliable at 921600, so give the PL011
UART to the GPIO pins by adding `dtoverlay=disable-bt` to `/boot/firmware/config.txt`
(older images: `/boot/config.txt`) and reboot.

Telemetry rates on a real serial port come from the FC's `SRx_*` parameters, which
may be 0. The companion also requests each message it needs with
`MAV_CMD_SET_MESSAGE_INTERVAL`; if a message still does not arrive, raise the
matching `SRx_` stream (x = the serial port number) on the FC.

```bash
python -m companion --connect /dev/serial0,921600 --battery-rtl-voltage 14.0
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
--battery-rtl-voltage V
                   RTL below this pack voltage, 0 = off (default). Needed when
                   the FC reports no battery %, e.g. without a current sensor
--fence-radius M   max distance from home, 0 = off
--fence-alt M      max altitude above home, 0 = off
--host ADDR        dashboard bind address (default 127.0.0.1)
--port N           dashboard port (default 8080)
--no-dashboard
--log-dir DIR      where flight logs go (default logs/)
```

Other thresholds (GPS minimum satellites, debounce times, link timeout, reaction
time, how many flight logs to keep) live in [`companion/config.py`](companion/config.py).

Plotting needs matplotlib, which is in `requirements-dev.txt` only: the Pi does
not need it. Dependencies are pinned so a rebuild cannot change behaviour.

Mission format (`alt` is metres above home, optional, defaults to `takeoff_alt`, must be positive):

```json
{"takeoff_alt": 15, "end": "land",
 "waypoints": [{"lat": -35.3628, "lon": 149.1652}, {"lat": -35.3632, "lon": 149.1656, "alt": 20}]}
```

## Testing

I test on three levels.

| Level | Where | What it checks |
|---|---|---|
| Unit | `test_safety.py`, `test_telemetry.py`, `test_mission.py`, `test_geo.py` | failsafe rules and debounce, lost link and stale messages, retries and once-per-condition rules, MAVLink parsing and source filtering, mission validation, fence checks and hand-back on errors, geodesy |
| Fake autopilot | `test_vehicle_link.py`, `test_service_shutdown.py` | real UDP MAVLink against a minimal fake ArduCopter: heartbeat, ACKs, modes, arming, parameters, reopening a failing port; the service stopping cleanly on SIGTERM, and handing a flying copter back with RTL |
| SITL | `tests/sitl/test_failsafe_sitl.py` | full flights in ArduPilot SITL with injected faults |

CI (GitHub Actions) runs the unit and fake-autopilot tests on Python 3.10 and 3.12
on every push. The SITL tests need a running simulator:

```bash
# terminal 1, in the ardupilot checkout (no MAVProxy: the test is the only client)
Tools/autotest/sim_vehicle.py -v ArduCopter --no-rebuild --no-mavproxy -w
# terminal 2, in this repository (add UAV_DASHBOARD=8080 to watch the flights)
UAV_SITL=tcp:127.0.0.1:5760 pytest tests/sitl -v -s     # about 5 minutes
```

Each SITL test takes off, flies out, injects one fault and checks the result:

| Test | Fault | Requirement | Result |
|---|---|---|---|
| low battery | `MAV_CMD_BATTERY_RESET` to 20% | RTL after the 3 s debounce, land at home | RTL after 3.4 s, landed 0.03 m from home |
| short battery dip | 20% for 1 s, then 90% | no reaction | flight continues |
| weak GPS | `SIM_GPS1_NUMSATS = 4` | RTL, land at home | RTL after 3.8 s, landed 0.03 m from home |
| GPS loss | `SIM_GPS1_ENABLE = 0` | the companion commands LAND before ArduPilot's EKF failsafe, never RTL | companion LAND after 3.6 s, before `EKF Failsafe` |
| geofence 30 m | head for a point 150 m away | overshoot under 5 m, land at home | max 31.3 m from home (1.3 m overshoot), landed at home |

### Bugs the tests found

These are the ones I found by testing against the simulator and real processes,
not by reading the code. Each one now has a regression test.

1. **Position 0,0 before GPS fix.** ArduPilot sends lat/lon = 0 until the EKF has
   a position. The flight track started in the Atlantic. Now treated as unknown.
2. **Geofence overshoot of 55 m.** With the same 3 s debounce as the battery, the
   copter flew 55 m past a 30 m fence. Overshoot past the fence after each fix:
   separate 1 s debounce 35 m, predicting the stopping point from speed 8 m,
   adding the measured acceleration (the copter was still speeding up) 1.3 m.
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

## Scope

All flight testing was done in ArduPilot SITL, which runs the same ArduCopter
firmware as a real flight controller. The Raspberry Pi deployment (UART wiring,
FC parameters, systemd unit) is documented above; thresholds such as debounce,
reaction time and braking are config values to tune for a specific airframe.

Possible extensions:

- an FC-side Lua script that switches to RTL if the companion's heartbeat stops;
- running the SITL scenarios in CI inside a Docker image with ArduPilot;
- an STM32 sensor node on a second UART (C, FreeRTOS) feeding telemetry and logs.

## License

MIT
