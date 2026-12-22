# ArduFleet
By Kieran Wood <kieran.wood@manchester.ac.uk>, Aerospace Systems Lab, The University of Manchester.

Fly mixed fleets of ArduPilot vehicles from short Python scripts.

> **Warning: use at your own risk.** ArduFleet has only been tested in ArduPilot SITL simulation, not on real vehicles. It can arm motors and fly aircraft. You stay responsible for every vehicle it controls: keep a pilot ready to take over with a transmitter, set up each vehicle's own failsafes, and follow your local flying rules. The software comes with no warranty (see [LICENSE](LICENSE)).

The code is in `ardufleet/`. ArduFleet was called CoDrone until December 2026. It is not an official ArduPilot project.

```python
def main(fleet):
    drone, rover = fleet.vehicle(20), fleet.vehicle(30)
    fleet.arm()                 # check-in: nobody arms until both are ready
    drone.takeoff(20)
    rover.goto(52.8165, -4.1240, speed=3, wait=False)
    drone.follow(rover, alt=20, seconds=60)
    fleet.rtl()
```

**On Windows, double-click `ArduFleet.bat`.** From then until you quit, it keeps track of every vehicle on the network and logs them (see [The roster](#the-roster)). While it waits, a status table of the vehicles prints every 10 s. Type O and Enter for the missions: it asks which to fly, then asks you to type FLY. The status tables pause from O until you're back, so a question never scrolls away while it waits for you. The first time, it makes its own Python environment in `.venv` and installs pymavlink, which needs the internet. Edit the `CONN` line at the top of the bat to change where the router is.

**On Linux or macOS, or from any terminal**, with Python 3.10 or newer (tested on 3.14):

```
pip install -r requirements.txt
python -m ardufleet                                   # the same menu as the bat
python -m ardufleet list                              # who is on the network
python -m ardufleet watch                             # track and log every vehicle until Ctrl-C, commanding nothing
python -m ardufleet fly missions/demo_copter.py 20    # fly a script (asks you to type FLY first)
python -m ardufleet log logs/<run folder>             # read back what happened
```

## Connecting to vehicles
ArduFleet connects to one MAVLink router port (default `tcp:127.0.0.1:16000`; change it with `--conn` or the `ARDUFLEET_CONN` environment variable). It uses system ID 254.

A purpose-built router is planned. Until then, use [mavp2p](https://github.com/bluenviron/mavp2p) (MIT licence):

1. Download the file for your system from the [mavp2p releases page](https://github.com/bluenviron/mavp2p/releases) (tested with v1.3.4) and unpack it. It's a single program; you can put it in this folder.
2. Start it with the vehicles' links in and a TCP port for ArduFleet out. For vehicles sending telemetry to UDP port 14550 on this computer:
   ```
   mavp2p udps:0.0.0.0:14550 tcps:127.0.0.1:16000
   ```
   Other links: `serial:COM3:57600` (Windows) or `serial:/dev/ttyUSB0:57600` (Linux) for a radio, `tcpc:192.168.1.10:5760` to connect out to a vehicle. List as many as you need.
3. Run ArduFleet with its default connection.

Run only one router per set of vehicles. Two routers that both reach the same vehicles forward each other's messages in a loop.

For the [ardupilot-multi-sim](https://github.com/aerospace-systems-lab/ardupilot-multi-sim) simulator, which has its own router, use `--conn tcp:127.0.0.1:14555`. That leaves 14554 for Mission Planner and 14553 for [FleetView](https://github.com/aerospace-systems-lab/fleetview).

## The roster
ArduFleet keeps a list of everything it hears: the roster. The menu and `watch` keep it from launch until you quit, whether or not a mission is flying. While the menu waits, a status table every 10 s (`ARDUFLEET_STATUS`) shows each vehicle's mode, armed state, battery, GPS and how long ago it was last heard, plus the router connection and how many threads are running. Ground stations and routers on the network are listed on one line at the end.

* A system joins the roster on its **first message of any kind**. Its heartbeat then says what it is, and its position, battery, GPS and mode fill in as they arrive. Until then it shows as `?`.
* A vehicle is **new** for its first 10 s, then **active**, and **dormant** after 10 s with nothing heard. If it's heard again, it's active again.
* Dormant vehicles **stay on the list, tagged dormant**, unless you set `FORGET` in the bat (or `--forget S`, or the `ARDUFLEET_FORGET` environment variable) to drop them after that many seconds of silence. A vehicle that was armed when last heard, or that a mission is using, is never dropped.
* If an ID comes back as a different kind of vehicle (a restarted simulator), it's treated as a new arrival.
* Quadplanes mostly call themselves plain planes. The roster calls one a VTOL once it reports a VTOL state (in flight), or once its `Q_ENABLE` parameter is read, which ArduFleet does once for each plane it hears.
* `STATUS` in the bat (or `ARDUFLEET_STATUS`, or `--status S` for `watch`) sets how often the table prints. 0 turns it off.
* Otherwise the roster only listens. It sends nothing to vehicles except the parameter reads and data rates a mission asks for.

### Using the roster in your own program
[`ardufleet/roster.py`](ardufleet/roster.py) stands alone: it needs only Python and pymavlink, nothing else from ArduFleet, so any program that listens to a MAVLink network can use it (or copy the one file):

```python
from ardufleet.roster import listen

roster = listen('tcp:127.0.0.1:14553', sysid=253)      # connects, and keeps trying if it can't
for c in roster.vehicles():
    print(c.sysid, c.kind, c.mode, c.lat, c.lon, c.alt, c.heading, c.battery, c.age('position'))
print(roster.table())
```

Every value keeps its last reading, so check its age before trusting it: `c.age('position')` is the seconds since the last position (`inf` if never), and `c.fresh('position')` says whether that's recent enough. The groups are `any`, `heartbeat`, `position`, `battery`, `gps` and `landed`. `listen()` also takes `forget_s`, `on_event(kind, sysid, text)` to hear about arrivals, departures and changes, and `events_to='roster_events.txt'` to keep them in a small text file (see [Logs](#logs)). The roster itself sends nothing; its connection sends a ground-station heartbeat once a second, and whatever you send with `roster.link.mav.<message>_send(...)`. To feed it from a connection of your own instead, make a `Roster()` and call `roster.feed(msg)` with every message, and `roster.tick()` a few times a second.

[FleetView](https://github.com/aerospace-systems-lab/fleetview) uses this file, running its own roster as a separate program on its own connection (ID 253). Running both gives an independent second view: if they disagree about a vehicle, one of the links has a problem.

## Commands
Each one waits until it has finished, or raises an error. Add `wait=False` to carry on at once; you get a task back with `.wait()` and `.done`.

| | copter | plane | vtol | rover | boat | sub |
|---|---|---|---|---|---|---|
| `arm()` | props may spin | arms | props may spin | arms | arms | arms, no GPS check |
| `takeoff(alt)`, once armed | climbs | straight ahead, then circles | climbs | error | error | error |
| `goto(lat, lon, alt, speed)` | hovers there | circles there | flies like a plane, then hovers there * | stops | stays there | error |
| `hold()` | GUIDED at the current position | circles ** | as a quad, hovers in GUIDED; as a plane, circles | stops | LOITER | holds its depth |
| `land()` | lands here | its landing plan, or AUTOLAND | lands vertically here | error | error | surfaces |
| `rtl()` *** | returns and lands | returns and circles | returns and circles, or lands if `Q_RTL_MODE` says so | returns | returns | surfaces |

\* **Quadplanes need `Q_GUIDED_MODE = 1`** and won't arm through ArduFleet without it. ArduFleet never changes the setting itself. With 0, ArduPilot flies off as a plane when a hovering quadplane is given a GUIDED target, so it can't hold in place.

\** `hold()` during a plane's takeoff climbs straight ahead to 20 m before turning. Above 20 m it turns at once.

\*** `rtl()` only switches the vehicle to its own RTL mode. The vehicle's settings decide the height, route and landing. A plane or quadplane may turn at low height just after takeoff, unless `RTL_CLIMB_MIN` is set on it.

* **`fleet.arm()` is the team check-in.** It waits until every vehicle the script uses is ready (GPS, position, battery, pre-arm checks), then arms them together. If one isn't ready within 90 s, nobody is armed and the error says who and why. If one won't arm, the others are disarmed again. Give it vehicles to check only those.
* **Arming is always a separate step.** `takeoff()` and `goto()` refuse if the vehicle isn't armed. `arm()` runs the safety checks and doesn't choose a mode, so the sticks may be live. Copters disarm themselves after about 10 s on the ground, so take off promptly.
* **`takeoff()` always climbs to at least 10 m (copter, VTOL) or 20 m (plane)**, even if you ask for less. To fly lower, `goto()` a lower height next. A `goto()` given during the climb waits for the climb to finish.
* **Subs are assumed to have no position**, so there's no `goto` or `follow`, and nothing checks their GPS. Not tried on a real sub.
* Also `disarm()`, `wait_ready()`, `follow(other, alt, seconds, north, east)` and, for a VTOL, `transition('plane')` or `transition('hover')`.
* `fleet.hold()`, `fleet.land()`, `fleet.rtl()`, `fleet.wait(task, ...)`, `fleet.sleep(s)` and `fleet.set_limits(max_alt=60)`.
* Read `lat, lon, alt, speed, heading, mode, armed, airborne, battery, errors, last_error, state` and more from a vehicle.
* Heights are metres above home. `offset(lat, lon, north, east)` gives a point some metres away.
* `copter.hold('loiter')` uses LOITER instead. LOITER obeys the sticks: with the throttle stick at the bottom the copter descends (17 m in 8 s in SITL), so ArduFleet uses GUIDED instead if it sees a low stick.

## When something goes wrong
* **Any vehicle error holds every vehicle the script has used**, and raises the error in the script. Further movement is refused until `fleet.clear_faults()`; `hold`, `land`, `rtl` and `disarm` always work. Errors stay in `vehicle.errors`.
* **The script runs in its own process.** If it raises, exits, hangs past `--timeout`, or crashes Python, or you press Ctrl-C, ArduFleet holds everything and asks what to do next. When ArduFleet itself stops the script (a fault or a hold), it prints the reason in one line, `Mission stopped: ...`, not a traceback.
* **`hold`, `land` and `rtl` jump the queue** and repeat 5 times a second until the vehicle's heartbeat shows the new mode.
* **If a pilot or ground station changes a vehicle's mode**, ArduFleet leaves that vehicle alone, holds the others and tells the script. `vehicle.take_control()` takes it back.
* **If the link to a vehicle drops for 5 s**, everything is held. ArduFleet keeps sending that vehicle its hold until it gets through, using a fresh position once it hears one.
* **Every command is checked against the vehicle's type just before it goes out.** If an ID comes back as a different type of vehicle (a simulator restarted with other vehicles, or IDs reused), ArduFleet sends it nothing more, holds the others and tells the script (`WrongVehicle`). `fleet.vehicle(id, kind=...)` likewise refuses a vehicle that isn't that kind (a quadplane calling itself a plane, or a rover a boat, still counts).
* A vehicle already landing or returning is left to finish. A copter that's armed on the ground is disarmed, not held.
* Disarm is never forced.

## What it can't do
* **If this computer or the router dies, only the autopilot's own failsafe can help.** ArduFleet warns when a vehicle's failsafe isn't watching it. To fix it, set the vehicle's ground station failsafe on, watching ID 254.
* There is no general collision avoidance. Only `follow` checks separation. Give vehicles different heights, and different RTL heights.
* Planes and VTOLs can't `follow` yet.

## Logs
The menu writes a session log in `logs/`, from launch to quit: every vehicle's state twice a second, arrivals, departures, mode changes and vehicle messages, plus everything from each mission flown. `watch` writes the same kind of log.

Each mission also gets its own folder in `logs/` holding `events.jsonl` (every call, send, retry, ACK, confirmation, mode change, vehicle text and error, plus position, attitude, mode, battery and GPS twice a second) and a copy of the script. Add `--all` to `ardufleet log` to see the state lines, or `--id 20` for one vehicle.

The session or `watch` folder (or, with `ardufleet fly`, the mission folder) also has `roster_events.txt`, a plain-text line for each vehicle joining, being identified, going dormant, waking or being forgotten, and for the router connection going up or down. It isn't a telemetry log and is usually a few hundred bytes to a few KB: safe to ignore, but worth attaching to a bug report. FleetView writes the same file in the same format, so the two independent rosters can be compared:

```
2026-12-22 14:03:10.512  started     --  own IDs 254, dormant after 10 s, forgotten never
2026-12-22 14:03:10.519  link        --  connected to router at tcp:127.0.0.1:14555 as ID 254
2026-12-22 14:03:10.744  joined       1  heard a copter
2026-12-22 14:03:11.020  joined       3  heard ID 3, not identified yet
2026-12-22 14:03:11.901  identified   3  a plane
2026-12-22 14:03:12.130  identified   3  a VTOL (Q_ENABLE is set)
2026-12-22 14:09:47.302  dormant      1  nothing heard for 10 s, kept on the list
```

## Tests
```
python -m unittest tests.test_offline                                   # no vehicles needed, about 90 s
python -m ardufleet fly tests/sitl/copter.py 2 --conn tcp:127.0.0.1:14555  # needs the simulator
```
The tests in `tests/sitl/` assume the [ardupilot-multi-sim](https://github.com/aerospace-systems-lab/ardupilot-multi-sim) simulator, with its parameter files (for example `Q_GUIDED_MODE = 1` and `Q_RTL_MODE = 1` on quadplanes, `RTL_CLIMB_MIN = 20` on planes). Give each test the system IDs of vehicles it can use; IDs start at 2. Run one test per vehicle at a time.

## Citing
If you use ArduFleet in research, please cite it: see [CITATION.cff](CITATION.cff), or the "Cite this repository" button on GitHub.

## Licence
Copyright (c) 2025-2026 Kieran Wood <kieran.wood@manchester.ac.uk> and The University of Manchester (Aerospace Systems Lab).

Free for non-commercial use, such as research, teaching and personal projects, under the [PolyForm Noncommercial License 1.0.0](LICENSE). Universities, public research organisations, charities and government bodies may use it for any purpose. Companies need a separate commercial licence: ask the copyright holders.

ArduFleet uses [pymavlink](https://github.com/ArduPilot/pymavlink) (LGPL 3.0), installed separately by pip.
