# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Who's out there on a MAVLink network, and roughly what each one is doing.

This file stands alone: it needs only the Python standard library and pymavlink, nothing else from
ArduFleet, so other programs (FleetView, a logger, your own ground station) can use it, or copy it.

    from ardufleet.roster import listen

    roster = listen('tcp:127.0.0.1:14553', sysid=253)      # connects, and keeps trying if it can't
    for c in roster.vehicles():
        print(c.sysid, c.kind, c.mode, c.lat, c.lon, c.alt, c.battery, c.age('position'))
    print(roster.table())

A system joins the roster on its first message of any kind: its system ID is all that's needed. The rest
fills in as it arrives. A heartbeat says what it is (`kind`: 'copter', 'plane', 'vtol', 'rover', 'boat',
'sub', 'gcs' or 'other'; None until then), and position, battery, GPS and mode come from their own
messages. Every value keeps its last known reading, so check how old it is before trusting it:

    c.age('position')       seconds since the last position (inf if never). Also 'any', 'heartbeat',
                            'battery', 'gps' and 'landed'
    c.fresh('position')     heard recently enough to trust (limits in FRESH_S)

Each system is 'new' (first heard in the last NEW_S seconds), 'active', or 'dormant' (nothing heard for
DORMANT_S). Dormant ones stay on the list, tagged, unless `forget_s` is set: then they're dropped after
that long, except while armed or in `in_use`.

Optionally the roster keeps a small text file of its events (`events_to=`): who joined, was identified,
went quiet, came back or was forgotten, and the connection going up and down. One line each, so a few
hundred bytes to a few KB a run: there to help with a bug report, and safe to ignore or delete. It is not a
telemetry log.

The roster itself sends nothing. `Link`, the connection, sends only a heartbeat once a second (so routers
and vehicles see a ground station), plus whatever you send with `link.send` or `link.mav`.
"""
import atexit
import collections
import os
import threading
import time

os.environ['MAVLINK20'] = '1'       # set before pymavlink makes its first connection: MAVLink 2
from pymavlink import mavutil       # noqa: E402

mav = mavutil.mavlink

DORMANT_S = 10.0
NEW_S = 10.0
FRESH_S = {'any': 3.0, 'heartbeat': 3.0, 'position': 3.0, 'battery': 10.0, 'gps': 5.0, 'landed': 5.0}
RATE_WINDOW_S = 5.0
# What goes in the events file: comings and goings, not mode changes, arming or telemetry
FILED = ('joined', 'identified', 'dormant', 'awake', 'forgotten', 'link', 'warning')

COPTER_TYPES = {mav.MAV_TYPE_QUADROTOR, mav.MAV_TYPE_COAXIAL, mav.MAV_TYPE_HELICOPTER, mav.MAV_TYPE_HEXAROTOR,
                mav.MAV_TYPE_OCTOROTOR, mav.MAV_TYPE_TRICOPTER, mav.MAV_TYPE_DODECAROTOR}
VTOL_TYPES = set(range(19, 26))
VEHICLES = ('copter', 'plane', 'vtol', 'rover', 'boat', 'sub')
MODES = {'copter': mavutil.mode_mapping_acm, 'plane': mavutil.mode_mapping_apm, 'vtol': mavutil.mode_mapping_apm,
         'rover': mavutil.mode_mapping_rover, 'boat': mavutil.mode_mapping_rover, 'sub': mavutil.mode_mapping_sub}
NAMES = {'copter': 'a copter', 'plane': 'a plane', 'vtol': 'a VTOL', 'rover': 'a rover', 'boat': 'a boat',
         'sub': 'a sub', 'gcs': 'a ground station', 'other': 'something that is not a vehicle'}


def kind_of(mav_type, autopilot=mav.MAV_AUTOPILOT_GENERIC):
    """What a heartbeat's type means here: one of VEHICLES, 'gcs' or 'other'"""
    if mav_type == mav.MAV_TYPE_GCS:
        return 'gcs'
    if autopilot == mav.MAV_AUTOPILOT_INVALID:
        return 'other'              # a camera, gimbal, companion computer or router
    if mav_type in COPTER_TYPES:
        return 'copter'
    if mav_type in VTOL_TYPES:
        return 'vtol'
    return {mav.MAV_TYPE_FIXED_WING: 'plane', mav.MAV_TYPE_GROUND_ROVER: 'rover',
            mav.MAV_TYPE_SURFACE_BOAT: 'boat', mav.MAV_TYPE_SUBMARINE: 'sub'}.get(mav_type, 'other')


class Contact:
    """
    One system on the network, by system ID. Anything not heard yet is None (or 0 for the MAVLink states,
    whose 0 means undefined). Once a heartbeat names the system's autopilot component, only that
    component's messages count: a camera or gimbal on the same system ID doesn't move the vehicle.
    """
    GPS_FALLBACK = True     # take a position from GPS_RAW_INT when the system never sends GLOBAL_POSITION_INT

    def __init__(self, sysid):
        self.sysid = sysid
        self.compid = None              # the autopilot component, once a heartbeat says which
        self.components = {}            # compid -> MAV_TYPE, from each component's heartbeat
        self.mav_type = self.autopilot = None
        self.kind = None                # see kind_of(); None until a heartbeat arrives
        self.mode_names = {}
        self.mode_number = self.base_mode = self.system_status = None
        self._mode_text = None
        self.armed = None
        self.lat = self.lon = self.alt = self.alt_msl = None    # alt is above home, alt_msl above sea level
        self.vn = self.ve = self.climb = 0.0
        self.heading = self.speed = self.airspeed = None
        self.battery = self.voltage = None                      # %, volts
        self.gps_fix = self.satellites = self.hdop = None
        self.landed_state = self.vtol_state = 0
        self.first_heard = time.monotonic()
        self.updated = {}               # group -> time.monotonic() of its last message
        self.messages = 0               # counted messages since it joined
        self.rate = 0.0                 # messages per second, over the last RATE_WINDOW_S
        self.seen = set()               # message types heard
        self._counts = collections.deque(maxlen=int(RATE_WINDOW_S) + 1)
        self._hdg_from_position = False

    # --- reading -------------------------------------------------------------------------------
    def age(self, what='any'):
        """Seconds since a group was last heard ('any', 'heartbeat', 'position', ...), inf if never.
        Also takes a time.monotonic() stamp."""
        t = self.updated.get(what, 0.0) if isinstance(what, str) else what
        return time.monotonic() - t if t else float('inf')

    def fresh(self, what='any', within=None):
        return self.age(what) <= (FRESH_S.get(what, 3.0) if within is None else within)

    @property
    def is_vehicle(self):
        return self.kind in VEHICLES

    @property
    def identified(self):
        return self.kind is not None

    @property
    def mode(self):
        if self.mode_number is None:
            return None
        if self.mode_names:
            return self.mode_names.get(self.mode_number, f'MODE{self.mode_number}')
        return self._mode_text

    @property
    def airborne(self):
        """In the air (or on its way up or down). Falls back to height when the vehicle doesn't say."""
        if self.age('landed') < 5 and self.landed_state:
            return self.landed_state != mav.MAV_LANDED_STATE_ON_GROUND
        return bool(self.armed and self.alt is not None and self.alt > 1.0)

    # times of the last message (time.monotonic(), 0 = never), for code that keeps its own clocks
    t_any = property(lambda self: self.updated.get('any', 0.0))
    t_hb = property(lambda self: self.updated.get('heartbeat', 0.0))
    t_pos = property(lambda self: self.updated.get('position', 0.0))
    t_landed = property(lambda self: self.updated.get('landed', 0.0))

    def snapshot(self):
        def r(v, n):
            return None if v is None else round(v, n)
        return {'mode': self.mode, 'armed': self.armed, 'airborne': self.airborne, 'lat': r(self.lat, 7),
                'lon': r(self.lon, 7), 'alt': r(self.alt, 2), 'alt_msl': r(self.alt_msl, 2),
                'heading': r(self.heading, 1), 'speed': r(self.speed, 2), 'airspeed': r(self.airspeed, 2),
                'climb': r(self.climb, 2), 'battery': self.battery, 'voltage': r(self.voltage, 2),
                'gps_fix': self.gps_fix, 'satellites': self.satellites, 'hdop': self.hdop,
                'vtol_state': self.vtol_state, 'link_age': r(min(self.age('any'), 9999), 1),
                'pos_age': r(min(self.age('position'), 9999), 1)}

    # --- updating ------------------------------------------------------------------------------
    def is_main(self, compid):
        return self.compid is None or compid == self.compid

    def identify(self, kind):
        """Say what it is: sets `kind` and the mode names. Returns a note if that changed."""
        if kind == self.kind:
            return []
        self.kind = kind
        self.mode_names = MODES.get(kind, {}) if self.autopilot == mav.MAV_AUTOPILOT_ARDUPILOTMEGA else {}
        return [('identified', NAMES[kind])]

    def update(self, msg):
        """Take in one message. Returns the changes worth telling anyone about, as (kind, text) pairs."""
        t, compid, now, notes = msg.get_type(), msg.get_srcComponent(), time.monotonic(), []
        if t == 'HEARTBEAT':
            self.components[compid] = msg.type
            autopilot = msg.autopilot != mav.MAV_AUTOPILOT_INVALID
            if (autopilot and self.is_main(compid)) or self.kind is None:
                if autopilot:
                    self.compid = compid
                self.mav_type, self.autopilot = msg.type, msg.autopilot
                kind = kind_of(msg.type, msg.autopilot)
                if not (self.kind == 'vtol' and kind == 'plane'):
                    notes += self.identify(kind)
        if not self.is_main(compid):
            return notes
        self.updated['any'] = now
        self.messages += 1
        self.seen.add(t)
        if t == 'HEARTBEAT':
            old_mode, old_armed, first = self.mode, self.armed, 'heartbeat' not in self.updated
            self.updated['heartbeat'] = now
            self.mode_number, self.base_mode, self.system_status = msg.custom_mode, msg.base_mode, msg.system_status
            self._mode_text = mavutil.mode_string_v10(msg)
            self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            if self.is_vehicle and not first:
                if self.mode != old_mode:
                    notes.append(('mode', f'{old_mode} -> {self.mode}'))
                if self.armed != old_armed:
                    notes.append(('armed', 'armed' if self.armed else 'disarmed'))
            elif self.is_vehicle and self.armed:
                notes.append(('armed', 'armed'))
        elif t == 'GLOBAL_POSITION_INT':
            if msg.lat or msg.lon:
                self.updated['position'] = now
                self.lat, self.lon = msg.lat / 1e7, msg.lon / 1e7
                self.alt, self.alt_msl = msg.relative_alt / 1e3, msg.alt / 1e3
                self.vn, self.ve, self.climb = msg.vx / 100, msg.vy / 100, -msg.vz / 100
                self.speed = (self.vn ** 2 + self.ve ** 2) ** 0.5
                if msg.hdg != 65535:
                    self.heading, self._hdg_from_position = msg.hdg / 100, True
            elif self.mav_type == mav.MAV_TYPE_SUBMARINE:
                self.alt, self.climb = msg.relative_alt / 1e3, -msg.vz / 100    # depth, without a position
        elif t == 'GPS_RAW_INT':
            if self.gps_fix is not None and (self.gps_fix >= 3) != (msg.fix_type >= 3):
                if msg.fix_type >= 3:
                    notes.append(('gps', f'GPS has a 3D fix (fix type {self.gps_fix} -> {msg.fix_type})'))
                else:
                    notes.append(('warning', f'GPS lost its 3D fix (fix type {self.gps_fix} -> {msg.fix_type})'))
            self.updated['gps'] = now
            self.gps_fix, self.satellites = msg.fix_type, msg.satellites_visible
            self.hdop = None if msg.eph == 65535 else msg.eph / 100
            if self.GPS_FALLBACK and 'GLOBAL_POSITION_INT' not in self.seen and msg.fix_type >= 2 \
                    and (msg.lat or msg.lon):
                self.updated['position'] = now
                self.lat, self.lon, self.alt_msl = msg.lat / 1e7, msg.lon / 1e7, msg.alt / 1e3
                if msg.cog != 65535:
                    self.heading = msg.cog / 100
                if msg.vel != 65535:
                    self.speed = msg.vel / 100
        elif t == 'VFR_HUD':
            self.airspeed = msg.airspeed
            if not self._hdg_from_position:
                self.heading = float(msg.heading)
        elif t == 'SYS_STATUS':
            self.updated['battery'] = now
            self.voltage = None if msg.voltage_battery in (0, 65535) else msg.voltage_battery / 1e3
            self.battery = None if msg.battery_remaining < 0 else msg.battery_remaining
        elif t == 'EXTENDED_SYS_STATE':
            self.updated['landed'] = now
            self.landed_state, self.vtol_state = msg.landed_state, msg.vtol_state
            if self.kind == 'plane' and msg.vtol_state != mav.MAV_VTOL_STATE_UNDEFINED:
                notes += self.identify('vtol')      # most quadplanes call themselves plain planes
        return notes

    def _count(self, now):
        self._counts.append((now, self.messages))
        (t0, n0), (t1, n1) = self._counts[0], self._counts[-1]
        self.rate = (n1 - n0) / (t1 - t0) if t1 > t0 else 0.0

    def __repr__(self):
        return f'<{self.kind or "unidentified"} {self.sysid}>'


class Roster:
    def __init__(self, own_ids=(), forget_s=None, on_event=None, contact=Contact, events_to=None):
        """
        own_ids: system IDs to leave out (your own, so you don't list yourself).
        forget_s: drop a system after this many seconds of silence. None keeps it, tagged dormant.
        on_event(kind, sysid, text): told about arrivals ('joined', 'identified'), 'dormant', 'awake',
            'forgotten', and each contact's notes ('mode', 'armed', 'gps', 'warning', ...). Called on the
            receiving thread: keep it quick.
        contact: the class (or any callable taking a system ID) that makes each entry.
        events_to: a file to add the roster's events to (FILED kinds only), e.g. 'logs/roster_events.txt'.
            None keeps no file. If it can't be written, the roster carries on without it.
        """
        self.own_ids = set(own_ids)
        self.forget_s = forget_s
        self.on_event = on_event
        self.in_use = set()             # IDs someone is working with: never forgotten or replaced
        self.link = None                # set by listen()
        self._contact = contact
        self._contacts = {}             # sysid -> Contact
        self._dormant = set()
        self._lock = threading.RLock()
        self._closed = False
        self._t_rate = 0.0
        self.events_path = None         # the events file, if one is being written
        self._file = None
        self._file_lock = threading.Lock()
        if events_to:
            self._open_file(events_to)

    # --- the events file -----------------------------------------------------------------------
    def _open_file(self, path):
        try:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            new = not os.path.exists(path) or os.path.getsize(path) == 0
            self._file = open(path, 'a', encoding='utf-8', buffering=1)    # a line at a time: a crash loses nothing
        except OSError as e:
            self._file = None
            self._emit([('warning', None, f'no roster events file: {e}')])
            return
        self.events_path = path
        if new:
            self._write('# Roster events: systems joining, being identified, going quiet, coming back and being\n'
                        '# forgotten, and the connection going up and down. Not a telemetry log. Safe to delete.\n')
        own = ', '.join(str(i) for i in sorted(self.own_ids)) or 'none'
        forget = 'never' if self.forget_s is None else f'after {self.forget_s:g} s'
        self._write(f'{_stamp()}  started     --  own IDs {own}, dormant after {DORMANT_S:g} s, forgotten {forget}\n')
        atexit.register(self._close_file)

    def record(self, kind, sysid, text):
        """Add a line to the events file (if there is one and the kind is FILED). The roster records its own
        events; use this for others, such as a Link's ('link')."""
        if self._file and kind in FILED:
            self._write(f"{_stamp()}  {kind:<10} {sysid if sysid is not None else '--':>3}  {text}\n")

    def _write(self, line):
        with self._file_lock:
            try:
                if self._file:
                    self._file.write(line)
            except (OSError, ValueError):
                self._file = None

    def _close_file(self):
        if self._file:
            self._write(f'{_stamp()}  stopped     --  {self.summary()}\n')
            with self._file_lock:
                f, self._file = self._file, None
            try:
                f.close()
            except OSError:
                pass
            atexit.unregister(self._close_file)

    # --- hearing -------------------------------------------------------------------------------
    def feed(self, msg):
        """Take in any message from the network. Returns its Contact, or None if it isn't counted."""
        t = msg.get_type()
        if t == 'BAD_DATA':
            return None
        sysid = msg.get_srcSystem()
        if not sysid or sysid in self.own_ids:
            return None
        events = []
        with self._lock:
            c = self._contacts.get(sysid)
            was = None
            if c is not None and t == 'HEARTBEAT' and self._is_replacement(c, msg):
                was, c = c.kind, None   # the same ID came back as something else (a restarted simulator)
            if c is None:
                c = self._contact(sysid)
                self._contacts[sysid] = c
                self._dormant.discard(sysid)
                notes = c.update(msg)
                named = [text for kind, text in notes if kind == 'identified']
                notes = [n for n in notes if n[0] != 'identified']
                text = f'heard {named[0]}' if named else f'heard ID {sysid}, not identified yet'
                events.append(('joined', sysid, text + (f' (was {NAMES[was]})' if was else '')))
            else:
                notes = c.update(msg)
            events += [(kind, sysid, text) for kind, text in notes]
        self._emit(events)
        return c

    def _is_replacement(self, c, msg):
        if c.sysid in self.in_use or msg.autopilot == mav.MAV_AUTOPILOT_INVALID:
            return False
        new = kind_of(msg.type, msg.autopilot)
        return (c.compid == msg.get_srcComponent() and c.is_vehicle and new in VEHICLES and msg.type != c.mav_type
                and not (c.kind == 'vtol' and new == 'plane'))

    def tick(self):
        """Mark dormant, awake and forgotten systems, and work out message rates. Call it a few times
        a second (listen() and start() do)."""
        now, events = time.monotonic(), []
        with self._lock:
            count = now - self._t_rate >= 1.0
            if count:
                self._t_rate = now
            for sysid, c in list(self._contacts.items()):
                if count:
                    c._count(now)
                quiet = c.age('any')
                if quiet >= DORMANT_S and sysid not in self._dormant:
                    self._dormant.add(sysid)
                    if self.forget_s is None:
                        keep = 'kept on the list'
                    elif c.armed or sysid in self.in_use:
                        keep = f"kept while {'armed' if c.armed else 'in use'}"
                    else:
                        keep = f'forgotten after {self.forget_s:g} s'
                    events.append(('dormant', sysid, f'nothing heard for {quiet:.0f} s, {keep}'))
                elif quiet < DORMANT_S and sysid in self._dormant:
                    self._dormant.discard(sysid)
                    events.append(('awake', sysid, 'heard again'))
                if self.forget_s is not None and quiet >= max(self.forget_s, DORMANT_S) \
                        and sysid not in self.in_use and not c.armed:
                    del self._contacts[sysid]
                    self._dormant.discard(sysid)
                    events.append(('forgotten', sysid, f'nothing heard for {quiet:.0f} s'))
        self._emit(events)

    def _emit(self, events):
        for e in events:
            self.record(*e)
            if self.on_event:
                self.on_event(*e)

    def identify(self, sysid, kind, why=''):
        """Say what a system is, when you know better than its heartbeat (a plane with Q_ENABLE set is a
        'vtol'). Told as an 'identified' event, with `why` added, if that changed anything."""
        c = self.get(sysid)
        if c is None:
            return
        with self._lock:
            notes = c.identify(kind)
        self._emit([(k, sysid, text + (f' ({why})' if why else '')) for k, text in notes])

    def start(self, every=0.1):
        """Run tick() on a thread of its own, until close()"""
        def run():
            while not self._closed:
                time.sleep(every)
                try:
                    self.tick()
                except Exception as e:      # the roster must outlive any surprise
                    self._emit([('warning', None, f'roster: {e!r}')])
        threading.Thread(target=run, name='roster', daemon=True).start()
        return self

    def close(self):
        self._closed = True
        if self.link:
            self.link.close()
        self._close_file()

    # --- reading -------------------------------------------------------------------------------
    def get(self, sysid):
        return self._contacts.get(sysid)

    def __contains__(self, sysid):
        return sysid in self._contacts

    def __len__(self):
        return len(self._contacts)

    def contacts(self):
        """Everything on the list, in system ID order: vehicles, ground stations, and the unidentified"""
        with self._lock:
            return [c for _, c in sorted(self._contacts.items())]

    def vehicles(self, dormant=True):
        """Identified vehicles, in system ID order. dormant=False leaves out the ones gone quiet."""
        return [c for c in self.contacts() if c.is_vehicle and (dormant or self.state_of(c.sysid) != 'dormant')]

    def ids(self):
        """System IDs of every vehicle heard in the last DORMANT_S seconds"""
        return [c.sysid for c in self.vehicles(dormant=False)]

    def state_of(self, sysid):
        """'new', 'active', 'dormant', or None if it isn't on the list"""
        c = self._contacts.get(sysid)
        if c is None:
            return None
        if c.age('any') >= DORMANT_S:
            return 'dormant'
        return 'new' if time.monotonic() - c.first_heard < NEW_S else 'active'

    def summary(self):
        cs = [c for c in self.contacts() if c.is_vehicle]
        dormant = sum(1 for c in cs if self.state_of(c.sysid) == 'dormant')
        return f'{len(cs)} vehicle(s): {len(cs) - dormant} active, {dormant} dormant'

    def table(self, title=None):
        """The status table as text: a line per vehicle (and per system not identified yet), then the rest"""
        out = [title or f"{time.strftime('%H:%M:%S')}  {self.summary()}"]
        others = []
        for c in self.contacts():
            state = self.state_of(c.sysid)
            if c.identified and not c.is_vehicle:
                others.append(f'{c.kind} {c.sysid}' + (' (dormant)' if state == 'dormant' else ''))
                continue
            heard = _ago(c.age('any'))
            if state == 'dormant':
                out.append(f'  {c.sysid:3}  {c.kind or "?":<7} dormant{"":<46} heard {heard}')
                continue
            where = 'in air' if c.airborne else 'ground'
            gps = f'{c.satellites} sats' if c.satellites is not None else 'no GPS'
            batt = f'{c.battery}%' if c.battery is not None else '?'
            armed = '?' if c.armed is None else 'ARMED' if c.armed else 'disarmed'
            out.append(f"  {c.sysid:3}  {c.kind or '?':<7} {c.mode or '?':<10} {armed:<9} {where:<7} "
                       f"batt {batt:<5} {gps:<8} {'new' if state == 'new' else '':<4} heard {heard}")
        if others:
            out.append('  also here: ' + ', '.join(others))
        return '\n'.join(out)


class Link:
    """
    One connection (any pymavlink address: TCP, UDP or serial). Reconnects by itself, sends a ground-station
    heartbeat once a second, and hands every message it receives to `on_message`.
    """

    def __init__(self, address, sysid, on_message, on_event=None, must_connect=True,
                 compid=mav.MAV_COMP_ID_MISSIONPLANNER, heartbeat=True, name=None):
        """
        on_event(kind, text): told about connecting and losing the connection ('link'), and about
            messages on_message couldn't handle ('warning').
        must_connect: raise ConnectionError if the first try fails. False keeps trying in the background.
        name: what's at the other end, for those messages ('router' gives "connected to router at ...").
        """
        self.address, self.sysid, self.compid = address, sysid, compid
        self.where = f'{name} at {address}' if name else address
        self._lost = f'{name} connection lost' if name else 'connection lost'
        self._closed_by = f'the {name} closed the connection' if name else 'the other end closed the connection'
        self.on_message, self.on_event = on_message, on_event
        self.mav = _Sender(self)        # link.mav.command_long_send(...): as pymavlink's, through send()
        self._send_lock = threading.Lock()
        self._closed = False
        self.up = False                 # a socket is open (sends can go out)
        self.heard = False              # and something has arrived on it
        self._said = None               # what the log was last told: 'up' or 'down'
        self.master = None
        try:
            self._open()
        except Exception as e:
            if must_connect:
                raise ConnectionError(f"can't reach {self.where} ({e})") from None
            self._said_down(e)
        threading.Thread(target=self._receive, name='link-rx', daemon=True).start()
        if heartbeat:
            threading.Thread(target=self._heartbeat, name='link-hb', daemon=True).start()

    def _event(self, kind, text):
        if self.on_event:
            self.on_event(kind, text)

    @property
    def status(self):
        """'up' (data arriving), 'waiting' (connected, nothing heard yet) or 'DOWN', for status tables"""
        return 'up' if self.heard else 'waiting' if self.up else 'DOWN'

    def _open(self):
        master = mavutil.mavlink_connection(self.address, source_system=self.sysid,
                                            source_component=self.compid, dialect='ardupilotmega', retries=1)
        if isinstance(master, mavutil.mavtcp):
            # pymavlink prints "EOF on TCP socket" on every read of a closed socket and returns nothing, which
            # looks like silence. Make it an error instead, so the connection is redone at once, quietly.
            def closed(*_):
                raise ConnectionError(self._closed_by)
            master.handle_eof = master.handle_disconnect = closed
        self.master, self.heard, self.up = master, False, True
        # "connected" is said when the first message arrives: some ports (Docker's, with the router
        # stopped) accept a connection and then close it straight away.

    def _said_down(self, why):
        if self._said == 'up':
            self._event('link', f'{self._lost}: {why}. Retrying every second')
        elif self._said is None:
            self._event('link', f'no connection to {self.where} ({why}). Still trying')
        self._said = 'down'

    def _down(self, why):
        # Reconnect with a fresh socket. Nothing is queued meanwhile: a command that can't go out now
        # must never arrive late.
        self.up = self.heard = False
        self._said_down(why)
        with self._send_lock:
            try:
                if self.master:
                    self.master.close()
            except Exception:
                pass
        while not self._closed:
            try:
                self._open()
                return
            except Exception:
                time.sleep(1)

    def _receive(self):
        last = time.monotonic()
        while not self._closed:
            if not self.up:
                self._down('not connected')
                last = time.monotonic()
                continue
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception as e:
                if self._closed:
                    return
                if isinstance(e, ConnectionResetError) and not self.address.startswith('tcp'):
                    continue    # Windows UDP: a peer we sent to has gone (WinError 10054). The socket is fine.
                self._down(e)
                last = time.monotonic()
                continue
            now = time.monotonic()
            if msg is None:
                # pymavlink reports a closed TCP socket as silence, so treat long silence as closed
                if now - last > 5 and self.address.startswith('tcp:'):
                    self._down('nothing received for 5 s')
                    last = time.monotonic()
                continue
            last = now
            if not self.heard:
                self.heard = True
                if self._said != 'up':
                    self._said = 'up'
                    self._event('link', f'connected to {self.where} as ID {self.sysid}')
            if msg.get_type() == 'BAD_DATA':
                continue
            try:
                self.on_message(msg)
            except Exception as e:      # one odd message must not stop the rest
                self._event('warning', f'could not handle {msg.get_type()}: {e!r}')

    def _heartbeat(self):
        while not self._closed:
            self.send(lambda m: m.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0,
                                                 mav.MAV_STATE_ACTIVE))
            time.sleep(1)

    def send(self, fn):
        """fn(mav) sends one message, now or not at all. True if it was handed to the network."""
        with self._send_lock:
            if not self.up or self._closed:
                return False
            try:
                fn(self.master.mav)
                return True
            except Exception:
                return False

    def close(self):
        self._closed = True
        self.up = False
        try:
            self.master.close()
        except Exception:
            pass


class _Sender:
    """link.mav.<name>_send(...) goes out through link.send(): one message at a time, dropped if not connected"""

    def __init__(self, link):
        self._link = link

    def __getattr__(self, name):
        return lambda *a, **k: self._link.send(lambda m: getattr(m, name)(*a, **k))


def listen(address, sysid=253, forget_s=None, on_event=None, must_connect=False, on_message=None, events_to=None):
    """
    Connect and keep a roster, in one call. Returns the Roster, with its connection as `roster.link`.
    on_event(kind, sysid, text) as for Roster; connection events come with sysid None.
    on_message(msg), if given, sees every message too, after the roster.
    events_to: a file for the roster's events, connection ones included (see Roster).
    """
    roster = Roster(own_ids={sysid}, forget_s=forget_s, on_event=on_event, events_to=events_to)

    def take(msg):
        roster.feed(msg)
        if on_message:
            on_message(msg)

    roster.link = Link(address, sysid, take, lambda kind, text: roster._emit([(kind, None, text)]), must_connect)
    return roster.start()


def _stamp():
    t = time.time()
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t)) + f'.{int(t % 1 * 1000):03d}'


def _ago(s):
    if s == float('inf'):
        return 'never'
    if s < 60:
        return f'{s:.1f} s ago'
    if s < 3600:
        return f'{int(s // 60)} m {int(s % 60)} s ago'
    return f'{s / 3600:.1f} h ago'
