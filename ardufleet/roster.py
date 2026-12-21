# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Who's out there: every vehicle on the stream, from launch until quit, whether or not a script is flying.

Each vehicle is 'new' (first heard in the last 10 s), 'active', or 'dormant' (nothing heard for DORMANT_S).
Dormant vehicles stay on the books unless `forget_s` is set, in which case they're dropped after that long.
The roster logs every vehicle's state twice a second, and can print a status table every few seconds.
It sends nothing to vehicles except what a Fleet asks for (parameter reads, data rates): other programs,
such as FleetView, can run their own roster from this code without commanding anything.
"""
import threading
import time

from pymavlink import mavutil

from .link import Link
from .recorder import PRINT_LOCK, Recorder
from .telemetry import COPTER_TYPES, MODES, VTOL_TYPES, Telemetry

mav = mavutil.mavlink

DORMANT_S = 10.0
NEW_S = 10.0
STATE_LOG_S = 0.5
# What ArduFleet needs, and how often (Hz). Only asked for if the router or vehicle isn't already sending it.
WANTED = {'GLOBAL_POSITION_INT': 5, 'EXTENDED_SYS_STATE': 2, 'SYS_STATUS': 1, 'GPS_RAW_INT': 1,
          'EKF_STATUS_REPORT': 1, 'ATTITUDE': 2, 'RC_CHANNELS': 1, 'HOME_POSITION': 0.2, 'VFR_HUD': 1}


class Roster:
    def __init__(self, address='tcp:127.0.0.1:16000', sysid=254, log=None, forget_s=None, status_s=0,
                 must_connect=True):
        """
        forget_s: drop a vehicle after this many seconds of silence. None keeps it, tagged dormant.
        status_s: print the status table this often. 0 = never.
        """
        self.log = log or Recorder()
        self.forget_s = forget_s
        self.status_s = status_s
        self.heard = {}                 # sysid -> Telemetry
        self.joined = {}                # sysid -> time.monotonic() first heard
        self.in_use = set()             # sysids a Fleet is using: never forgotten or replaced
        self.describe = None            # sysid, Telemetry -> state row; a Fleet adds its targets
        self._dormant = set()
        self._lock = threading.Lock()
        self._closed = False
        self.log.event('config', address=address, sysid=sysid, forget_s=forget_s)
        self.link = Link(address, sysid, self._on_message, self.log, must_connect)
        threading.Thread(target=self._watch, name='roster', daemon=True).start()

    # --- hearing -------------------------------------------------------------------------------
    def _on_message(self, msg):
        sysid, compid = msg.get_srcSystem(), msg.get_srcComponent()
        tel = self.heard.get(sysid)
        if msg.get_type() == 'HEARTBEAT':
            if msg.autopilot == mav.MAV_AUTOPILOT_INVALID or not (family(msg.type) or tel):
                return                  # a ground station, router, camera or gimbal
            if tel and compid == tel.compid and family(msg.type) and msg.type != tel.mav_type \
                    and sysid not in self.in_use:
                tel = None              # the same ID came back as something else (a restarted simulator)
        if tel is None:
            if msg.get_type() != 'HEARTBEAT':
                return
            tel = Telemetry(sysid, compid, msg.type)
            tel.mode_names = MODES[family(msg.type)]
            with self._lock:
                again = sysid in self.heard
                self.heard[sysid] = tel
                self.joined[sysid] = time.monotonic()
                self._dormant.discard(sysid)
            self.log.event('joined', sysid, msg=f"heard a {family(msg.type)}{' (was something else)' if again else ''}")
        if compid != tel.compid:
            return                      # something else on board, not the autopilot
        for kind, text in tel.update(msg, self.link.sysid if hasattr(self, 'link') else -1):
            self.log.event(kind, sysid, msg=text)

    # --- reading -------------------------------------------------------------------------------
    def ids(self):
        """System IDs of every vehicle heard in the last DORMANT_S seconds"""
        return sorted(s for s, t in list(self.heard.items()) if t.age(t.t_any) < DORMANT_S)

    def state_of(self, sysid):
        tel = self.heard.get(sysid)
        if tel is None:
            return None
        if tel.age(tel.t_any) >= DORMANT_S:
            return 'dormant'
        return 'new' if time.monotonic() - self.joined[sysid] < NEW_S else 'active'

    def param(self, tel, name, tries=3):
        """Read a parameter from the vehicle. None if it doesn't have it."""
        for _ in range(tries):
            if name in tel.params:
                break
            self.link.send(lambda m: m.param_request_read_send(tel.sysid, tel.compid, name.encode(), -1))
            with tel.cond:
                tel.cond.wait_for(lambda: name in tel.params, 1.0)
        return tel.params.get(name)

    def request(self, tel, names):
        """Ask for data streams at the WANTED rates"""
        for name in names:
            number = getattr(mav, 'MAVLINK_MSG_ID_' + name)
            self.link.send(lambda m: m.command_long_send(tel.sysid, tel.compid, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                         number, 1e6 / WANTED[name], 0, 0, 0, 0, 0))

    def table(self):
        """The status table, as text"""
        rows = sorted(self.heard.items())
        dormant = sum(1 for s, _ in rows if self.state_of(s) == 'dormant')
        link = 'up' if self.link.up else 'DOWN'
        out = [f"{time.strftime('%H:%M:%S')}  router {self.link.address} {link}   {len(rows)} vehicle(s): "
               f"{len(rows) - dormant} active, {dormant} dormant   threads {threading.active_count()}"]
        for sysid, t in rows:
            state = self.state_of(sysid)
            heard = _ago(t.age(t.t_any))
            if state == 'dormant':
                out.append(f'  {sysid:3}  {family(t.mav_type) or "?":<7} dormant{"":<46} heard {heard}')
                continue
            where = 'in air' if t.airborne else 'ground'
            gps = f'{t.satellites} sats' if t.satellites is not None else 'no GPS'
            batt = f'{t.battery}%' if t.battery is not None else '?'
            out.append(f"  {sysid:3}  {family(t.mav_type) or '?':<7} {t.mode or '?':<10} "
                       f"{'ARMED' if t.armed else 'disarmed':<9} {where:<7} batt {batt:<5} {gps:<8} "
                       f"{'new' if state == 'new' else '':<4} heard {heard}")
        return '\n'.join(out)

    # --- watching ------------------------------------------------------------------------------
    def _watch(self):
        t_log = t_status = time.monotonic()
        while not self._closed:
            time.sleep(0.1)
            now = time.monotonic()
            try:
                self._check_dormant()
                if now - t_log >= STATE_LOG_S:
                    t_log = now
                    self._log_state()
                if self.status_s and now - t_status >= self.status_s:
                    t_status = now
                    text = self.table()
                    with PRINT_LOCK:
                        print('\n' + text, flush=True)
            except Exception as e:      # the roster must outlive any surprise
                try:
                    self.log.event('warning', msg=f'roster: {e!r}')
                except Exception:
                    pass

    def _check_dormant(self):
        for sysid, t in list(self.heard.items()):
            quiet = t.age(t.t_any)
            if quiet >= DORMANT_S and sysid not in self._dormant:
                self._dormant.add(sysid)
                keep = 'kept on the list' if self.forget_s is None else f'forgotten after {self.forget_s:g} s'
                self.log.event('dormant', sysid, msg=f'nothing heard for {quiet:.0f} s, {keep}')
            elif quiet < DORMANT_S and sysid in self._dormant:
                self._dormant.discard(sysid)
                self.log.event('awake', sysid, msg='heard again')
            if self.forget_s is not None and quiet >= max(self.forget_s, DORMANT_S) and sysid not in self.in_use:
                with self._lock:
                    if self.heard.get(sysid) is t:
                        del self.heard[sysid]
                        self.joined.pop(sysid, None)
                        self._dormant.discard(sysid)
                self.log.event('forgotten', sysid, msg=f'nothing heard for {quiet:.0f} s')

    def _log_state(self):
        for sysid, tel in list(self.heard.items()):
            if sysid in self._dormant:
                continue
            row = (self.describe and self.describe(sysid, tel)) or tel.snapshot()
            self.log.event('state', sysid, **row)

    def close(self):
        self._closed = True
        self.link.close()


def family(mav_type):
    if mav_type in COPTER_TYPES:
        return 'copter'
    if mav_type in VTOL_TYPES:
        return 'vtol'
    return {mav.MAV_TYPE_FIXED_WING: 'plane', mav.MAV_TYPE_GROUND_ROVER: 'rover',
            mav.MAV_TYPE_SURFACE_BOAT: 'boat', mav.MAV_TYPE_SUBMARINE: 'sub'}.get(mav_type)


def _ago(s):
    if s == float('inf'):
        return 'never'
    if s < 60:
        return f'{s:.1f} s ago'
    if s < 3600:
        return f'{int(s // 60)} m {int(s % 60)} s ago'
    return f'{s / 3600:.1f} h ago'
