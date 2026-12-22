# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
ArduFleet's view of the router, from launch until quit, whether or not a script is flying: the connection,
the roster of everything heard on it (see roster.py), and the log.

Every arrival, departure and change is logged, with each vehicle's state twice a second, and a status table
can be printed every few seconds. The roster's own small events file, roster_events.txt, goes in the same
log folder: the comings and goings only, the same as FleetView's, so the two can be compared. It sends nothing to vehicles except what a Fleet asks for (parameter
reads, data rates) and one parameter read per plane, Q_ENABLE, to tell a quadplane from a plain plane.
"""
import os
import threading
import time

from pymavlink import mavutil

from .link import Link
from .recorder import PRINT_LOCK, Recorder
from .roster import Roster
from .telemetry import Telemetry

mav = mavutil.mavlink

STATE_LOG_S = 0.5
# What ArduFleet needs, and how often (Hz). Only asked for if the router or vehicle isn't already sending it.
WANTED = {'GLOBAL_POSITION_INT': 5, 'EXTENDED_SYS_STATE': 2, 'SYS_STATUS': 1, 'GPS_RAW_INT': 1,
          'EKF_STATUS_REPORT': 1, 'ATTITUDE': 2, 'RC_CHANNELS': 1, 'HOME_POSITION': 0.2, 'VFR_HUD': 1}


class Network:
    def __init__(self, address='tcp:127.0.0.1:16000', sysid=254, log=None, forget_s=None, status_s=0,
                 must_connect=True):
        """
        forget_s: drop a vehicle after this many seconds of silence. None keeps it, tagged dormant.
        status_s: print the status table this often. 0 = never.
        """
        self.log = log or Recorder()
        self.status_s = status_s
        self.status_hint = ''           # a line printed under each status table, such as what to type next
        self._status_paused = False
        self._status_now = False
        self.describe = None            # sysid, Telemetry -> state row; a Fleet adds its targets
        self._closed = False
        self.log.event('config', address=address, sysid=sysid, forget_s=forget_s)
        folder = getattr(self.log, 'path', None)
        self.roster = Roster(own_ids={sysid}, forget_s=forget_s, on_event=self._on_event,
                             contact=lambda s: Telemetry(s, sysid),
                             events_to=folder and os.path.join(folder, 'roster_events.txt'))
        self.link = Link(address, sysid, self.roster.feed, self.log, must_connect, also=self.roster.record)
        threading.Thread(target=self._watch, name='network', daemon=True).start()

    def _on_event(self, kind, sysid, text):
        self.log.event(kind, sysid, msg=text)
        if kind in ('joined', 'identified'):
            c = self.roster.get(sysid)
            if c is not None and c.kind == 'plane':
                threading.Thread(target=self._check_vtol, args=(c,), daemon=True).start()

    def _check_vtol(self, c):
        if (self.param(c, 'Q_ENABLE') or 0) >= 1 and c.kind == 'plane' and self.roster.get(c.sysid) is c:
            self.roster.identify(c.sysid, 'vtol', 'Q_ENABLE is set')

    # --- reading -------------------------------------------------------------------------------
    @property
    def forget_s(self):
        return self.roster.forget_s

    @property
    def in_use(self):
        return self.roster.in_use       # IDs a Fleet is using: never forgotten or replaced

    def get(self, sysid):
        return self.roster.get(sysid)

    def ids(self):
        """System IDs of every vehicle heard in the last 10 s"""
        return self.roster.ids()

    def state_of(self, sysid):
        return self.roster.state_of(sysid)

    def table(self):
        """The status table, as text"""
        return self.roster.table(f"{time.strftime('%H:%M:%S')}  router {self.link.address} "
                                 f"{self.link.status}   {self.roster.summary()}   "
                                 f"threads {threading.active_count()}")

    # --- asking --------------------------------------------------------------------------------
    def param(self, tel, name, tries=3):
        """Read a parameter from the vehicle. None if it doesn't have it."""
        for _ in range(tries):
            if name in tel.params:
                break
            self.link.send(lambda m: m.param_request_read_send(tel.sysid, tel.compid or 1, name.encode(), -1))
            with tel.cond:
                tel.cond.wait_for(lambda: name in tel.params, 1.0)
        return tel.params.get(name)

    def request(self, tel, names):
        """Ask for data streams at the WANTED rates"""
        for name in names:
            number = getattr(mav, 'MAVLINK_MSG_ID_' + name)
            self.link.send(lambda m: m.command_long_send(tel.sysid, tel.compid or 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                                                         0, number, 1e6 / WANTED[name], 0, 0, 0, 0, 0))

    # --- watching ------------------------------------------------------------------------------
    def _watch(self):
        t_log = t_status = time.monotonic()
        while not self._closed:
            time.sleep(0.1)
            now = time.monotonic()
            try:
                self.roster.tick()
                if now - t_log >= STATE_LOG_S:
                    t_log = now
                    self._log_state()
                due = self.status_s and now - t_status >= self.status_s
                if self._status_now or (due and not self._status_paused):
                    t_status, self._status_now = now, False
                    text = self.table() + (f'\n{self.status_hint}' if self.status_hint else '')
                    with PRINT_LOCK:
                        print('\n' + text, flush=True)
            except Exception as e:      # the watch must outlive any surprise
                try:
                    self.log.event('warning', msg=f'roster: {e!r}')
                except Exception:
                    pass

    def pause_status(self):
        """Stop the status tables, for instance while a question is waiting for an answer"""
        self._status_paused = True

    def resume_status(self):
        """Start the status tables again, with one straight away"""
        self._status_paused = False
        self._status_now = True

    def _log_state(self):
        for tel in self.roster.vehicles(dormant=False):
            row = (self.describe and self.describe(tel.sysid, tel)) or tel.snapshot()
            self.log.event('state', tel.sysid, **row)

    def close(self):
        self._closed = True
        self.link.close()
        self.roster.close()             # writes the events file's last line
