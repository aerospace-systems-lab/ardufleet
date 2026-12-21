# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
All the vehicles on the router, and what happens when one goes wrong.

Any vehicle fault puts the whole fleet on HOLD. The fault stays in `fleet.fault_reason` and in the vehicle's
own `errors`, and new movement commands are refused until `clear_faults()`.
"""
import threading
import time
from dataclasses import asdict, dataclass

from pymavlink import mavutil

from .errors import ArduFleetError, FleetHeld, LinkLost, LostControl, NotReady, VehicleError
from .link import Link
from .recorder import Recorder
from .telemetry import COPTER_TYPES, MODES, VTOL_TYPES, Telemetry
from .vehicle import EKF_CONST_POS, EKF_POS_ABS, KINDS, Vehicle

mav = mavutil.mavlink

LINK_LOST_S = 5.0
POSITION_BAD_S = 2.0
STATE_LOG_S = 0.5
# What ArduFleet needs, and how often (Hz). Only asked for if the router or vehicle isn't already sending it.
WANTED = {'GLOBAL_POSITION_INT': 5, 'EXTENDED_SYS_STATE': 2, 'SYS_STATUS': 1, 'GPS_RAW_INT': 1,
          'EKF_STATUS_REPORT': 1, 'ATTITUDE': 2, 'RC_CHANNELS': 1, 'HOME_POSITION': 0.2, 'VFR_HUD': 1}


@dataclass
class Limits:
    """Checked before anything is sent. Heights are above home, distances from home."""
    max_alt: float = 120.0
    min_alt: float = 2.0
    min_takeoff: float = 10.0       # copter and VTOL takeoff() always climbs at least this high
    min_takeoff_plane: float = 20.0
    max_distance: float = 1000.0
    max_speed: float = 25.0
    separation: float = 5.0
    min_battery: int = 30           # % needed to arm
    low_battery: int = 20           # % that raises a warning in flight
    min_satellites: int = 6
    max_hdop: float = 2.5


class Fleet:
    def __init__(self, address='tcp:127.0.0.1:16000', sysid=254, log=None, limits=None):
        self.log = log or Recorder()
        self.limits = limits or Limits()
        self.vehicles = {}              # sysid -> Vehicle, the ones the script asked for
        self.fault_reason = None        # the error that put the fleet on hold
        self._heard = {}                # sysid -> Telemetry, everything on the network
        self._joined = {}
        self._watch = {}                # sysid -> monitor notes
        self._fault_lock = threading.Lock()
        self._closed = False
        self.log.event('config', address=address, sysid=sysid, limits=asdict(self.limits))
        self.link = Link(address, sysid, self._on_message, self.log)
        threading.Thread(target=self._monitor, name='monitor', daemon=True).start()

    # --- finding vehicles ----------------------------------------------------------------------
    def _on_message(self, msg):
        sysid, compid = msg.get_srcSystem(), msg.get_srcComponent()
        tel = self._heard.get(sysid)
        if msg.get_type() == 'HEARTBEAT' and (msg.autopilot == mav.MAV_AUTOPILOT_INVALID
                                              or not (_family(msg.type) or tel)):
            return                      # a ground station, router, camera or gimbal
        if tel is None:
            if msg.get_type() != 'HEARTBEAT':
                return
            tel = Telemetry(sysid, compid, msg.type)
            tel.mode_names = MODES[_family(msg.type)]
            self._joined[sysid] = time.monotonic()
            self._heard[sysid] = tel
            self.log.event('joined', sysid, msg=f'heard a {_family(msg.type)}')
        if compid != tel.compid:
            return                      # something else on board, not the autopilot
        for kind, text in tel.update(msg, self.link_sysid):
            self.log.event(kind, sysid, msg=text)

    @property
    def link_sysid(self):
        link = getattr(self, 'link', None)      # messages can arrive before Link() has returned
        return link.sysid if link else -1

    def ids(self):
        """System IDs of every vehicle heard in the last 10 seconds"""
        return sorted(s for s, t in self._heard.items() if t.age(t.t_any) < 10)

    def vehicle(self, sysid, kind=None, timeout=15):
        """
        Get a vehicle by its system ID, waiting for it to appear. The kind is worked out from the vehicle.
        Give `kind` ('copter', 'plane', 'vtol', 'rover', 'boat', 'sub') only to override that.
        """
        if sysid in self.vehicles:
            return self.vehicles[sysid]
        end = time.monotonic() + timeout
        while sysid not in self.ids() or not (self._heard[sysid].t_pos or self._no_position(sysid, kind)):
            if time.monotonic() > end:
                if sysid in self.ids():
                    raise NotReady(f'vehicle {sysid} is there but sends no position', sysid)
                raise NotReady(f'vehicle {sysid} not found. Heard: {self.ids() or "nothing"}', sysid)
            if sysid in self._heard:
                self._request(self._heard[sysid], ['GLOBAL_POSITION_INT'])
            time.sleep(0.5)
        tel = self._heard[sysid]
        if kind is None:
            kind = _family(tel.mav_type)
            if kind == 'plane' and (self.param(tel, 'Q_ENABLE') or 0) >= 1:
                kind = 'vtol'           # most quadplanes call themselves plain planes
        if kind not in KINDS:
            raise ArduFleetError(f'unknown kind {kind!r}, use one of {", ".join(KINDS)}')
        for name in {'plane': ['WP_LOITER_RAD'], 'vtol': ['WP_LOITER_RAD', 'Q_GUIDED_MODE', 'Q_RTL_MODE']}.get(kind, []):
            self.param(tel, name)
        v = self.vehicles.setdefault(sysid, KINDS[kind](self, tel))
        self.log.event('fleet', sysid, msg=f'using {kind} {sysid}', **{k: tel.params[k] for k in tel.params
                                                                      if k in ('WP_LOITER_RAD', 'Q_GUIDED_MODE', 'Q_RTL_MODE')})
        threading.Thread(target=self._check_failsafe, args=(v,), daemon=True).start()
        return v

    def _no_position(self, sysid, kind):
        kind = kind or _family(self._heard[sysid].mav_type)
        return kind in KINDS and not KINDS[kind].has_position

    def param(self, tel, name, tries=3):
        """Read a parameter from the vehicle. None if it doesn't have it."""
        for _ in range(tries):
            if name in tel.params:
                break
            self.link.send(lambda m: m.param_request_read_send(tel.sysid, tel.compid, name.encode(), -1))
            with tel.cond:
                tel.cond.wait_for(lambda: name in tel.params, 1.0)
        return tel.params.get(name)

    def _request(self, tel, names):
        for name in names:
            number = getattr(mav, 'MAVLINK_MSG_ID_' + name)
            self.link.send(lambda m: m.command_long_send(tel.sysid, tel.compid, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                         number, 1e6 / WANTED[name], 0, 0, 0, 0, 0))

    def _check_failsafe(self, v):
        """If this computer dies nothing here can help, so say so when the vehicle wouldn't notice"""
        enabled = self.param(v.tel, 'FS_GCS_ENABL' if v.kind in ('plane', 'vtol') else 'FS_GCS_ENABLE')
        low = self.param(v.tel, 'MAV_GCS_SYSID') or self.param(v.tel, 'SYSID_MYGCS')
        high = self.param(v.tel, 'MAV_GCS_SYSID_HI') or 0
        if enabled is None or low is None:
            return
        watched = low <= self.link_sysid <= max(high, low)
        if not enabled or not watched:
            why = 'its ground station failsafe is off' if not enabled else \
                f'its failsafe watches ID {low:.0f}, not {self.link_sysid}'
            self.log.event('warning', v.sysid, msg=f"won't react if this computer dies: {why}")

    # --- faults --------------------------------------------------------------------------------
    def check_not_held(self):
        if self.fault_reason:
            raise FleetHeld(f'fleet is on hold because: {self.fault_reason}')

    def fault(self, vehicle, error):
        """Remember the error and hold everyone. Called for every VehicleError."""
        with self._fault_lock:
            if vehicle and error in vehicle.errors:
                return
            if vehicle:
                vehicle.errors.append(error)
            first = self.fault_reason is None
            if first:
                self.fault_reason = error
        self.log.event('fault', vehicle.sysid if vehicle else None, msg=str(error), code=getattr(error, 'code', None))
        self._hold_all()

    def clear_faults(self):
        """Allow movement again after a fault. The errors stay on record in each vehicle's `errors`."""
        with self._fault_lock:
            self.fault_reason = None
        self.log.event('fleet', msg='faults cleared, movement allowed')

    @property
    def errors(self):
        """Every vehicle error so far"""
        return [e for v in self.vehicles.values() for e in v.errors]

    def _mine(self):
        """Vehicles the script has commanded and nobody else has taken over"""
        return [v for v in list(self.vehicles.values()) if v.engaged and v.in_control]

    def _hold_all(self):
        tasks = []
        for v in self._mine():
            t = v._task
            if t and not t.done and not t.error and (t.ends_grounded or t.name.startswith('hold')):
                continue                # already landing, going home or holding
            if v.mode in v.SAFE and v.armed:
                continue
            try:
                tasks.append(v.hold(wait=False))
            except VehicleError as e:
                self.log.event('warning', v.sysid, msg=f'could not hold: {e}')
        return tasks

    # --- whole-fleet commands ------------------------------------------------------------------
    def arm(self, *vehicles, timeout=90):
        """
        The team check-in. Waits until every vehicle is ready at the same moment, then arms them together.
        If one can't be made ready nobody is armed, and if one won't arm the rest are disarmed again.
        Checks every vehicle the script has asked for, unless given a list.
        """
        team = list(vehicles) or list(self.vehicles.values())
        if not team:
            raise NotReady('nobody to arm: get each vehicle with fleet.vehicle(id) first')
        fresh = [v for v in team if not v.armed]
        names = ', '.join(f'{v.kind} {v.sysid}' for v in team)
        self.log.event('fleet', msg=f'check-in: waiting for {names}')
        end = time.monotonic() + timeout
        try:
            while True:
                self.wait(*[v.wait_ready(max(1, end - time.monotonic()), wait=False) for v in team])
                if not any(v.problems() for v in team):     # one may have dropped out while others got ready
                    break
        except VehicleError as e:
            waiting = [f"{v.kind} {v.sysid}: {'; '.join(v.problems())}" for v in team if v.problems()]
            raise NotReady(f"check-in failed, nobody armed. {' | '.join(waiting) or e}", e.sysid) from None
        self.log.event('fleet', msg='check-in: all ready, arming')
        try:
            self.wait(*[v.arm(wait=False) for v in team])
        except VehicleError:
            for v in fresh:
                if not v.airborne:
                    try:
                        v.disarm(wait=False)
                    except VehicleError as e:
                        self.log.event('warning', v.sysid, msg=f'could not disarm: {e}')
            raise

    def hold(self, wait=True):
        """Hold every vehicle this script has commanded, except ones already landing or going home."""
        tasks = self._hold_all()
        if wait:
            self.wait(*tasks)

    def rtl(self, wait=True):
        """Send every armed vehicle home. They may cross paths: give them different RTL heights."""
        return self._each('rtl', [v for v in self._mine() if v.armed], wait)

    def land(self, wait=True):
        """Land everything that's flying, where it is."""
        return self._each('land', [v for v in self._mine() if v.airborne], wait)

    def _each(self, name, vehicles, wait):
        tasks = [getattr(v, name)(wait=False) for v in vehicles]
        if wait:
            self.wait(*tasks)

    def wait(self, *tasks):
        """Wait for commands started with wait=False. Raises the first error, once all have finished."""
        error = None
        for t in tasks:
            try:
                t.wait()
            except VehicleError as e:
                if error is None or error.code == 'interrupted':
                    error = e
        if error:
            raise error

    def sleep(self, seconds):
        """Like time.sleep, but stops with an error as soon as the fleet goes on hold."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_not_held()
            time.sleep(min(0.1, max(0, end - time.monotonic())))

    def set_limits(self, **changes):
        """For example fleet.set_limits(max_alt=60, max_distance=300)"""
        for k, v in changes.items():
            if not hasattr(self.limits, k):
                raise ArduFleetError(f'no limit called {k}. There are: {", ".join(asdict(self.limits))}')
            setattr(self.limits, k, v)
        self.log.event('config', limits=asdict(self.limits))

    # --- watching ------------------------------------------------------------------------------
    def _monitor(self):
        self._t_log = self._t_ask = time.monotonic()
        while not self._closed:
            time.sleep(0.1)
            try:
                self._monitor_once(time.monotonic())
            except Exception as e:      # the monitor must outlive any surprise
                try:
                    self.log.event('warning', msg=f'monitor: {e!r}')
                except Exception:
                    pass

    def _monitor_once(self, now):
        for v in list(self.vehicles.values()):
            try:
                self._watch_vehicle(v, now)
            except Exception as e:      # trouble with one vehicle must not hide the others
                self.log.event('warning', v.sysid, msg=f'monitor: {e!r}')
        if now - self._t_log >= STATE_LOG_S:
            self._t_log = now
            self._log_state()
        if now - self._t_ask >= 5:
            self._t_ask = now
            for v in list(self.vehicles.values()):
                if now - self._joined[v.sysid] < 60:
                    self._request(v.tel, [n for n in WANTED if n not in v.tel.seen])

    def _log_state(self):
        for sysid, tel in list(self._heard.items()):
            if tel.age(tel.t_any) > 60:
                continue
            v = self.vehicles.get(sysid)
            row = v.state if v else tel.snapshot()
            if v and v.target:
                row['target'] = [round(v.target[0], 7), round(v.target[1], 7), round(v.target[2], 1)]
                row['to_target'] = v._off(*v.target)
            self.log.event('state', sysid, **row)

    def _watch_vehicle(self, v, now):
        w = self._watch.setdefault(v.sysid, {'armed': v.armed})
        t, task = v.tel, v._task

        # Heard from?
        quiet = t.age(t.t_any)
        if quiet > LINK_LOST_S and not w.get('lost'):
            w['lost'] = True
            self.log.event('lost', v.sysid, msg=f'nothing heard for {quiet:.0f} s')
            if v.engaged and v.armed:
                self.fault(v, LinkLost(f'lost contact with {v.kind} {v.sysid}', v.sysid))
        elif quiet < 1 and w.pop('lost', None):
            self.log.event('back', v.sysid, msg='heard again')

        # Battery: a warning only, because holding would waste what's left
        if t.battery is not None and t.battery < self.limits.low_battery and v.armed and not w.get('battery'):
            w['battery'] = True
            e = VehicleError(f'{v.kind} {v.sysid} battery is low ({t.battery}%)', v.sysid)
            v.errors.append(e)
            self.log.event('warning', v.sysid, msg=str(e))

        armed_before, w['armed'] = w['armed'], v.armed
        if not v.engaged or not v.in_control:
            return
        if armed_before and not v.armed and task and not task.done and not task.ends_grounded and not task.cancelled:
            self._stop_task(v, VehicleError(f'{v.kind} {v.sysid} disarmed during {task.name}', v.sysid))
        if not v.armed:
            w.pop('pos_bad', None)
            return

        # Someone else flying it? (A failsafe moving between RTL and landing modes is fine.)
        mode, expected = v.mode, v.expected
        if mode not in expected and not (mode in v.SAFE and expected & v.SAFE):
            v.in_control = False
            self._stop_task(v, LostControl(f'{v.kind} {v.sysid} was switched to {mode} by a pilot, ground station '
                                           'or failsafe. Leaving it alone', v.sysid))
            return

        # Knows where it is?
        if not v.has_position:
            return
        flags = t.ekf_flags
        bad = t.age(t.t_pos) > LINK_LOST_S or (flags is not None
                                               and (not flags & EKF_POS_ABS or bool(flags & EKF_CONST_POS)))
        if not bad or w.get('lost'):
            w.pop('pos_bad', None)
        elif now - w.setdefault('pos_bad', now) > POSITION_BAD_S and w['pos_bad'] > 0:
            w['pos_bad'] = float('inf')         # report once, until it recovers
            self.fault(v, VehicleError(f'{v.kind} {v.sysid} lost its position estimate', v.sysid))

    def _stop_task(self, v, error):
        """Fault a vehicle, giving whoever is waiting on it the real reason"""
        task = v._task
        if task and not task.done:
            task.cancelled = error
        self.fault(v, error)

    # --- ending --------------------------------------------------------------------------------
    def close(self):
        self._closed = True
        self.link.close()

    def __enter__(self):
        return self

    def __exit__(self, kind, error, trace):
        if error is not None:
            self.fault(None, error)
            for v in self._mine():
                if v._task:
                    v._task._finished.wait(30)
        self.close()


def _family(mav_type):
    if mav_type in COPTER_TYPES:
        return 'copter'
    if mav_type in VTOL_TYPES:
        return 'vtol'
    return {mav.MAV_TYPE_FIXED_WING: 'plane', mav.MAV_TYPE_GROUND_ROVER: 'rover',
            mav.MAV_TYPE_SURFACE_BOAT: 'boat', mav.MAV_TYPE_SUBMARINE: 'sub'}.get(mav_type)


__all__ = ['Fleet', 'Limits', 'Vehicle']
