# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Vehicles, and how commands reach them.

Every command is one of three kinds:
  emergency  hold, land, rtl. Cancels whatever is running and repeats 5 times a second until the
             vehicle's own heartbeat shows the new mode. Never gives up by itself.
  normal     arm, mode, takeoff, speed. Sent, then retried on silence. A refusal is reported, not retried.
  streaming  goto and follow targets. Only the newest counts; it's re-sent once a second.

Sending and cancelling share one lock, so nothing from a cancelled command can go out after the
emergency that replaced it.
"""
import math
import threading
import time

from pymavlink import mavutil

from . import geo
from .errors import (Interrupted, LinkLost, LostControl, NoReply, NotReady, Refused, Unsupported, VehicleError,
                     WrongVehicle)
from .telemetry import MODES, TICK, command_name, result_name

mav = mavutil.mavlink

RETRIES = 5
# Kinds that are the same vehicle under another name: most quadplanes call themselves planes, and ArduRover
# is a rover or a boat by its frame
SAME_KIND = {'vtol': {'vtol', 'plane'}, 'plane': {'plane', 'vtol'}, 'rover': {'rover', 'boat'},
             'boat': {'boat', 'rover'}}


def same_kind(a, b):
    """True if kinds a and b can be the same vehicle"""
    return b in SAME_KIND.get(a, {a})
REPLY_S = 1.0               # wait this long for an answer before sending again
MODE_S = 1.5                # mode changes show in the 1 Hz heartbeat
EMERGENCY_GAP_S = 0.2
EMERGENCY_NEXT_S = 4.0      # link is fine but the mode isn't changing: try the next best mode
NO_PROGRESS_S = 30.0
HOLD_SETTLE_S = 15.0

REFUSALS = {mav.MAV_RESULT_DENIED, mav.MAV_RESULT_FAILED, mav.MAV_RESULT_UNSUPPORTED}
OK = {mav.MAV_RESULT_ACCEPTED, mav.MAV_RESULT_IN_PROGRESS}
EKF_POS_ABS, EKF_CONST_POS = 16, 128


class Task:
    """A running command. `wait=False` gives you one of these."""

    def __init__(self, vehicle, name):
        self.vehicle, self.name = vehicle, name
        self.cancelled = None       # reason (text or an error), once cancelled
        self.error = None
        self.finish_first = False   # later commands wait for this one, except emergencies
        self.ends_grounded = False  # the vehicle is expected to disarm during this one
        self._finished = threading.Event()

    @property
    def done(self):
        return self._finished.is_set()

    def wait(self, timeout=None):
        """Wait for it to finish. Raises whatever went wrong."""
        if not self._finished.wait(timeout):
            raise VehicleError(f'{self.name} still running after {timeout} s', self.vehicle.sysid)
        if self.error:
            raise self.error


class Vehicle:
    kind = 'vehicle'
    flies = False
    has_position = True             # False: never expected to know its latitude and longitude
    HOLD = LAND = ()                # modes to try, best first
    RTL_BECOMES = set()             # modes its RTL may switch to by itself
    SAFE = {'LAND', 'RTL', 'QLAND', 'QRTL', 'SMART_RTL', 'AUTOLAND'}    # hold-all leaves these alone
    arrive_m = 2.0
    takeoff_limit = 'min_takeoff'   # which limit sets its lowest takeoff
    needs_target_first = False      # before it accepts a speed
    _climbed_here = False           # see Vtol

    def __init__(self, fleet, telemetry):
        self.fleet, self.tel, self.log = fleet, telemetry, fleet.log
        self.sysid = telemetry.sysid
        telemetry.mode_names = MODES[self.kind]
        self.mode_numbers = {name: n for n, name in MODES[self.kind].items()}
        self.errors = []            # every VehicleError so far, oldest first
        self.in_control = True      # False once something else changes the mode
        self.engaged = False        # True once the script has commanded it
        self.expected = set()       # modes we may see without anyone interfering
        self.target = None          # lat, lon, alt
        self._task = None
        self._lock = threading.RLock()

    def __repr__(self):
        return f'<{self.kind} {self.sysid} {self.tel.mode}{" armed" if self.tel.armed else ""}>'

    # --- state for scripts ---------------------------------------------------------------------
    lat = property(lambda s: s.tel.lat)
    lon = property(lambda s: s.tel.lon)
    alt = property(lambda s: s.tel.alt, doc='metres above home')
    alt_msl = property(lambda s: s.tel.alt_msl)
    heading = property(lambda s: s.tel.heading)
    speed = property(lambda s: s.tel.speed, doc='ground speed, m/s')
    mode = property(lambda s: s.tel.mode)
    armed = property(lambda s: s.tel.armed)
    airborne = property(lambda s: s.flies and s.tel.airborne)
    battery = property(lambda s: s.tel.battery, doc='percent, None if unknown')
    voltage = property(lambda s: s.tel.voltage)
    home = property(lambda s: s.tel.home, doc='lat, lon, alt above sea level')
    last_error = property(lambda s: s.errors[-1] if s.errors else None)
    busy = property(lambda s: bool(s._task and not s._task.done))

    @property
    def state(self):
        return {**self.tel.snapshot(), 'type': self.kind, 'in_control': self.in_control,
                'doing': self._task.name if self.busy else None}

    def distance_to(self, lat, lon=None):
        """Metres over the ground to a point, or to another vehicle."""
        if isinstance(lat, Vehicle):
            lat, lon = lat.lat, lat.lon
        if None in (lat, lon, self.lat, self.lon):
            return None
        return geo.distance(self.lat, self.lon, lat, lon)

    # --- safety checks -------------------------------------------------------------------------
    def problems(self):
        """Reasons not to arm now, in words. Empty = ready. Anything the vehicle doesn't report is skipped."""
        t, lim, out = self.tel, self.fleet.limits, []
        if t.age(t.t_hb) > 3:
            out.append('no recent heartbeat')
        if self.has_position:
            out += self._position_problems()
        if t.battery is not None and t.battery < lim.min_battery:
            out.append(f'battery at {t.battery}%')
        if t.prearm_ok is False and not t.armed:
            why = [x for x in t.texts_since(time.monotonic() - 35) if 'rm:' in x]
            out.append(why[-1] if why else 'ArduPilot pre-arm checks are failing')
        return out

    def _position_problems(self):
        t, lim, out = self.tel, self.fleet.limits, []
        if t.age(t.t_pos) > 3:
            out.append('no recent position')
        if t.gps_fix is not None and t.gps_fix < 3:
            out.append('GPS has no 3D fix')
        elif t.satellites not in (None, 255) and t.satellites < lim.min_satellites:
            out.append(f'only {t.satellites} satellites')
        if t.hdop is not None and t.hdop > lim.max_hdop:
            out.append(f'GPS accuracy is poor (HDOP {t.hdop:.1f})')
        if t.ekf_flags is not None and (not t.ekf_flags & EKF_POS_ABS or t.ekf_flags & EKF_CONST_POS):
            out.append('position estimate is still settling')
        return out

    def wait_ready(self, timeout=60, wait=True):
        """Wait until the vehicle is safe to arm."""
        return self._run('wait until ready', lambda task: self._wait_ready(task, timeout), wait)

    def _wait_ready(self, task, timeout):
        end, t_ask = time.monotonic() + timeout, 0.0
        while self.problems() and time.monotonic() < end:
            if self.tel.prearm_ok is False and not self.tel.armed and time.monotonic() - t_ask > 5:
                # ArduPilot only says why every 30 s, unless asked
                t_ask = time.monotonic()
                self._send(task, lambda m: m.command_long_send(
                    self.sysid, self.tel.compid, mav.MAV_CMD_RUN_PREARM_CHECKS, 0, 0, 0, 0, 0, 0, 0, 0))
            if any(p.startswith(('battery at', 'set Q_GUIDED_MODE')) for p in self.problems()):
                break                               # won't get better by waiting
            if any('mode not armable' in p.lower() for p in self.problems()) and self.mode != 'GUIDED':
                self._set_mode(task, 'GUIDED')      # still in the mode it landed in last time
            self._wait(task, lambda: not self.problems(), 0.5)
        if self.problems():
            raise NotReady(f"{self.kind} {self.sysid} isn't ready: {'; '.join(self.problems())}", self.sysid)

    def _check_target(self, lat, lon, alt):
        lim = self.fleet.limits
        if not all(map(math.isfinite, (lat, lon))) or not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise NotReady(f'target {lat}, {lon} is not a real place', self.sysid)
        origin = self.home[:2] if self.home else (self.lat, self.lon)
        if None in origin:
            raise NotReady('own position unknown', self.sysid)
        d = geo.distance(*origin, lat, lon)
        if d > lim.max_distance:
            raise NotReady(f'target is {d:.0f} m from home, over the {lim.max_distance:.0f} m limit', self.sysid)
        if self.flies:
            self._check_alt(alt)

    def _check_alt(self, alt):
        lim = self.fleet.limits
        if not (math.isfinite(alt) and lim.min_alt <= alt <= lim.max_alt):
            raise NotReady(f'height {alt} m is outside {lim.min_alt:.0f}-{lim.max_alt:.0f} m', self.sysid)

    def _takeoff_alt(self, alt):
        lowest = getattr(self.fleet.limits, self.takeoff_limit)
        if alt is None:
            return lowest
        if alt < lowest:
            self.log.event('warning', self.sysid, msg=f'takeoff to {alt} m raised to the {lowest:.0f} m minimum')
            return lowest
        return alt

    def _check_speed(self, speed):
        if not 0 < speed <= self.fleet.limits.max_speed:
            raise NotReady(f'speed {speed} m/s is outside 0-{self.fleet.limits.max_speed:.0f} m/s', self.sysid)

    def _check_armed(self):
        """Arming is always its own step in a script: takeoff() never does it"""
        if not self.tel.armed:
            raise NotReady(f"{self.kind} {self.sysid} isn't armed, call arm() first (it may have disarmed itself "
                           "after waiting on the ground)", self.sysid)

    def _check_moving(self):
        if not self.tel.armed:
            raise NotReady(f"{self.kind} {self.sysid} isn't armed", self.sysid)
        if self.flies and not self.airborne:
            raise NotReady(f"{self.kind} {self.sysid} isn't flying, call takeoff() first", self.sysid)

    # --- running commands ----------------------------------------------------------------------
    def _run(self, name, work, wait, emergency=False, ends_grounded=False, finish_first=False):
        before = self._task
        if before and before.finish_first and not before.done and not emergency:
            before.wait()           # a goto straight after takeoff must not cut the climb short
        task = Task(self, name)
        task.ends_grounded, task.finish_first = ends_grounded, finish_first
        with self._lock:
            if not emergency:
                self.fleet.check_not_held()
            if not self.in_control:
                raise LostControl(f"{self.kind} {self.sysid} is under someone else's control "
                                  f'(mode {self.mode}). Call take_control() to have it back', self.sysid)
            if self._task and not self._task.done:
                self._task.cancelled = f'replaced by {name}'
            self._task = task
            if not self.engaged:
                self.engaged = True
                self.expected = {self.mode}
        self.log.event('op_start', self.sysid, msg=name)

        def body():
            t0 = time.monotonic()
            try:
                work(task)
                self.log.event('op_done', self.sysid, msg=name, seconds=round(time.monotonic() - t0, 1))
            except Interrupted as e:
                task.error = e
                self.log.event('op_error', self.sysid, msg=f'{name} stopped: {e}')
            except Exception as e:
                if not isinstance(e, VehicleError):
                    e = VehicleError(f'internal error in {name}: {e!r}', self.sysid)
                task.error = e
                self.fleet.fault(self, e)
            finally:
                task._finished.set()
        threading.Thread(target=body, name=f'{self.sysid}-{name}', daemon=True).start()
        if not wait:
            return task
        task.wait()

    def _alive(self, task):
        if isinstance(task.cancelled, VehicleError):
            raise task.cancelled
        if task.cancelled:
            raise Interrupted(task.cancelled, self.sysid)

    def _send(self, task, fn):
        with self._lock:            # shared with cancelling: see the top of the file
            self._alive(task)
            self._check_identity()
            return self.fleet.link.send(fn)

    def _log_send(self, sent, **fields):
        """A 'send' line for what went out; while the link is down nothing goes out, so nothing is logged
        (one 'not_sent' line marks the start of each gap)"""
        if sent:
            self._unsent = False
            self.log.event('send', self.sysid, **fields)
        elif not getattr(self, '_unsent', False):
            self._unsent = True
            self.log.event('not_sent', self.sysid, msg=f"{fields.get('msg')}: not connected, still trying")

    def wrong_vehicle(self):
        """A WrongVehicle error if this ID is no longer the kind of vehicle it was taken as (a simulator
        restarted with different vehicles, or IDs reused), else None"""
        now = self.tel.kind
        if now is None or now not in KINDS or same_kind(self.kind, now):
            return None
        return WrongVehicle(f'ID {self.sysid} is now a {now}, not the {self.kind} it was taken as: '
                            f'sending it nothing more', self.sysid)

    def _check_identity(self):
        """The last check before anything goes out. A different vehicle gets nothing more, and the
        fleet-wide hold that follows leaves it alone."""
        error = self.wrong_vehicle()
        if error:
            self.in_control = False
            raise error

    def _wait(self, task, test, timeout):
        """True as soon as test() is true, False on timeout. Stops at once if the task is cancelled."""
        end = time.monotonic() + timeout
        while True:
            self._alive(task)
            if test():
                return True
            if time.monotonic() >= end:
                return False
            with self.tel.cond:
                self.tel.cond.wait(TICK)

    def _pause(self, task, seconds):
        self._wait(task, lambda: False, seconds)

    def _until(self, task, test, timeout, what):
        if not self._wait(task, test, timeout):
            raise NoReply(f'{self.kind} {self.sysid} did not {what} within {timeout:.0f} s', self.sysid)

    def _why(self, since):
        """The vehicle's own explanation, if it sent one"""
        texts = self.tel.texts_since(since)
        return f": {'; '.join(dict.fromkeys(texts))}" if texts else ''

    def _command(self, task, command, params=(), done=None, done_s=3.0, what=None, place=None):
        """
        Normal command: send, wait for an answer, retry on silence.
        `done` is a test that it really happened. It counts even when the ACK got lost.
        `place` = (lat, lon, alt) sends COMMAND_INT with a height above home.
        """
        what = what or command_name(command).lower()
        p = (list(params) + [0] * 7)[:7]
        start = time.monotonic()
        accepted = False

        def answers():
            return self.tel.acks_since(t, command)

        for n in range(RETRIES):
            t = time.monotonic()
            if place:
                sent = self._send(task, lambda m: m.command_int_send(
                    self.sysid, self.tel.compid, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command, 0, 0, *p[:4],
                    int(place[0] * 1e7), int(place[1] * 1e7), place[2]))
            else:
                sent = self._send(task, lambda m: m.command_long_send(self.sysid, self.tel.compid, command, n, *p))
            self._log_send(sent, msg=what, attempt=n + 1, params=p, place=place)
            if n:
                self.log.event('retry', self.sysid, msg=what, attempt=n + 1)
            self._wait(task, lambda: answers() or (done and done()), REPLY_S)
            result = answers()[-1].result if answers() else None
            if result in REFUSALS:
                # A repeat is often refused because the first one worked and its answer was lost
                # (already taking off, already armed). Give the first one time to show.
                if done and self._wait(task, done, done_s if n else 0):
                    break
                self._pause(task, 0.4)      # the reason comes as a separate text
                self.log.event('refused', self.sysid, msg=what, result=result_name(result))
                raise Refused(f'{self.kind} {self.sysid} refused to {what} ({result_name(result)}){self._why(t)}',
                              self.sysid)
            if result in OK:
                accepted = True
                if not done or self._wait(task, done, done_s):
                    break
            elif done and done():
                break
            elif result is not None:
                self._pause(task, REPLY_S)  # temporarily rejected: give it a moment
        else:
            if accepted:
                what = f'accepted "{what}" but nothing happened'
            else:
                what = f'did not answer "{what}" after {RETRIES} tries'
            raise NoReply(f'{self.kind} {self.sysid} {what}{self._why(start)}', self.sysid)
        self.log.event('confirmed', self.sysid, msg=what, seconds=round(time.monotonic() - start, 1))

    def _send_mode(self, task, mode, n):
        number = self.mode_numbers[mode]
        # Alternate the two ways of asking: SET_MODE is older and more widely supported
        if n % 2 == 0:
            sent = self._send(task, lambda m: m.set_mode_send(self.sysid, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                                              number))
        else:
            sent = self._send(task, lambda m: m.command_long_send(
                self.sysid, self.tel.compid, mav.MAV_CMD_DO_SET_MODE, 0, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                number, 0, 0, 0, 0, 0))
        self._log_send(sent, msg=f'mode {mode}', attempt=n + 1)

    def _mode_refused(self, t):
        acks = self.tel.acks_since(t, mav.MAVLINK_MSG_ID_SET_MODE, mav.MAV_CMD_DO_SET_MODE)
        return bool(acks) and acks[-1].result in REFUSALS

    def _set_mode(self, task, mode):
        if self.mode == mode:
            self.expected = {mode}
            return
        self.expected = self.expected | {self.mode, mode}
        start = time.monotonic()
        for n in range(RETRIES):
            t = time.monotonic()
            self._send_mode(task, mode, n)
            self._wait(task, lambda: self.mode == mode or self._mode_refused(t), MODE_S)
            if self.mode == mode:
                self.expected = {mode}
                self.log.event('confirmed', self.sysid, msg=f'mode {mode}', seconds=round(time.monotonic() - start, 1))
                return
            if self._mode_refused(t):
                self._pause(task, 0.4)
                raise Refused(f'{self.kind} {self.sysid} refused mode {mode}{self._why(t)}', self.sysid)
        raise NoReply(f'{self.kind} {self.sysid} did not change to {mode} after {RETRIES} tries', self.sysid)

    def _force_mode(self, task, modes, may_refuse=False, then=()):
        """
        Emergency: repeat until the vehicle's heartbeat shows one of `modes`. Returns the one it took.
        `may_refuse`: give up with an error if the vehicle keeps answering no. Silence never counts as no.
        `then`: modes the vehicle may move on to by itself (RTL becoming QRTL). Seeing one, other than the
        mode it started in, means it got there and moved on: asking again would drag it back.
        """
        self.expected = {self.mode, *modes, *then}
        moved_on = set(then) - {self.mode}
        t0 = t_mode = t_told = time.monotonic()
        i = n = 0
        while True:
            mode = modes[i]
            t = time.monotonic()
            self._send_mode(task, mode, n)
            n += 1
            self._wait(task, lambda: self._mode_refused(t), EMERGENCY_GAP_S)
            # Only believe a heartbeat that's newer than our first message: an older one could be
            # overtaken by something sent just before the emergency
            if self.tel.t_hb > t0 + 0.2 and (self.mode in modes or self.mode in moved_on):
                self.expected = {self.mode}
                self.log.event('confirmed', self.sysid, msg=f'mode {self.mode}', attempts=n,
                               seconds=round(time.monotonic() - t0, 1))
                return self.mode
            now = time.monotonic()
            heard = self.tel.age(self.tel.t_hb) < 2
            if may_refuse and self._mode_refused(t) and now - t0 > EMERGENCY_NEXT_S:
                raise Refused(f'{self.kind} {self.sysid} refused {mode}{self._why(t0)}', self.sysid)
            if self._mode_refused(t) or (heard and now - t_mode > EMERGENCY_NEXT_S):
                if len(modes) > 1:
                    i = (i + 1) % len(modes)
                    self.log.event('warning', self.sysid,
                                   msg=f'{mode} not possible{self._why(t_mode)}, trying {modes[i]}')
                t_mode = now
            if now - t_told > 5:
                t_told = now
                self.log.event('warning', self.sysid, msg=f'still trying to get {mode} through ({n} sent, '
                                                          f'last heard {self.tel.age(self.tel.t_any):.0f} s ago)')

    # --- commands ------------------------------------------------------------------------------
    def take_control(self):
        """Take a vehicle back after a pilot or ground station changed its mode."""
        with self._lock:
            self.in_control = True
            self._climbed_here = False      # no telling where it's been sent since
            self.expected = {self.mode}
        self.log.event('fleet', self.sysid, msg='script took control back')

    def arm(self, wait=True):
        """
        Safety checks, then arm. Propellers may spin. The mode is left alone, unless ArduPilot can't arm in it.
        Copters soon disarm themselves on the ground, normally after 10 s, so take off promptly.
        """
        return self._run('arm', self._arm, wait)

    def _arm(self, task):
        if self.tel.armed:
            return
        self._wait_ready(task, 30)
        try:
            self._command(task, mav.MAV_CMD_COMPONENT_ARM_DISARM, [1], done=lambda: self.tel.armed, what='arm')
        except Refused as e:
            if 'mode not armable' not in str(e).lower() or self.mode == 'GUIDED':
                raise
            self._set_mode(task, 'GUIDED')      # still in the mode it landed in, and the warning was missed
            self._command(task, mav.MAV_CMD_COMPONENT_ARM_DISARM, [1], done=lambda: self.tel.armed, what='arm')

    def disarm(self, wait=True):
        """Stop the motors. Never forced: ArduPilot refuses in the air."""
        def work(task):
            if self.airborne:
                raise NotReady(f"{self.kind} {self.sysid} is in the air, won't disarm", self.sysid)
            if self.tel.armed:
                self._command(task, mav.MAV_CMD_COMPONENT_ARM_DISARM, [0], done=lambda: not self.tel.armed,
                              what='disarm')
        return self._run('disarm', work, wait, emergency=True, ends_grounded=True)

    def hold(self, wait=True):
        """Stop here: hover, circle or park, whatever this vehicle does."""
        return self._run('hold', self._hold, wait, emergency=True)

    def _hold(self, task):
        """Returns the mode it's holding in, None if there was nothing to do"""
        # It may be about to arm: an arm command could have gone out just before this hold
        if not self.tel.armed and not self._wait(task, lambda: self.tel.armed, 2.0):
            return None
        self.target = None
        if self.flies and not self.airborne:
            # Armed on the ground: the safest hold is motors off. An ordinary disarm, which
            # ArduPilot refuses if it's really in the air, so the hold below still follows.
            task.ends_grounded = True
            sent = self._send(task, lambda m: m.command_long_send(
                self.sysid, self.tel.compid, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0))
            self._log_send(sent, msg='disarm (on the ground)')
            if self._wait(task, lambda: not self.tel.armed, 1.5):
                return None
        self._finish_climb_out(task)
        return self._force_mode(task, self._hold_modes())

    def _finish_climb_out(self, task):
        """Planes only: get high enough to turn safely"""

    def _hold_modes(self):
        return self.HOLD

    def rtl(self, wait=True):
        """
        Switch to the vehicle's own RTL mode, nothing else: its own settings decide height, route and landing.
        Waits until it's back and landed, or circling home if that's all its RTL does.
        """
        def work(task):
            self.target = None
            self._force_mode(task, ('RTL',), may_refuse=True, then=self.RTL_BECOMES)
            self.expected = {'RTL'} | self.RTL_BECOMES
            self._until(task, self._is_home, 900, 'get home')
        return self._run('rtl', work, wait, emergency=True, ends_grounded=True)

    def _is_home(self):
        return bool(self.home and self.distance_to(*self.home[:2]) < 10 and self.speed < 0.5)

    def _cannot(self, what):
        def work(task):
            raise Unsupported(f"a {self.kind} can't {what} ({self.kind} {self.sysid})", self.sysid)
        self._run(what, work, True)

    def takeoff(self, alt=None, wait=True):
        self._cannot('take off')

    def land(self, wait=True):
        self._cannot('land')

    def transition(self, to, wait=True):
        self._cannot('transition')

    def goto(self, lat, lon, alt=None, speed=None, wait=True):
        """
        Go to a point. `alt` is metres above home (default: stay at this height), `speed` is m/s.
        Done on arrival, after which the vehicle hovers, circles or stops there.
        """
        def work(task):
            self._check_moving()
            height = alt if alt is not None else max(self.alt or 0, self.fleet.limits.min_alt)
            self._check_target(lat, lon, height)
            if speed is not None:
                self._check_speed(speed)
            self._set_mode(task, 'GUIDED')
            if speed is not None:
                if self.needs_target_first:
                    self._aim(task, lat, lon, height)
                self._set_speed(task, speed)
            self._travel(task, lat, lon, height)
        return self._run(f'goto {lat:.6f}, {lon:.6f}' + (f' at {alt} m' if alt is not None else ''), work, wait)

    def _set_speed(self, task, speed):
        self._command(task, mav.MAV_CMD_DO_CHANGE_SPEED, [1, speed, -1], what='change speed')

    def _aim(self, task, lat, lon, alt, first=True):
        """Send one position target (copter, rover, boat). These get no ACK, so _travel repeats them."""
        mask = (mav.POSITION_TARGET_TYPEMASK_VX_IGNORE | mav.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE | mav.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_AY_IGNORE | mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE | mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        self.target = (lat, lon, alt)
        sent = self._send(task, lambda m: m.set_position_target_global_int_send(
            0, self.sysid, self.tel.compid, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mask,
            int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, 0, 0))
        self._log_send(sent, msg='target', lat=round(lat, 7), lon=round(lon, 7), alt=round(alt, 1),
                       off=self._off(lat, lon, alt))

    def _off(self, lat, lon, alt):
        """Metres from a point, in 3D for things that fly"""
        d = self.distance_to(lat, lon)
        return None if d is None else round(math.hypot(d, (self.alt - alt) if self.flies else 0), 1)

    def _arrived(self, lat, lon, alt):
        return self._off(lat, lon, alt) <= self.arrive_m

    def _travel(self, task, lat, lon, alt):
        best, t_best, first = float('inf'), time.monotonic(), True
        while True:
            self._aim(task, lat, lon, alt, first)
            first = False
            if self._wait(task, lambda: self._arrived(lat, lon, alt), 1.0):
                return
            off, now = self._off(lat, lon, alt), time.monotonic()
            if off < best - 1:
                best, t_best = off, now
            elif now - t_best > NO_PROGRESS_S:
                raise NoReply(f'{self.kind} {self.sysid} stopped getting closer to its target, {off} m to go',
                              self.sysid)

    def follow(self, other, alt=None, seconds=60, north=0.0, east=0.0, wait=True):
        """Keep above (or `north`/`east` metres from) another vehicle for a while, twice a second."""
        def work(task):
            self._check_moving()
            if other is self:
                raise NotReady("can't follow itself", self.sysid)
            height = alt if alt is not None else self.alt
            gap, aside = self.fleet.limits.separation, math.hypot(north, east)
            if self.flies and other.airborne and abs(height - other.alt) < gap and aside < gap:
                raise NotReady(f'that would put it within {gap:.0f} m of {other.kind} {other.sysid}', self.sysid)
            if not self.flies and not other.airborne and aside < gap:
                raise NotReady(f'give a north/east offset of at least {gap:.0f} m, or it will drive into '
                               f'{other.kind} {other.sysid}', self.sysid)
            self._set_mode(task, 'GUIDED')
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if other.tel.age(other.tel.t_pos) > 3:
                    raise LinkLost(f'lost sight of {other.kind} {other.sysid} while following it', self.sysid)
                lat, lon = geo.offset(other.lat, other.lon, north, east)
                self._check_target(lat, lon, height)
                self._aim(task, lat, lon, height)
                self._pause(task, 0.5)
        return self._run(f'follow {other.sysid}', work, wait)


# --- the kinds ----------------------------------------------------------------------------------
class Copter(Vehicle):
    kind, flies = 'copter', True
    HOLD = ('GUIDED', 'LOITER', 'LAND')
    LAND = ('LAND',)
    arrive_m = 1.5

    def hold(self, how='guided', wait=True):
        """
        Hover here. 'guided' sends the current position back as a GUIDED target and ignores the sticks.
        'loiter' hands over to LOITER, which obeys the sticks: with the throttle stick at the bottom the
        copter descends, so that's swapped for 'guided'.
        """
        def work(task):
            if how not in ('guided', 'loiter'):
                raise NotReady("hold() takes 'guided' or 'loiter'", self.sysid)
            self._hold(task, how)
        return self._run('hold' if how == 'guided' else f'hold in {how}', work, wait, emergency=True)

    @property
    def _stick_low(self):
        """LOITER would descend. Not known counts as low."""
        return self.tel.throttle_stick is None or self.tel.throttle_stick < 1400

    def _hold(self, task, how='guided'):
        if how == 'loiter' and self._stick_low and self.tel.throttle_stick is not None:
            self.log.event('warning', self.sysid, msg=f'throttle stick is low ({self.tel.throttle_stick}), LOITER '
                                                      'would descend. Holding in GUIDED')
            how = 'guided'
        fallback = ('LAND',) if self._stick_low else ('LOITER', 'LAND')
        if how == 'loiter':
            self._hold_in = ('LOITER', 'LAND')
        elif self.lat is not None and self._fresh_position(task):
            self._hold_in = ('GUIDED', *fallback)
        else:
            self._hold_in = fallback
        # Read the position once. Re-reading it on every send would let the hold point drift.
        point = (self.lat, self.lon, self.alt)
        if self._hold_in[0] == 'GUIDED' and self.mode == 'GUIDED' and self.airborne:
            self._aim(task, *point)         # already in GUIDED: stop first, confirm after
        if Vehicle._hold(self, task) != 'GUIDED':
            return
        # A target gets no ACK, so repeat the same point until the copter has visibly stopped there
        end = time.monotonic() + HOLD_SETTLE_S
        while time.monotonic() < end:
            self._aim(task, *point)
            if self._wait(task, lambda: self._off(*point) < 3 and self.speed < 0.5, 0.5):
                return
        if self._stick_low:
            self.log.event('warning', self.sysid, msg='slow to settle at its GUIDED target. Staying in GUIDED, '
                                                      'because LOITER could descend')
            return
        self.log.event('warning', self.sysid, msg='not holding its GUIDED target, trying LOITER')
        self._force_mode(task, ('LOITER', 'LAND'))

    def _fresh_position(self, task):
        """
        Wait for a position under 2 s old. In case the vehicle can hear us though we can't hear it, keep
        sending the last place we know it was. False if it's talking but has no position.
        """
        fresh = lambda: self.tel.age(self.tel.t_pos) < 2        # noqa: E731
        last, heard, n = (self.lat, self.lon, self.alt), None, 0
        while not fresh():
            if self.tel.age(self.tel.t_hb) < 2:
                heard = heard or time.monotonic()
                if time.monotonic() - heard > 3:
                    return False
            else:
                heard = None
            self._send_mode(task, 'GUIDED', n)
            self._aim(task, *last)
            n += 1
            self._wait(task, fresh, EMERGENCY_GAP_S)
        return True

    def _hold_modes(self):
        return self._hold_in

    def takeoff(self, alt=None, wait=True):
        """
        Climb to `alt` metres above home, in GUIDED. Must already be armed. Always goes to at least 10 m
        (the min_takeoff limit). To fly lower, goto() a lower height afterwards.
        """
        alt = self._takeoff_alt(alt)

        def work(task):
            self._check_alt(alt)
            if self.airborne:
                raise NotReady(f'{self.kind} {self.sysid} is already flying', self.sysid)
            self._check_armed()
            self._wait_ready(task, 5)
            self._set_mode(task, 'GUIDED')
            self._check_armed()
            self._climb(task, alt)
        return self._run(f'takeoff to {alt} m', work, wait, finish_first=True)

    def _climb(self, task, alt):
        ground = self.alt
        self._command(task, mav.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, alt],
                      done=lambda: self.alt > ground + 0.5, done_s=10, what='take off')
        best, t_best = self.alt, time.monotonic()
        while not self._wait(task, lambda: self.alt >= alt - 1, 1.0):
            if self.alt > best + 0.3:
                best, t_best = self.alt, time.monotonic()
            elif time.monotonic() - t_best > 10:
                raise NoReply(f'{self.kind} {self.sysid} stopped climbing at {self.alt:.0f} m', self.sysid)

    def land(self, wait=True):
        """Land here. Waits until the motors stop."""
        def work(task):
            self.target = None
            self._force_mode(task, self.LAND)
            self._until(task, lambda: not self.tel.armed, 300, 'land')
        return self._run('land', work, wait, emergency=True, ends_grounded=True)

    def _is_home(self):
        return not self.tel.armed


class Plane(Vehicle):
    kind, flies = 'plane', True
    takeoff_limit = 'min_takeoff_plane'
    HOLD = ('LOITER', 'CIRCLE', 'RTL')
    RTL_BECOMES = {'AUTO', 'AUTOLAND'}      # RTL_AUTOLAND: goes on to its landing plan
    TAKEOFF_ALT_DEFAULT, RADIUS_DEFAULT = 50.0, 80.0

    def takeoff(self, alt=None, wait=True):
        """
        Fixed-wing takeoff straight ahead, then circle at `alt`. Must already be armed. The motor starts at once.
        The climb-out uses the plane's own TKOFF_ settings. Always goes to at least 20 m
        (the min_takeoff_plane limit).
        """
        alt = self._takeoff_alt(alt)

        def work(task):
            self._check_alt(alt)
            if self.airborne:
                raise NotReady(f'plane {self.sysid} is already flying', self.sysid)
            climb_to = self.fleet.param(self.tel, 'TKOFF_ALT') or self.TAKEOFF_ALT_DEFAULT
            self._check_armed()
            self._wait_ready(task, 5)
            self._set_mode(task, 'TAKEOFF')
            ground, safe = self.alt, min(alt, climb_to - 5)      # no turning before then
            self._until(task, lambda: self.alt > ground + 5, 30, 'leave the ground')
            self._until(task, lambda: self.alt >= safe, 120, f'climb to {safe:.0f} m')
            self._set_mode(task, 'GUIDED')
            self._aim(task, self.lat, self.lon, alt)
            self._until(task, lambda: abs(self.alt - alt) < 8, 180, f'reach {alt} m')
        return self._run(f'takeoff to {alt} m', work, wait, finish_first=True)

    def _finish_climb_out(self, task):
        """
        Hold starts a turn, which could put a wing in the ground just after takeoff. TAKEOFF mode climbs straight ahead, so leave it to reach the lowest takeoff height first. Above that, carry on at once.
        """
        enough = self.fleet.limits.min_takeoff_plane
        if self.mode != 'TAKEOFF' or self.alt is None or self.alt >= enough:
            return
        self.log.event('warning', self.sysid, msg=f'only {self.alt:.0f} m up, climbing straight ahead to '
                                                  f'{enough:.0f} m before turning')
        best, t_best = self.alt, time.monotonic()
        while not self._wait(task, lambda: self.alt >= enough, 0.5):
            if self.alt > best + 0.5:
                best, t_best = self.alt, time.monotonic()
            elif time.monotonic() - t_best > 10:
                self.log.event('warning', self.sysid, msg=f'stopped climbing at {self.alt:.0f} m, turning anyway')
                return

    def _aim(self, task, lat, lon, alt, first=True):
        # Planes ignore the usual position target and take DO_REPOSITION, which does get an ACK.
        # So it's sent until acknowledged, once, and not repeated by _travel.
        if not first:
            return
        self.target = (lat, lon, alt)
        # speed: unchanged, flag 0: stay in GUIDED, radius 0: the plane's own, direction: clockwise
        self._command(task, mav.MAV_CMD_DO_REPOSITION, [-1, 0, 0, 0], place=(lat, lon, alt), what='go to target')

    def _set_speed(self, task, speed):
        self._command(task, mav.MAV_CMD_DO_CHANGE_SPEED, [0, speed, -1], what='change airspeed')

    def _radius(self):
        return abs(self.tel.params.get('WP_LOITER_RAD') or self.RADIUS_DEFAULT)

    def _arrived(self, lat, lon, alt):
        """Circling the point at the right height"""
        return self.distance_to(lat, lon) < self._radius() * 1.4 + 10 and abs(self.alt - alt) < 10

    def follow(self, *args, **kwargs):
        self._cannot('follow another vehicle yet')

    def _is_home(self):
        return bool(self.home and self.distance_to(*self.home[:2]) < self._radius() * 1.6 + 20)

    def land(self, wait=True):
        """
        Land using the plane's own landing plan if it has one, otherwise AUTOLAND (recent ArduPilot,
        lands along the direction it took off). If neither is possible it carries on circling.
        """
        def work(task):
            self.target = None
            self.expected = {self.mode, 'AUTO', 'AUTOLAND'}
            try:
                self._command(task, mav.MAV_CMD_DO_LAND_START, done=lambda: self.mode == 'AUTO',
                              what='start its landing plan')
                self.expected = {'AUTO'}
            except Refused as plan:
                try:
                    self._set_mode(task, 'AUTOLAND')
                except VehicleError as auto:
                    raise Refused(f'plane {self.sysid} has no way to land. {plan}. {auto}', self.sysid) from None
            self._until(task, lambda: not self.tel.armed, 600, 'land and stop')
        return self._run('land', work, wait, emergency=True, ends_grounded=True)


class Vtol(Copter):
    """
    A quadplane. takeoff() and land() are vertical. goto() flies like a plane, then stops and hovers.
    That needs Q_GUIDED_MODE = 1 on the aircraft, so it won't get ready without it. With 0, a GUIDED target
    given while hovering would send it off as a plane. The code still copes with 0, for an aircraft that was
    already flying when the script started.
    """
    kind = 'vtol'
    HOLD = ('LOITER', 'RTL')
    LAND = ('QLAND',)
    RTL_BECOMES = {'QRTL', 'QLAND', 'AUTO', 'AUTOLAND'}
    RADIUS_DEFAULT = Plane.RADIUS_DEFAULT

    _set_speed, _radius, follow = Plane._set_speed, Plane._radius, Plane.follow
    _climbed_here = False       # took off and hasn't been sent anywhere since, so GUIDED means hovering

    def _climb(self, task, alt):
        self._climbed_here = True
        super()._climb(task, alt)

    def _aim(self, task, lat, lon, alt, first=True):
        self._climbed_here = False
        Plane._aim(self, task, lat, lon, alt, first)

    @property
    def hovering(self):
        return self.tel.vtol_state == mav.MAV_VTOL_STATE_MC

    def problems(self):
        out = super().problems()
        if not self._guided_hovers:
            if 'Q_GUIDED_MODE' in self.tel.params:
                out.append('set Q_GUIDED_MODE to 1 on the aircraft, so that it can hover in GUIDED')
            else:
                out.append("can't read Q_GUIDED_MODE from the aircraft")
        return out

    def _wait_ready(self, task, timeout):
        self.fleet.param(self.tel, 'Q_GUIDED_MODE')     # in case it was missed earlier
        super()._wait_ready(task, timeout)

    @property
    def _guided_hovers(self):
        return (self.tel.params.get('Q_GUIDED_MODE') or 0) >= 1

    def _stick_centred(self):
        return self.tel.throttle_stick is not None and 1400 <= self.tel.throttle_stick <= 1600

    def _arrived(self, lat, lon, alt):
        if self._guided_hovers:
            return self._off(lat, lon, alt) < 5
        return Plane._arrived(self, lat, lon, alt)

    def _is_home(self):
        # With Q_RTL_MODE 0, the default, RTL only circles home as a plane. Otherwise it goes on to land.
        return not self.tel.armed or (not self.tel.params.get('Q_RTL_MODE') and not self.hovering
                                      and Plane._is_home(self))

    def hold(self, wait=True):
        """Hover if it's hovering, circle if it's flying like a plane."""
        return Vehicle.hold(self, wait)

    def _hold_modes(self):
        """
        Hovering just after takeoff, GUIDED holds position and ignores the sticks, so stay in it.
        Not after a goto, when GUIDED would carry on to the old target. What we last asked for decides
        this, because the reported VTOL state can flicker and lag.
        QLOITER obeys the throttle stick, so it's only safe with the stick centred.
        """
        if self.mode == 'GUIDED' and self._climbed_here:
            return ('GUIDED', 'QLAND')
        if self.mode == 'GUIDED' and not self._guided_hovers:
            return self.HOLD
        if not self.hovering:
            return self.HOLD
        if self._guided_hovers:
            return ('GUIDED', 'QLAND')
        if self._stick_centred():
            return ('QLOITER', 'QLAND')
        return ('QLAND',)

    def _hold(self, task):
        if Vehicle._hold(self, task) == 'GUIDED' and not self._climbed_here and self.airborne:
            self._aim(task, self.lat, self.lon, max(self.alt, self.fleet.limits.min_alt))

    def transition(self, to, wait=True):
        """Change flight style where it is: 'plane' to circle on the wing, 'hover' to stop and hover."""
        def work(task):
            self._check_moving()
            # ArduPilot only accepts its VTOL transition command inside AUTO missions, so this uses modes
            if to == 'plane':
                self._set_mode(task, 'LOITER')
                self._until(task, lambda: self.tel.vtol_state == mav.MAV_VTOL_STATE_FW, 60, 'reach plane flight')
            elif to == 'hover':
                if self._guided_hovers:
                    self._set_mode(task, 'GUIDED')
                    self._aim(task, self.lat, self.lon, self.alt)
                elif self._stick_centred():
                    self._set_mode(task, 'QLOITER')
                else:
                    raise NotReady(f'vtol {self.sysid} would sink: hovering here obeys the throttle stick, which is '
                                   'not centred. Centre it, or set Q_GUIDED_MODE to 1 on the aircraft', self.sysid)
                self._until(task, lambda: self.hovering and self.speed < 2, 90, 'slow down to a hover')
            else:
                raise NotReady("transition() takes 'plane' or 'hover'", self.sysid)
        return self._run(f'transition to {to}', work, wait)


class Rover(Vehicle):
    kind = 'rover'
    HOLD = ('HOLD',)
    arrive_m = 3.5
    needs_target_first = True


class Boat(Rover):
    kind = 'boat'
    HOLD = ('LOITER', 'HOLD')       # HOLD only stops the motor, so a boat drifts
    arrive_m = 5.0


class Sub(Vehicle):
    """
    A submarine, assumed never to know its position. So no goto or follow: only arm, disarm, hold (keeps its
    depth) and surface. land() and rtl() both mean surface, the nearest it has to a safe way home.
    """
    kind = 'sub'
    has_position = False
    HOLD = ('ALT_HOLD', 'SURFACE')
    SURFACE = ('SURFACE',)
    SAFE = {'SURFACE'}

    def _surface(self, name, wait):
        def work(task):
            if self.alt is not None and self.alt > -0.5:
                # Already up. ArduSub would switch SURFACE straight back to ALT_HOLD, so go there directly.
                self._force_mode(task, self.HOLD)
                return
            self._force_mode(task, self.SURFACE)
            self.expected = {'SURFACE', 'ALT_HOLD'}     # may hold its depth by itself once it's up
            if self.alt is None:
                self.log.event('warning', self.sysid, msg="sends no depth, so can't tell when it's at the surface")
                return
            self._until(task, lambda: self.alt > -1, 300, 'surface')
        return self._run(name, work, wait, emergency=True, ends_grounded=True)

    def land(self, wait=True):
        """Come to the surface."""
        return self._surface('surface', wait)

    def rtl(self, wait=True):
        """Come to the surface. It can't return home without knowing where it is."""
        return self._surface('surface', wait)

    def goto(self, *args, **kwargs):
        self._cannot('goto: it has no position')

    def follow(self, *args, **kwargs):
        self._cannot('follow: it has no position')


KINDS = {c.kind: c for c in (Copter, Plane, Vtol, Rover, Boat, Sub)}
