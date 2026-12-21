# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
The two halves of the script sandbox.

A script runs in its own process and has no MAVLink connection. Its `fleet` and vehicles are stand-ins
that pass each call to ArduFleet as JSON. So the script can raise, exit, hang or crash Python outright, and
ArduFleet is still there to hold the vehicles. It guards against accidents, not malicious code.
"""
import itertools
import json
import os
import threading

from .errors import BY_NAME, ArduFleetError

FLEET_CALLS = {'vehicle', 'ids', 'arm', 'hold', 'rtl', 'land', 'sleep', 'clear_faults', 'set_limits', 'wait'}
FLEET_READS = {'errors', 'fault_reason'}
VEHICLE_CALLS = {'arm', 'disarm', 'takeoff', 'land', 'rtl', 'hold', 'goto', 'follow', 'transition', 'wait_ready',
                 'problems', 'distance_to', 'take_control'}
VEHICLE_READS = {'lat', 'lon', 'alt', 'alt_msl', 'heading', 'speed', 'mode', 'armed', 'airborne', 'battery',
                 'voltage', 'home', 'state', 'errors', 'last_error', 'in_control', 'busy', 'target'}


# --- ArduFleet's side -------------------------------------------------------------------------------
class Host:
    def __init__(self, fleet, conn):
        self.fleet, self.conn = fleet, conn
        self.ended = None               # what the script said as it finished
        self._tasks, self._count = {}, itertools.count(1)
        self._lock = threading.Lock()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        while True:
            try:
                ask = json.loads(self.conn.recv_bytes())
            except (EOFError, OSError):
                return
            if 'end' in ask:
                self.ended = ask
                self._reply({'n': 0})
                return
            threading.Thread(target=self._answer, args=(ask,), daemon=True).start()

    def _answer(self, ask):
        try:
            value = self._do(ask)
            out = {'n': ask['n'], 'value': self._pack(value)}
        except Exception as e:
            out = {'n': ask['n'], 'error': pack_error(e)}
        self._reply(out)

    def _reply(self, out):
        try:
            with self._lock:
                self.conn.send_bytes(json.dumps(out).encode())
        except OSError:
            pass                        # script already gone

    def _do(self, ask):
        on, name = ask['on'], ask['name']
        if on == 'task':
            return self._tasks[ask['id']].wait(*ask['args']) if name == 'wait' else self._tasks[ask['id']].done
        target = self.fleet if on == 'fleet' else self.fleet.vehicles[ask['id']]
        calls, reads = (FLEET_CALLS, FLEET_READS) if on == 'fleet' else (VEHICLE_CALLS, VEHICLE_READS)
        if name in reads:
            return getattr(target, name)
        if name not in calls:
            raise ArduFleetError(f'no command called {name}')
        args = [self._unpack(a) for a in ask['args']]
        kwargs = {k: self._unpack(v) for k, v in ask['kwargs'].items()}
        if name not in ('sleep', 'ids', 'problems', 'distance_to', 'wait'):
            self.fleet.log.event('call', ask.get('id'), msg=f'{name}{tuple(args)}', **kwargs)
        return getattr(target, name)(*args, **kwargs)

    def _pack(self, v):
        if hasattr(v, 'sysid') and hasattr(v, 'kind'):
            return {'$vehicle': v.sysid, 'kind': v.kind}
        if hasattr(v, 'cancelled') and hasattr(v, 'wait'):
            n = next(self._count)
            self._tasks[n] = v
            return {'$task': n, 'name': v.name}
        if isinstance(v, Exception):
            return {'$error': pack_error(v)}
        if isinstance(v, (list, tuple)):
            return [self._pack(x) for x in v]
        return v

    def _unpack(self, v):
        if isinstance(v, dict) and '$vehicle' in v:
            return self.fleet.vehicles[v['$vehicle']]
        if isinstance(v, dict) and '$task' in v:
            return self._tasks[v['$task']]
        return v


def pack_error(e):
    kind = type(e).__name__ if type(e).__name__ in BY_NAME else None
    return {'type': kind, 'message': str(e) if kind else f'{type(e).__name__}: {e}',
            'sysid': getattr(e, 'sysid', None)}


def unpack_error(d):
    return BY_NAME.get(d['type'], ArduFleetError)(d['message'], d['sysid'])


# --- the script's side ----------------------------------------------------------------------------
class Pipe:
    def __init__(self, conn):
        self.conn = conn
        self._count, self._waiting, self._lock = itertools.count(1), {}, threading.Lock()
        threading.Thread(target=self._listen, daemon=True).start()

    def _listen(self):
        while True:
            try:
                reply = json.loads(self.conn.recv_bytes())
            except (EOFError, OSError):
                os._exit(3)             # ArduFleet has gone, so there's nothing left to script
            box = self._waiting.pop(reply['n'], None)
            if box:
                box['reply'] = reply
                box['ready'].set()

    def ask(self, on, name, sysid=None, args=(), kwargs=None, **extra):
        n = 0 if extra else next(self._count)
        box = self._waiting[n] = {'ready': threading.Event()}
        body = extra or {'n': n, 'on': on, 'name': name, 'id': sysid, 'args': [self._pack(a) for a in args],
                         'kwargs': {k: self._pack(v) for k, v in (kwargs or {}).items()}}
        with self._lock:
            self.conn.send_bytes(json.dumps(body).encode())
        while not box['ready'].wait(0.2):       # short waits keep Ctrl-C working
            pass
        reply = box['reply']
        if 'error' in reply:
            raise unpack_error(reply['error'])
        return self._unpack(reply.get('value'))

    @staticmethod
    def _pack(v):
        if isinstance(v, RemoteVehicle):
            return {'$vehicle': v.sysid}
        if isinstance(v, RemoteTask):
            return {'$task': v.id}
        return v

    def _unpack(self, v):
        if isinstance(v, list):
            return [self._unpack(x) for x in v]
        if isinstance(v, dict):
            if '$vehicle' in v:
                return RemoteVehicle(self, v['$vehicle'], v['kind'])
            if '$task' in v:
                return RemoteTask(self, v['$task'], v['name'])
            if '$error' in v:
                return unpack_error(v['$error'])
        return v


class _Remote:
    _on, _calls, _reads, sysid = '', (), (), None

    def __init__(self, pipe):
        self.__dict__['_pipe'] = pipe

    def __getattr__(self, name):
        if name in self._reads:
            return self._pipe.ask(self._on, name, self.sysid)
        if name in self._calls:
            return lambda *a, **k: self._pipe.ask(self._on, name, self.sysid, a, k)
        raise AttributeError(f'a {self._on} has no {name!r}. It has: {", ".join(sorted(self._calls | self._reads))}')

    def __setattr__(self, name, value):
        raise AttributeError(f"{name} can't be set from a script")


class RemoteFleet(_Remote):
    _on, _calls, _reads = 'fleet', FLEET_CALLS, FLEET_READS


class RemoteVehicle(_Remote):
    _on, _calls, _reads = 'vehicle', VEHICLE_CALLS, VEHICLE_READS

    def __init__(self, pipe, sysid, kind):
        self.__dict__.update(_pipe=pipe, sysid=sysid, kind=kind)

    def __repr__(self):
        return f'<{self.kind} {self.sysid}>'

    def __eq__(self, other):
        return isinstance(other, RemoteVehicle) and other.sysid == self.sysid

    def __hash__(self):
        return hash(self.sysid)


class RemoteTask:
    def __init__(self, pipe, id_, name):
        self._pipe, self.id, self.name = pipe, id_, name

    def wait(self, timeout=None):
        return self._pipe.ask('task', 'wait', self.id, [timeout])

    @property
    def done(self):
        return self._pipe.ask('task', 'done', self.id)
