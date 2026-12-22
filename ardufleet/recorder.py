# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
The flight log: one folder per run, written as it happens so a crash loses nothing. The menu also keeps a
session log from launch to quit, and each mission's rows go into both.

    events.jsonl   one JSON object per line: every script call, command attempt, ACK, confirmation,
                   mode change, vehicle text and error, plus a 'state' line per vehicle twice a second
    script.py      a copy of the script that was flown

It's for finding out why a script or its messages went wrong, not for vehicle health: there is no
IMU or other fast data (the autopilot's own .bin log has that).
"""
import json
import os
import shutil
import threading
import time
from datetime import datetime, timezone

# Events also printed on the console (everything goes to the file)
SHOWN = {'fleet', 'op_start', 'op_done', 'op_error', 'confirmed', 'retry', 'refused', 'mode', 'armed', 'fault',
         'warning', 'text', 'link', 'script', 'joined', 'lost', 'back', 'script_output', 'dormant', 'awake',
         'forgotten', 'identified'}
# Printed while no mission is running: arrivals and departures, not every mode change
SESSION_SHOWN = {'link', 'joined', 'identified', 'dormant', 'awake', 'forgotten', 'warning'}
PRINT_LOCK = threading.Lock()       # one line at a time on the console, from any thread


class Recorder:
    def __init__(self, folder=None, name='run', echo=True, shown=None):
        self.shown = set(SHOWN if shown is None else shown) if echo else set()
        self.mirrors = []               # other recorders that get a copy of every row
        self._lock = threading.Lock()
        self._file = None
        self.path = None
        if folder:
            base = os.path.join(folder, time.strftime('%Y-%m-%d_%H%M%S_') + name)
            self.path, n = base, 1
            while os.path.exists(self.path):
                n += 1
                self.path = f'{base}_{n}'
            os.makedirs(self.path)
            self._file = open(os.path.join(self.path, 'events.jsonl'), 'a', encoding='utf-8')

    @property
    def echo(self):
        return bool(self.shown)

    def attach(self, other):
        """Copy every row to another recorder too, in both directions, until detach()"""
        if other is not self and other not in self.mirrors:
            self.mirrors.append(other)
            other.mirrors.append(self)

    def detach(self, other):
        for a, b in ((self, other), (other, self)):
            if b in a.mirrors:
                a.mirrors.remove(b)

    def copy(self, path):
        if self.path:
            shutil.copy(path, os.path.join(self.path, 'script.py'))

    def event(self, kind, sysid=None, /, **fields):
        now = time.time()
        row = {'t': round(now, 3), 'utc': datetime.fromtimestamp(now, timezone.utc).isoformat(timespec='milliseconds'),
               'kind': kind}
        if sysid is not None:
            row['id'] = sysid
        row.update((k if k not in row else k + '_', v) for k, v in fields.items())
        line = json.dumps(row, default=str) + '\n'
        mirrors = list(self.mirrors)
        for r in [self] + mirrors:
            r._write(line)
        if any(kind in r.shown for r in [self] + mirrors):     # printed once, however many logs it's in
            with PRINT_LOCK:
                print(render(row), flush=True)

    def _write(self, line):
        with self._lock:
            if self._file:
                self._file.write(line)
                self._file.flush()

    def close(self):
        with self._lock:
            if self._file:
                self._file.close()
                self._file = None


def render(row):
    """One log row as a readable line"""
    skip = {'t', 'utc', 'kind', 'id', 'msg'}
    who = f"[{row['id']}]" if 'id' in row else '[--]'
    extra = ' '.join(f'{k}={v}' for k, v in row.items() if k not in skip and v is not None)
    clock = time.strftime('%H:%M:%S', time.localtime(row['t'])) + f".{int(row['t'] * 10) % 10}"
    return f"{clock} {who:5} {row['kind']:<10} {row.get('msg', '')}{'  ' if extra and 'msg' in row else ''}{extra}"


def show(folder, sysid=None, everything=False):
    """Print a run's timeline. `everything` includes the twice-a-second state lines."""
    path = os.path.join(folder, 'events.jsonl') if os.path.isdir(folder) else folder
    with open(path, encoding='utf-8') as f:
        for line in f:
            try:
                row = json.loads(line)
            except ValueError:
                continue        # half-written last line
            if row['kind'] == 'state' and not everything:
                continue
            if sysid is not None and row.get('id') not in (sysid, None):
                continue
            print(render(row))
