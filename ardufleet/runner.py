# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Flies a script: starts it in its own process, and holds the vehicles if anything goes wrong with it."""
import os
import secrets
import subprocess
import sys
import threading
import time
from multiprocessing.connection import Listener

from .errors import ArduFleetError
from .remote import Host


def fly(fleet, path, args=(), timeout=None, after='ask'):
    """Returns True if the script finished and nothing faulted."""
    path = os.path.abspath(path)
    fleet.log.copy(path)
    fleet.log.event('script', msg=f'starting {path}', args=list(args))
    why = None
    child = None
    try:
        child, host, output = _start(fleet, path, args)
        why = _watch(child, host, timeout)
    except KeyboardInterrupt:
        why = 'stopped with Ctrl-C'
    except Exception as e:
        why = f'could not run the script: {e!r}'
    # Vehicles first, tidying up second
    if why:
        fleet.log.event('script', msg=f'script failed: {why}')
        fleet.fault(None, ArduFleetError(f'script failed: {why}'))
    else:
        fleet.log.event('script', msg='script finished')
    if child and child.poll() is None:
        child.kill()
    if child:
        output.join(2)
    ok = not why and not fleet.fault_reason
    if fleet.fault_reason:
        _wait_for_holds(fleet)
    _finish(fleet, after)
    return ok


def _start(fleet, path, args):
    key = secrets.token_bytes(32)
    listener = Listener(('127.0.0.1', 0), authkey=key)
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = {**os.environ, 'ARDUFLEET_KEY': key.hex(), 'PYTHONIOENCODING': 'utf-8',
           'PYTHONPATH': os.pathsep.join(filter(None, [root, os.environ.get('PYTHONPATH')]))}
    # Its own process group, so Ctrl-C reaches ArduFleet and not the script
    own_group = {'creationflags': subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == 'nt' \
        else {'start_new_session': True}
    child = subprocess.Popen([sys.executable, '-u', '-m', 'ardufleet.child', str(listener.address[1]), path, *args],
                             env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, encoding='utf-8', errors='replace', **own_group)

    def pump():
        for line in child.stdout:
            fleet.log.event('script_output', msg=line.rstrip())
    output = threading.Thread(target=pump, daemon=True)
    output.start()

    box = {}
    waiter = threading.Thread(target=lambda: box.update(conn=listener.accept()), daemon=True)
    waiter.start()
    while waiter.is_alive() and child.poll() is None:
        waiter.join(0.1)
    if 'conn' not in box:
        raise RuntimeError(f'script process stopped at once (code {child.poll()})')
    return child, Host(fleet, box['conn']), output


def _watch(child, host, timeout):
    """Why the script failed, or None if it finished properly"""
    end = time.monotonic() + timeout if timeout else None
    while child.poll() is None:
        if end and time.monotonic() > end:
            return f'still running after {timeout} s'
        time.sleep(0.1)
    if host.ended is None:
        return f'script process died (code {child.returncode})'
    return host.ended.get('why') if host.ended['end'] == 'error' else None


def _wait_for_holds(fleet):
    print('\nHolding vehicles. Ctrl-C again to stop waiting.', flush=True)
    try:
        for v in fleet._mine():
            while v.busy and v.armed:
                time.sleep(0.1)
    except KeyboardInterrupt:
        pass


def _finish(fleet, after):
    """Sum up, and don't walk away from anything that's still live"""
    if fleet.errors:
        print('\nErrors:')
        for e in fleet.errors:
            print(f'  [{e.sysid}] {e}')
    while True:
        live = [v for v in fleet.vehicles.values() if v.engaged and v.armed]
        if not live:
            return
        print('\nStill armed:')
        for v in live:
            where = f'{v.alt:.0f} m up' if v.airborne else 'on the surface'
            print(f'  {v.kind} {v.sysid}: {v.mode}, {where}' + ('' if v.in_control else ' (NOT under ArduFleet control)'))
        choice = after
        if after == 'ask':
            if not sys.stdin or not sys.stdin.isatty():
                return
            try:
                choice = {'r': 'rtl', 'l': 'land', 'h': 'hold', 'q': 'leave'}.get(
                    input('[r] return all home   [l] land all   [h] hold all   [q] leave as they are: ').strip().lower())
            except (KeyboardInterrupt, EOFError):
                choice = 'leave'
        if choice == 'leave':
            fleet.log.event('fleet', msg='left as they are: ' + ', '.join(map(repr, live)))
            return
        if choice:
            try:
                getattr(fleet, choice)()
            except KeyboardInterrupt:
                print('stopped waiting')
            except ArduFleetError as e:
                print(e)
        if after != 'ask':
            return
