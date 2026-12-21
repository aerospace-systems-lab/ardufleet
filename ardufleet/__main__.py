# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""python -m ardufleet fly|list|log, or with nothing after it, a menu (what ArduFleet.bat runs)"""
import argparse
import ast
import os
import sys
import time

from .errors import ArduFleetError

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONN = os.environ.get('ARDUFLEET_CONN', 'tcp:127.0.0.1:16000')


def main():
    if len(sys.argv) == 1:
        return menu()
    p = argparse.ArgumentParser(prog='ardufleet', description='Simple scripts for mixed ArduPilot fleets')
    sub = p.add_subparsers(dest='do', required=True)
    link = argparse.ArgumentParser(add_help=False)
    link.add_argument('--conn', default=DEFAULT_CONN, help='router address (default %(default)s)')
    link.add_argument('--sysid', type=int, default=254, help="ArduFleet's own system ID (default %(default)s)")

    f = sub.add_parser('fly', parents=[link], help='run a script')
    f.add_argument('script')
    f.add_argument('args', nargs='*', help='passed to the script as sys.argv')
    f.add_argument('--yes', action='store_true', help="don't ask before starting")
    f.add_argument('--timeout', type=float, help='hold everything if the script runs longer than this (s)')
    f.add_argument('--after', choices=['ask', 'leave', 'hold', 'rtl', 'land'], default='ask',
                   help='what to do with vehicles still armed at the end')
    f.add_argument('--logs', default='logs', help='log folder (default %(default)s)')

    sub.add_parser('list', parents=[link], help='show the vehicles on the network')

    g = sub.add_parser('log', help="print a run's timeline")
    g.add_argument('folder')
    g.add_argument('--id', type=int, help='one vehicle only')
    g.add_argument('--all', action='store_true', help='include the twice-a-second state lines')
    a = p.parse_args()

    if a.do == 'log':
        from .recorder import show
        return show(a.folder, a.id, a.all)

    from .fleet import Fleet
    from .recorder import Recorder
    if a.do == 'list':
        fleet = Fleet(a.conn, a.sysid, Recorder(echo=False))
        time.sleep(3)
        print_vehicles(fleet)
        return fleet.close()

    return fly_script(a.conn, a.sysid, a.script, a.args, a.yes, a.timeout, a.after, a.logs)


def fly_script(conn, sysid, script, args, yes=False, timeout=None, after='ask', logs='logs'):
    from .fleet import Fleet
    from .recorder import Recorder
    from .runner import fly
    if not os.path.isfile(script):
        raise ArduFleetError(f'no such script: {script}')
    log = Recorder(logs, os.path.splitext(os.path.basename(script))[0])
    fleet = Fleet(conn, sysid, log)
    try:
        time.sleep(2)
        print_vehicles(fleet)
        if not yes and input(f'\n{script} may arm these. Propellers can start without warning.\n'
                             'Everyone clear? Type FLY to start: ').strip() != 'FLY':
            print('Not started.')
            return 1
        ok = fly(fleet, script, args, timeout, after)
        print(f"\n{'OK' if ok else 'FAILED'}. Log: {log.path}")
        return 0 if ok else 1
    finally:
        fleet.close()
        log.close()


def missions():
    """(name, path, first line of its docstring) for each script in missions/"""
    folder = os.path.join(HERE, 'missions')
    out = []
    for name in sorted(os.listdir(folder)):
        if name.endswith('.py') and not name.startswith('_'):
            path = os.path.join(folder, name)
            try:
                doc = ast.get_docstring(ast.parse(open(path, encoding='utf-8').read())) or ''
            except SyntaxError as e:
                doc = f'(has an error: {e})'
            out.append((name[:-3], path, doc.strip().splitlines()[0] if doc.strip() else ''))
    return out


def menu():
    """For double-clicking: pick a mission, give its arguments, fly. Loops until Q."""
    from .fleet import Fleet
    from .recorder import Recorder, show
    os.chdir(HERE)
    last_log = None
    while True:
        print(f'\n=== ArduFleet ===   router {DEFAULT_CONN}   (set CONN in ArduFleet.bat to change)')
        try:
            fleet = Fleet(DEFAULT_CONN, 254, Recorder(echo=False))
            time.sleep(3)
            print_vehicles(fleet)
            fleet.close()
        except ArduFleetError as e:
            print(f'\n{e}')
        found = missions()
        print('\nMissions:')
        for n, (name, _, doc) in enumerate(found, 1):
            print(f'  {n:2}  {name:<14} {doc}')
        pick = input('\nNumber to fly, Enter to look again, L for the last log, Q to quit: ').strip().lower()
        if pick == 'q':
            return 0
        if pick == 'l':
            if last_log:
                show(last_log)
            else:
                print('Nothing flown yet in this window.')
            continue
        if not pick.isdigit() or not 1 <= int(pick) <= len(found):
            continue
        name, path, doc = found[int(pick) - 1]
        args = input(f'Arguments for {name} (usually vehicle IDs, see "Usage" above), Enter for none: ').split()
        before = set(os.listdir('logs')) if os.path.isdir('logs') else set()
        try:
            fly_script(DEFAULT_CONN, 254, path, args)
        except ArduFleetError as e:
            print(f'\nardufleet: {e}')
        except KeyboardInterrupt:
            print('\nstopped')
        new = sorted(set(os.listdir('logs')) - before) if os.path.isdir('logs') else []
        last_log = os.path.join('logs', new[-1]) if new else last_log


def print_vehicles(fleet):
    ids = fleet.ids()
    print(f'\n{len(ids)} vehicle(s) heard:')
    for i in ids:
        s = fleet._heard[i].snapshot()
        print(f"  {i:3}  {s['mode'] or '?':<10} {'ARMED' if s['armed'] else 'disarmed':<9} "
              f"battery {s['battery']}%  GPS fix {s['gps_fix']}, {s['satellites']} sats  {s['lat']}, {s['lon']}")


try:
    sys.exit(main())
except ArduFleetError as e:
    sys.exit(f'ardufleet: {e}')
except KeyboardInterrupt:
    sys.exit('stopped')
