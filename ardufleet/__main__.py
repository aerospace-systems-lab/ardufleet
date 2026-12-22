# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""python -m ardufleet fly|watch|list|log, or with nothing after it, a menu (what ArduFleet.bat runs)"""
import argparse
import ast
import os
import sys
import time

from .errors import ArduFleetError

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONN = os.environ.get('ARDUFLEET_CONN', 'tcp:127.0.0.1:16000')
# Seconds of silence before a vehicle is dropped from the roster. Empty: keep it, tagged dormant.
DEFAULT_FORGET = os.environ.get('ARDUFLEET_FORGET', '')
# Seconds between status tables in the menu and in watch. 0: none.
DEFAULT_STATUS = os.environ.get('ARDUFLEET_STATUS', '10')


def _seconds(text, name):
    try:
        return float(text) if str(text).strip() else None
    except ValueError:
        raise ArduFleetError(f'{name} must be a number of seconds, not {text!r}') from None


def main():
    if len(sys.argv) == 1:
        return menu()
    p = argparse.ArgumentParser(prog='ardufleet', description='Simple scripts for mixed ArduPilot fleets')
    sub = p.add_subparsers(dest='do', required=True)
    link = argparse.ArgumentParser(add_help=False)
    link.add_argument('--conn', default=DEFAULT_CONN, help='router address (default %(default)s)')
    link.add_argument('--sysid', type=int, default=254, help="ArduFleet's own system ID (default %(default)s)")
    link.add_argument('--forget', default=DEFAULT_FORGET, metavar='S',
                      help='drop a vehicle after S seconds of silence (default: keep it, tagged dormant)')

    f = sub.add_parser('fly', parents=[link], help='run a script')
    f.add_argument('script')
    f.add_argument('args', nargs='*', help='passed to the script as sys.argv')
    f.add_argument('--yes', action='store_true', help="don't ask before starting")
    f.add_argument('--timeout', type=float, help='hold everything if the script runs longer than this (s)')
    f.add_argument('--after', choices=['ask', 'leave', 'hold', 'rtl', 'land'], default='ask',
                   help='what to do with vehicles still armed at the end')
    f.add_argument('--logs', default='logs', help='log folder (default %(default)s)')

    sub.add_parser('list', parents=[link], help='show the vehicles on the network')
    w = sub.add_parser('watch', parents=[link], help='track and log every vehicle until Ctrl-C, commanding nothing')
    w.add_argument('--status', default=DEFAULT_STATUS, metavar='S', help='status table every S seconds (default %(default)s)')
    w.add_argument('--logs', default='logs', help='log folder (default %(default)s)')

    g = sub.add_parser('log', help="print a run's timeline")
    g.add_argument('folder')
    g.add_argument('--id', type=int, help='one vehicle only')
    g.add_argument('--all', action='store_true', help='include the twice-a-second state lines')
    a = p.parse_args()

    if a.do == 'log':
        from .recorder import show
        return show(a.folder, a.id, a.all)

    from .recorder import SESSION_SHOWN, Recorder
    from .network import Network
    forget = _seconds(a.forget, '--forget')
    if a.do == 'list':
        net = Network(a.conn, a.sysid, Recorder(echo=False), forget)
        time.sleep(3)
        print(net.table())
        return net.close()
    if a.do == 'watch':
        log = Recorder(a.logs, 'watch', shown=SESSION_SHOWN)
        net = Network(a.conn, a.sysid, log, forget, _seconds(a.status, '--status') or 0, must_connect=False)
        print(f'Watching. Log: {log.path}   Ctrl-C to stop.')
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print('\nstopped')
        finally:
            net.close()
            log.close()
        return 0

    log = Recorder(a.logs, os.path.splitext(os.path.basename(a.script))[0])
    net = Network(a.conn, a.sysid, log, forget)
    try:
        return fly_script(net, a.script, a.args, a.yes, a.timeout, a.after, a.logs, log)
    finally:
        net.close()
        log.close()


def fly_script(net, script, args, yes=False, timeout=None, after='ask', logs='logs', log=None):
    """Fly one script on a network view that's already running. Gives the script its own log folder,
    unless `log` is the network's own (as with `ardufleet fly`)."""
    from .fleet import Fleet
    from .recorder import Recorder
    from .runner import fly
    if not os.path.isfile(script):
        raise ArduFleetError(f'no such script: {script}')
    own = log is None
    if own:
        log = Recorder(logs, os.path.splitext(os.path.basename(script))[0])
    fleet = Fleet(log=log, network=net)
    try:
        if not net.ids():
            time.sleep(2)               # just started: give the vehicles a moment to be heard
        print('\n' + net.table())
        if not yes and input(f'\n{script} may arm these. Propellers can start without warning.\n'
                             'Everyone clear? Type FLY to start: ').strip() != 'FLY':
            print('Not started.')
            return 1
        ok = fly(fleet, script, args, timeout, after)
        print(f"\n{'OK' if ok else 'FAILED'}. Log: {log.path}")
        return 0 if ok else 1
    finally:
        fleet.close()
        if own:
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


def options(net, last_log, show):
    """The mission options, asked with the status tables paused. Returns the latest mission log folder."""
    found = missions()
    print('\nMissions:')
    for n, (name, _, doc) in enumerate(found, 1):
        print(f'  {n:2}  {name:<14} {doc}')
    pick = input('\nNumber to fly, L for the last mission log, Enter to go back: ').strip().lower()
    if pick == 'l':
        if last_log:
            show(last_log)
        else:
            print('Nothing flown yet in this window.')
        return last_log
    if not pick.isdigit() or not 1 <= int(pick) <= len(found):
        return last_log
    name, path, doc = found[int(pick) - 1]
    args = input(f'Arguments for {name} (usually vehicle IDs, see "Usage" above), Enter for none: ').split()
    before = set(os.listdir('logs'))
    try:
        fly_script(net, path, args)
    except ArduFleetError as e:
        print(f'\nardufleet: {e}')
    except KeyboardInterrupt:
        print('\nstopped')
    except Exception as e:              # the menu, its roster and its session log outlive any mission
        net.log.event('warning', msg=f'mission ended with an internal error: {e!r}')
        print(f'\nThe mission ended with an internal error: {e!r}. Back to the menu; details in the session log.')
        import traceback
        net.log.event('warning', msg=traceback.format_exc())
    new = sorted(set(os.listdir('logs')) - before)
    return os.path.join('logs', new[-1]) if new else last_log


def menu():
    """
    For double-clicking. Tracks and logs every vehicle from launch until Q or Ctrl-C, and flies missions
    picked from the list on the same roster. While it's idle a status table prints every ARDUFLEET_STATUS
    seconds; O opens the mission options, and the tables pause until it's back, so no question scrolls away.
    """
    from .recorder import SESSION_SHOWN, Recorder, show
    from .network import Network
    os.chdir(HERE)
    forget = _seconds(DEFAULT_FORGET, 'ARDUFLEET_FORGET')
    session = Recorder('logs', 'session', shown=SESSION_SHOWN)
    net = Network(DEFAULT_CONN, 254, session, forget, _seconds(DEFAULT_STATUS, 'ARDUFLEET_STATUS') or 0,
                    must_connect=False)
    keep = 'kept, tagged dormant' if forget is None else f'dropped after {forget:g} s'
    print(f'=== ArduFleet ===   router {DEFAULT_CONN}   (set CONN in ArduFleet.bat to change)\n'
          f'Quiet vehicles are {keep}. Session log: {session.path}')
    net.status_hint = 'Type O and Enter for mission options, Enter for the table now, Q to quit.'
    last_log = None
    try:
        time.sleep(2)
        net.resume_status()
        while True:
            pick = input().strip().lower()      # the question is the hint under each table
            if pick == 'q':
                return 0
            if pick != 'o':
                net.resume_status()
                continue
            net.pause_status()
            try:
                last_log = options(net, last_log, show)
            finally:
                net.resume_status()
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
        return 0
    finally:
        net.close()
        session.close()
        print(f'Session log: {session.path}')


try:
    sys.exit(main())
except ArduFleetError as e:
    sys.exit(f'ardufleet: {e}')
except KeyboardInterrupt:
    sys.exit('stopped')
