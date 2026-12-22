# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Runs one script inside the sandbox process. Started by runner.py, not by hand."""
import importlib.util
import os
import sys
import traceback
from multiprocessing.connection import Client

from .errors import ArduFleetError
from .remote import Pipe, RemoteFleet


def main():
    port, path = int(sys.argv[1]), sys.argv[2]
    pipe = Pipe(Client(('127.0.0.1', port), authkey=bytes.fromhex(os.environ.pop('ARDUFLEET_KEY'))))
    sys.path.insert(0, os.path.dirname(os.path.abspath(path)))
    sys.argv = sys.argv[2:]
    try:
        spec = importlib.util.spec_from_file_location('script', path)
        script = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(script)
        if not hasattr(script, 'main'):
            raise SystemExit('the script needs a function: def main(fleet):')
        script.main(RemoteFleet(pipe))
        end, code = {'end': 'ok'}, 0
    except SystemExit as e:
        code = 0 if e.code in (None, 0) else 1
        end = {'end': 'error' if code else 'ok', 'why': f'script exited: {e.code}'}
    except ArduFleetError as e:
        # Stopped by ArduFleet (a fault, a hold, a vehicle that isn't there): the reason is enough
        print(f'Mission stopped: {e}')
        end, code = {'end': 'error', 'why': f'{type(e).__name__}: {e}'}, 1
    except BaseException as e:
        traceback.print_exc()
        end, code = {'end': 'error', 'why': f'{type(e).__name__}: {e}'}, 1
    sys.stdout.flush()
    sys.stderr.flush()
    pipe.ask(None, None, **end)
    os._exit(code)


main()
