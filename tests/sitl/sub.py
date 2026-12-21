# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Sub: arms without GPS checks, holds its depth, surfaces, refuses goto."""
import sys
from ardufleet import VehicleError


def main(fleet):
    s = fleet.vehicle(int(sys.argv[1]))
    assert s.kind == 'sub', s.kind
    fleet.arm(s)
    print('armed, depth', s.alt)
    s.hold()
    fleet.sleep(8)
    print('after 8 s:', s.mode, 'armed' if s.armed else 'disarmed', 'depth', s.alt)
    assert s.mode == 'ALT_HOLD', s.mode
    s.rtl()
    print('surfaced:', s.mode, 'depth', s.alt)
    try:
        s.goto(s.lat or 0, s.lon or 0)
        raise AssertionError('goto should fail')
    except VehicleError as e:
        print('goto:', e)
    fleet.clear_faults()
    s.disarm()
    assert not s.armed
    print('PASS sub')
