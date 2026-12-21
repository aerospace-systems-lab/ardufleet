# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Fixed wing: low takeoff, circle at 20 m, hold during the climb-out, goto, hold, RTL, land."""
import sys
import time
from ardufleet import offset


def main(fleet):
    p = fleet.vehicle(int(sys.argv[1]))
    assert p.kind == 'plane', p.kind
    p.wait_ready(90)
    lat, lon = p.lat, p.lon
    p.arm()

    # hold while it's still low: must climb straight ahead to 20 m before it circles
    p.takeoff(60, wait=False)
    while p.alt < 6:
        time.sleep(0.05)
    heading, t = p.heading, p.hold(wait=False)
    while p.mode == 'TAKEOFF':
        turned = abs((p.heading - heading + 180) % 360 - 180)
        assert turned < 25, f'turned {turned:.0f} degrees at {p.alt:.0f} m'
        time.sleep(0.05)
    print(f'circled from {p.alt:.0f} m')
    assert p.mode == 'LOITER' and p.alt > 18, (p.mode, p.alt)
    t.wait()

    p.goto(*offset(lat, lon, north=300, east=100), alt=20)
    lowest = 99
    for _ in range(100):
        lowest = min(lowest, p.alt)
        fleet.sleep(0.2)
    print(f'circling at 20 m, lowest {lowest:.0f} m')
    assert lowest > 10, lowest
    p.goto(*offset(lat, lon, north=300, east=100), alt=70)
    p.hold()
    fleet.sleep(5)
    assert p.mode == 'LOITER' and p.alt > 50, (p.mode, p.alt)
    p.rtl()
    assert p.mode == 'RTL', p.mode
    p.land()
    assert not p.armed
    print('PASS plane')
