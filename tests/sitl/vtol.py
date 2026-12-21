# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Quadplane: hold as a quad and as a plane, near and far goto, RTL. Needs Q_GUIDED_MODE = 1."""
import sys
from ardufleet import offset


def main(fleet):
    v = fleet.vehicle(int(sys.argv[1]))
    assert v.kind == 'vtol', v.kind
    v.wait_ready(90)
    lat, lon = v.lat, v.lon
    v.arm()
    v.takeoff(25)
    v.hold()
    fleet.sleep(6)
    # as a quad: stays put. QLOITER would have sunk, LOITER would have flown off
    assert abs(v.alt - 25) < 2 and v.mode == 'GUIDED' and v.distance_to(lat, lon) < 3, v.state

    def go(what, there):
        """How it flies there is ArduPilot's choice. It must end up hovering, and hold must keep it there."""
        states = set()
        t = v.goto(*there, alt=30, wait=False)
        while not t.done:
            states.add(v.state['vtol_state'])
            fleet.sleep(0.2)
        t.wait()
        fleet.sleep(5)
        v.hold()
        fleet.sleep(6)
        print(f'{what}: {"flew as a plane" if 4 in states else "stayed a quad"}, holds '
              f'{v.distance_to(*there):.1f} m away at {v.alt:.0f} m, {v.speed:.1f} m/s')
        assert v.mode == 'GUIDED' and v.distance_to(*there) < 10 and v.speed < 1.5, v.state

    go('near (50 m)', offset(lat, lon, north=50))
    go('far (400 m)', offset(lat, lon, north=400))

    v.transition('plane')
    v.hold()
    fleet.sleep(5)
    assert v.mode == 'LOITER' and v.speed > 8, v.state          # as a plane it circles
    v.rtl()                                                     # its own RTL: lands only if Q_RTL_MODE is set
    print('after RTL:', v.mode, 'armed' if v.armed else 'disarmed', f'{v.distance_to(lat, lon):.1f} m from home')
    if v.armed:
        v.land()
    assert not v.armed
    print('PASS vtol')
