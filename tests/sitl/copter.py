# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Copter basics. ID on the command line."""
import sys
from ardufleet import offset


def main(fleet):
    d = fleet.vehicle(int(sys.argv[1]))
    d.wait_ready(90)
    lat, lon = d.lat, d.lon
    d.arm()
    d.takeoff(15)
    a = offset(lat, lon, north=40)
    d.goto(*a, alt=15, speed=8)
    assert d.distance_to(*a) < 3, d.distance_to(*a)

    # hold in the middle of a move, stick at the bottom: must stop and stay up
    t = d.goto(*offset(lat, lon, north=-60), alt=15, speed=8, wait=False)
    fleet.sleep(4)
    d.hold()
    height, here = d.alt, (d.lat, d.lon)
    fleet.sleep(5)
    assert t.done and d.mode == 'GUIDED', d.mode
    assert abs(d.alt - height) < 1 and d.distance_to(*here) < 1.5, (height, d.alt, d.distance_to(*here))
    d.hold('loiter')
    fleet.sleep(3)
    assert abs(d.alt - height) < 1.5, (height, d.alt)
    d.rtl()
    assert not d.armed
    print('PASS copter')
