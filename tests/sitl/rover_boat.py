# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Rover and boat basics."""
import sys
from ardufleet import offset


def main(fleet):
    r, b = (fleet.vehicle(int(x)) for x in sys.argv[1:3])
    assert (r.kind, b.kind) == ('rover', 'boat'), (r.kind, b.kind)
    fleet.arm()
    ta = r.goto(*offset(r.lat, r.lon, north=30), speed=4, wait=False)
    tb = b.goto(*offset(b.lat, b.lon, north=30), speed=3, wait=False)
    fleet.wait(ta, tb)
    r.hold()
    b.hold()
    here = b.lat, b.lon
    fleet.sleep(6)
    assert (r.mode, b.mode) == ('HOLD', 'LOITER'), (r.mode, b.mode)
    assert b.distance_to(*here) < 8, b.distance_to(*here)
    fleet.rtl()
    r.disarm()
    b.disarm()
    print('PASS rover_boat')
