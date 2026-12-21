# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Scripts that die in the air. ArduFleet must hold the copter each time.   Usage: crash.py <id> raise|exit|hang|swallow"""
import os
import sys

from ardufleet import offset


def main(fleet):
    d = fleet.vehicle(int(sys.argv[1]))
    d.wait_ready(60)
    if not d.airborne:
        d.arm()
        d.takeoff(12)
    d.goto(*offset(d.lat, d.lon, north=100), alt=12, speed=8, wait=False)
    fleet.sleep(3)
    how = sys.argv[2]
    if how == 'raise':
        raise ValueError('bug in the script')
    if how == 'exit':
        os._exit(77)            # as if Python itself had crashed
    if how == 'hang':
        while True:
            pass
    if how == 'swallow':        # hides the error and finishes "normally"
        try:
            d.goto(d.lat, d.lon, alt=5000)
        except Exception:
            pass
