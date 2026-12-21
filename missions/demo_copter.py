# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""One copter flies a 30 m square and lands where it started.   Usage: demo_copter.py <id>"""
import sys

from ardufleet import offset


def main(fleet):
    drone = fleet.vehicle(int(sys.argv[1]))
    drone.wait_ready()
    home = drone.lat, drone.lon

    drone.arm()
    drone.takeoff(15)
    for north, east in [(30, 0), (30, 30), (0, 30), (0, 0)]:
        drone.goto(*offset(*home, north, east), alt=15, speed=5)
    drone.land()
