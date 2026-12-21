# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""A copter hovers over a rover or boat and follows it.   Usage: follow_me.py <copter id> <rover/boat id>"""
import sys

from ardufleet import offset


def main(fleet):
    drone, rover = (fleet.vehicle(int(x)) for x in sys.argv[1:3])
    fleet.arm()                 # waits for both: no point flying if the rover has no GPS
    drone.takeoff(20)
    drone.goto(rover.lat, rover.lon, alt=20, speed=5)

    # The rover drives while the copter follows
    follow = drone.follow(rover, alt=20, seconds=40, wait=False)
    rover.goto(*offset(rover.lat, rover.lon, north=40), speed=3)
    rover.goto(*offset(rover.lat, rover.lon, east=40), speed=3)
    fleet.wait(follow)

    print(f'copter ended {drone.distance_to(rover):.1f} m from the rover')
    rover.disarm()
    drone.rtl()
