# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
ArduFleet: simple scripts for mixed fleets of ArduPilot vehicles.

    def main(fleet):
        drone = fleet.vehicle(20)
        fleet.arm()
        drone.takeoff(20)
        drone.goto(52.8165, -4.1240, speed=5)
        drone.land()

Fly it with:  python -m ardufleet fly my_script.py
"""
from .errors import *           # noqa: F401,F403
from .geo import distance, offset       # noqa: F401


def connect(address='tcp:127.0.0.1:16000', sysid=254, log_folder='logs', **limits):
    """
    Use ArduFleet directly, for trying things at a Python prompt. There's no sandbox here: if your Python
    session dies, nothing is left to hold the vehicles. Use `python -m ardufleet fly` for scripts.
    """
    from .fleet import Fleet, Limits
    from .recorder import Recorder
    return Fleet(address, sysid, Recorder(log_folder, 'interactive'), Limits(**limits))
