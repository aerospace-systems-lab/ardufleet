# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Every vehicle the router hears moves the same way, then stops and goes home.   Usage: demo_fleet.py [ids...]
Subs arm and hold their depth, as they have no position. Copters and VTOLs get their own heights. Vehicles must start well apart: nothing here avoids collisions.
"""
import sys

from ardufleet import offset


def main(fleet):
    fleet.sleep(3)                              # time to hear everyone
    team = [fleet.vehicle(i) for i in ([int(x) for x in sys.argv[1:]] or fleet.ids())]
    for v in team:
        print(v.kind, v.sysid)
    fleet.arm()                                 # nobody arms until everybody is ready

    movers = [v for v in team if v.kind != 'sub']
    start = {v.sysid: (v.lat, v.lon) for v in movers}
    fliers = [v for v in team if v.kind in ('copter', 'plane', 'vtol')]
    height = {v.sysid: 30 + 5 * n for n, v in enumerate(fliers)}
    fleet.wait(*[v.takeoff(height[v.sysid], wait=False) for v in fliers])

    fleet.wait(*[v.goto(*offset(*start[v.sysid], north=100), alt=height.get(v.sysid), wait=False) for v in movers])
    fleet.hold()
    print('all holding:', ', '.join(f'{v.kind} {v.sysid} {v.mode}' for v in team))
    fleet.sleep(5)
    fleet.rtl()
    for v in movers:
        print(f'{v.kind} {v.sysid} ended {v.distance_to(*start[v.sysid]):.1f} m from its start, '
              f'{"still armed" if v.armed else "disarmed"}')
