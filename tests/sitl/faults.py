# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
Things going wrong, on SITL. Not a mission: run it directly, one case at a time.
    python tests/sitl/faults.py <case> <router> <copter id> [other id]
Cases: lossy, pilot, neighbour, router
"""
import os
import random
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import ardufleet                                          # noqa: E402
from ardufleet import FleetHeld, LostControl, VehicleError, offset       # noqa: E402
from pymavlink import mavutil                           # noqa: E402


def lossy(fleet, a, b):
    """40% of everything lost, both ways: arm, takeoff and goto still work. At 80%, RTL still gets through"""
    loss = 0.4
    send, hear = fleet.link.send, fleet.link.on_message
    fleet.link.send = lambda fn: send(fn) if random.random() > loss else True
    fleet.link.on_message = lambda m: hear(m) if random.random() > loss else None
    a.arm()
    a.takeoff(10)
    a.goto(*offset(a.lat, a.lon, north=20), alt=10, speed=5)
    loss = 0.8
    t = time.time()
    task = a.rtl(wait=False)
    while a.mode != 'RTL':
        assert time.time() - t < 40, 'RTL took too long'
        time.sleep(0.05)
    print(f'RTL seen after {time.time() - t:.1f} s with 80% loss each way')
    loss = 0
    task.wait()


def pilot(fleet, a, b):
    """A pilot changes mode mid-move: script gets an error, and the copter is left alone, even by hold"""
    a.arm()
    a.takeoff(12)
    gcs = mavutil.mavlink_connection(sys.argv[2], source_system=248, source_component=190)
    threading.Timer(3, lambda: gcs.mav.set_mode_send(a.sysid, 1, 2)).start()       # ALT_HOLD
    try:
        a.goto(*offset(a.lat, a.lon, north=80), alt=12, speed=5)
        raise AssertionError('no error')
    except LostControl as e:
        print('script saw:', e)
    try:
        a.hold()
        raise AssertionError('hold should have been refused')
    except LostControl:
        pass
    assert a.mode == 'ALT_HOLD' and not a.in_control, a.mode
    a.take_control()
    a.land()


def neighbour(fleet, a, b):
    """One vehicle's command fails while the other is moving: both hold, and both stay up"""
    fleet.wait(a.arm(wait=False), b.arm(wait=False))
    tasks = [a.takeoff(12, wait=False), b.takeoff(16, wait=False)]
    fleet.wait(*tasks)
    moving = a.goto(*offset(a.lat, a.lon, north=150), alt=12, speed=8, wait=False)
    time.sleep(3)
    t = time.time()
    try:
        b.goto(b.lat + 1, b.lon, alt=16)            # 111 km away
        raise AssertionError('no error')
    except VehicleError as e:
        print('script saw:', e)
    while a.speed > 0.7:
        assert time.time() - t < 12, a.speed
        time.sleep(0.05)
    print(f'other copter stopped {time.time() - t:.1f} s later')
    assert moving.done and a.airborne and b.airborne
    assert 'limit' in str(b.last_error) and a.last_error is None
    try:
        a.goto(a.lat, a.lon)
        raise AssertionError('should be held')
    except FleetHeld as e:
        print('next command:', e)
    fleet.clear_faults()
    fleet.land()


def router(fleet, a, b):
    """The link drops for 8 s mid-move, then returns: fault, then the hold gets through by itself"""
    a.arm()
    a.takeoff(12)
    a.goto(*offset(a.lat, a.lon, north=200), alt=12, speed=5, wait=False)
    time.sleep(2)
    proxy.kill()
    time.sleep(8)
    assert 'lost contact' in str(a.last_error), a.last_error
    t = time.time()
    start_proxy()
    while a.busy or a.tel.age(a.tel.t_any) > 1 or a.speed > 0.7:
        assert time.time() - t < 25, (a.busy, a.speed)
        time.sleep(0.05)
    print(f'holding {time.time() - t:.1f} s after the link came back')
    assert a.airborne and a.mode == 'GUIDED'
    fleet.clear_faults()
    a.land()


def start_proxy():
    """A second router in front of the real one, so it can be killed"""
    global proxy
    proxy = subprocess.Popen([os.environ['MAVP2P'], '--hb-systemid=123', '--streamreq-disable',
                              sys.argv[2].replace('tcp:', 'tcpc:'), 'tcps:127.0.0.1:26100'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1)


if __name__ == '__main__':
    case = globals()[sys.argv[1]]
    address = sys.argv[2]
    if case is router:
        start_proxy()
        address = 'tcp:127.0.0.1:26100'
    f = ardufleet.connect(address, sysid=int(os.environ.get('GCS', 247)), log_folder=os.environ.get('LOGS', 'logs'))
    try:
        v = [f.vehicle(int(x)) for x in sys.argv[3:]] + [None]
        for x in v[:-1]:
            x.wait_ready(60)
        case(f, v[0], v[1])
        print('PASS', case.__name__)
    finally:
        if case is router:
            proxy.kill()
        os._exit(0 if sys.exc_info()[0] is None else print(repr(sys.exc_info()[1])) or 1)
