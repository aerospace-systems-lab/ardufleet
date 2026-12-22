# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Checks that need no vehicles or router.   Run: python -m unittest tests.test_offline"""
import json
import os
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ardufleet import geo, remote                                             # noqa: E402
from ardufleet import errors                                                  # noqa: E402
from ardufleet.fleet import Fleet                                             # noqa: E402
from ardufleet.recorder import Recorder                                       # noqa: E402
from ardufleet.vehicle import Boat, Copter, Plane, Rover, Vtol                # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as m                       # noqa: E402


class FakeVehicle:
    """Answers like an autopilot. `deaf` drops commands, `refuse` rejects a mode number."""

    def __init__(self, fleet, sysid=20, mav_type=2, mode=4):
        self.fleet, self.sysid, self.type, self.mode = fleet, sysid, mav_type, mode
        self.armed, self.landed, self.alt = True, 2, 10.0
        self.deaf, self.refuse, self.sent, self.stick = 0, set(), [], 1000
        self.lat, self.lon = 52.0, -4.0
        self.out = m.MAVLink(None, srcSystem=sysid, srcComponent=1)
        self.stop = False
        self.quiet = False
        self.becomes = {}           # mode -> the mode it switches to by itself, before its next heartbeat
        self.vtol = 3 if 19 <= mav_type <= 25 else 0     # VTOLs hover; others say undefined, as ArduPilot does

    def hear(self, msg):
        msg.pack(self.out)
        with self.fleet._decoder_lock:      # the fake vehicles share one decoder, from several threads
            decoded = self.fleet._decoder.parse_char(msg.get_msgbuf())
        self.fleet.net.roster.feed(decoded)

    def tell(self):
        self.hear(m.MAVLink_heartbeat_message(self.type, 3, 81 | (128 if self.armed else 0), self.mode, 4, 3))
        self.hear(m.MAVLink_global_position_int_message(0, int(self.lat * 1e7), int(self.lon * 1e7), 60000,
                                                        int(self.alt * 1000), 0, 0, 0, 0))
        self.hear(m.MAVLink_extended_sys_state_message(self.vtol, self.landed))
        self.hear(m.MAVLink_gps_raw_int_message(0, 3, 520000000, -40000000, 0, 90, 90, 0, 0, 12))
        self.hear(m.MAVLink_rc_channels_message(0, 8, *([1500, 1500, self.stick] + [1500] * 15), 0))

    def receive(self, msg):
        t = msg.get_type()
        if t == 'HEARTBEAT' or getattr(msg, 'target_system', None) != self.sysid:
            return
        self.sent.append(msg)
        if self.deaf:
            self.deaf -= 1
            return
        mode = None
        if t == 'SET_MODE':
            mode, cmd = msg.custom_mode, 11
        elif t == 'COMMAND_LONG':
            cmd = msg.command
            if cmd == m.MAV_CMD_DO_SET_MODE:
                mode = int(msg.param2)
            elif cmd == m.MAV_CMD_COMPONENT_ARM_DISARM:
                if not msg.param1 and self.landed == 2:
                    self.hear(m.MAVLink_command_ack_message(cmd, m.MAV_RESULT_FAILED))
                    return
                self.armed = bool(msg.param1)
        else:
            return
        ok = mode not in self.refuse
        if mode is not None and ok:
            self.mode = self.becomes.get(mode, mode)
        self.hear(m.MAVLink_command_ack_message(cmd, 0 if ok else m.MAV_RESULT_FAILED))

    def run(self):
        while not self.stop:
            if not self.quiet:
                self.tell()
            time.sleep(0.1)


class FakeLink:
    def __init__(self, address, sysid, on_message, log, must_connect=True, also=None):
        self.address, self.sysid, self.vehicles, self.up = address, sysid, [], True
        self.heard, self.status = True, 'up'
        self.mav = m.MAVLink(self, srcSystem=sysid, srcComponent=190)
        self.rx = m.MAVLink(None)

    def write(self, data):
        msg = self.rx.parse_char(data)
        for v in self.vehicles:
            v.receive(msg)

    def send(self, fn):
        fn(self.mav)
        return True

    def close(self):
        pass


class Offline(unittest.TestCase):
    def setUp(self):
        patch = mock.patch('ardufleet.network.Link', FakeLink)
        patch.start()
        self.addCleanup(patch.stop)
        self.fleet = Fleet(log=Recorder(echo=False))
        self.fleet._decoder = m.MAVLink(None)
        self.fleet._decoder_lock = threading.Lock()
        self.fleet.param = lambda tel, name, tries=3: tel.params.get(name)
        self.addCleanup(self.fleet.close)

    def add(self, sysid=20, **k):
        fake = FakeVehicle(self.fleet, sysid, **k)
        self.fleet.link.vehicles.append(fake)
        threading.Thread(target=fake.run, daemon=True).start()
        self.addCleanup(setattr, fake, 'stop', True)
        return fake, self.fleet.vehicle(sysid)

    def heard_only(self, sysid, armed=True, **k):
        """A vehicle on the network that the script never asks for"""
        fake = FakeVehicle(self.fleet, sysid, **k)
        fake.armed = armed
        self.fleet.link.vehicles.append(fake)
        threading.Thread(target=fake.run, daemon=True).start()
        self.addCleanup(setattr, fake, 'stop', True)
        return fake

    def modes_sent(self, fake):
        return [x.custom_mode if x.get_type() == 'SET_MODE' else int(x.param2) for x in fake.sent
                if x.get_type() == 'SET_MODE' or (x.get_type() == 'COMMAND_LONG' and x.command == 176)]

    def test_kinds(self):
        for n, (mav_type, cls) in enumerate([(2, Copter), (13, Copter), (14, Copter), (1, Plane), (20, Vtol),
                                             (10, Rover), (11, Boat)]):
            self.assertIs(type(self.add(50 + n, mav_type=mav_type)[1]), cls)

    def test_armed_in_any_mode(self):
        for mode in (0, 2, 4, 5, 6, 9):
            self.assertTrue(self.add(60 + mode, mode=mode)[1].armed)

    def test_emergency_gets_through_loss(self):
        fake, v = self.add()
        fake.deaf = 12
        v.rtl(wait=False)
        end = time.time() + 6
        while v.mode != 'RTL' and time.time() < end:
            time.sleep(0.02)
        self.assertEqual(v.mode, 'RTL')

    def test_emergency_beats_running_command(self):
        fake, v = self.add()
        t = v.goto(52.002, -4.0, alt=10, wait=False)
        time.sleep(0.4)
        v.land(wait=False)
        time.sleep(0.05)
        fake.sent.clear()
        time.sleep(1.5)
        self.assertTrue(t.done)
        self.assertIsInstance(t.error, errors.Interrupted)
        self.assertFalse([x for x in fake.sent if x.get_type() == 'SET_POSITION_TARGET_GLOBAL_INT'])

    def test_repeat_refused_after_a_lost_answer_is_not_an_error(self):
        (fake, v), = self.parked(2)
        fake.armed, fake.mode = True, 4
        time.sleep(0.3)
        hear, seen = fake.receive, []

        def takeoff(msg):
            if msg.get_type() == 'COMMAND_LONG' and msg.command == m.MAV_CMD_NAV_TAKEOFF:
                seen.append(msg)
                if len(seen) > 1:               # the first worked but its answer was lost
                    fake.hear(m.MAVLink_command_ack_message(msg.command, m.MAV_RESULT_FAILED))
                    threading.Timer(1.5, lambda: setattr(fake, 'alt', 3)).start()
                return
            hear(msg)
        fake.receive = takeoff
        t = v.takeoff(wait=False)
        time.sleep(5)
        self.assertIsNone(v.last_error)
        self.assertEqual(len(seen), 2)
        fake.landed, fake.alt = 2, 10
        t.wait(5)

    def test_arm_refused_in_a_landing_mode_tries_guided(self):
        (fake, v), = self.parked(2)
        fake.mode = 9                                   # LAND, and the pre-arm warning was lost
        hear = fake.receive

        def arm(msg):
            if msg.get_type() == 'COMMAND_LONG' and msg.command == m.MAV_CMD_COMPONENT_ARM_DISARM and fake.mode == 9:
                fake.hear(m.MAVLink_statustext_message(2, b'Arm: Land mode not armable'))
                fake.hear(m.MAVLink_command_ack_message(msg.command, m.MAV_RESULT_FAILED))
                return
            hear(msg)
        fake.receive = arm
        time.sleep(0.3)
        v.arm()
        self.assertTrue(v.armed)
        self.assertEqual(v.mode, 'GUIDED')

    def test_rtl_refused_says_so_and_holds(self):
        fake, v = self.add()
        fake.refuse = {6}
        with self.assertRaisesRegex(errors.Refused, 'refused RTL'):
            v.rtl()
        time.sleep(1.5)
        self.assertEqual(v.mode, 'GUIDED')              # held where it is by the fleet's error rule
        self.assertNotIn(9, self.modes_sent(fake))      # never told to land

    def test_hold_uses_one_fixed_point(self):
        fake, v = self.add()
        fake.lat = 52.0
        v.hold(wait=False)
        time.sleep(0.3)
        fake.lat += 0.0001              # still sliding 11 m on
        time.sleep(1.5)
        lats = {x.lat_int for x in fake.sent if x.get_type() == 'SET_POSITION_TARGET_GLOBAL_INT'}
        self.assertEqual(lats, {520000000})

    def test_loiter_with_stick_down_is_swapped(self):
        fake, v = self.add()
        v.hold('loiter')
        self.assertEqual(v.mode, 'GUIDED')
        self.assertNotIn(5, self.modes_sent(fake))
        fake.stick = 1500
        time.sleep(0.3)
        v.hold('loiter')
        self.assertEqual(v.mode, 'LOITER')

    def test_vtol_hold(self):
        fake, v = self.add(mav_type=20, mode=15)
        v._climbed_here = True                  # as after takeoff
        v.tel.vtol_state = 2                    # flickers just then
        v.engaged, v.expected = True, {'GUIDED'}
        v.hold()
        self.assertEqual(self.modes_sent(fake)[-1], 15)
        v._climbed_here = False                 # as after a goto: GUIDED would carry on to it
        v.hold()
        self.assertEqual(v.mode, 'LOITER')

    def test_ready_leaves_a_mode_that_cannot_arm(self):
        for n, text in enumerate(('PreArm: QLAND mode not armable', 'PreArm: Mode not armable')):
            fake, v = self.add(80 + n, mav_type=10, mode=11)
            fake.armed = False
            v.problems = lambda: [] if fake.mode == 15 else [text]
            v.wait_ready(10)
            self.assertEqual(fake.mode, 15)

    def test_takeoff_never_arms(self):
        for n, mav_type in enumerate((2, 1, 20)):           # copter, plane, vtol
            fake, v = self.add(90 + n, mav_type=mav_type)
            fake.armed, fake.landed, fake.alt = False, 1, 0
            time.sleep(0.3)
            self.fleet.clear_faults()
            with self.assertRaisesRegex(errors.NotReady, 'call arm'):
                v.takeoff(20)
            self.assertFalse([x for x in fake.sent if x.get_type() == 'COMMAND_LONG'
                              and x.command == m.MAV_CMD_COMPONENT_ARM_DISARM and x.param1])
            self.assertFalse(fake.armed)

    def parked(self, *kinds):
        out = [self.add(100 + n, mav_type=k) for n, k in enumerate(kinds)]
        for fake, v in out:
            fake.armed, fake.landed, fake.alt = False, 1, 0
        time.sleep(0.4)
        return out

    def arms_sent(self, fake):
        return [x.param1 for x in fake.sent if x.get_type() == 'COMMAND_LONG'
                and x.command == m.MAV_CMD_COMPONENT_ARM_DISARM]

    def test_checkin_arms_nobody_if_one_has_no_gps(self):
        (fa, a), (fb, b) = self.parked(2, 10)
        b.problems = lambda: ['GPS has no 3D fix']
        with self.assertRaisesRegex(errors.NotReady, 'nobody armed.*rover 101: GPS has no 3D fix'):
            self.fleet.arm(timeout=2)
        time.sleep(2.5)
        self.assertNotIn(1, self.arms_sent(fa) + self.arms_sent(fb))

    def test_checkin_waits_for_the_slowest(self):
        (fa, a), (fb, b) = self.parked(2, 10)
        ready = time.monotonic() + 3
        b.problems = lambda: [] if time.monotonic() > ready else ['GPS has no 3D fix']
        t = threading.Thread(target=self.fleet.arm)
        t.start()
        time.sleep(2)
        self.assertEqual(self.arms_sent(fa), [])
        t.join(10)
        self.assertTrue(a.armed and b.armed)

    def test_checkin_disarms_the_rest_if_one_refuses(self):
        (fa, a), (fb, b), (fc, c) = self.parked(2, 10, 10)
        hear = fc.receive

        def refuse(msg):
            if msg.get_type() == 'COMMAND_LONG' and msg.command == m.MAV_CMD_COMPONENT_ARM_DISARM and msg.param1:
                fc.hear(m.MAVLink_command_ack_message(msg.command, m.MAV_RESULT_FAILED))
            else:
                hear(msg)
        fc.receive = refuse
        with self.assertRaises(errors.VehicleError):
            self.fleet.arm()
        time.sleep(3)
        self.assertFalse(fa.armed or fb.armed or fc.armed)

    def test_takeoff_is_at_least_10m_and_finishes_first(self):
        (fake, v), (_, plane), (_, vtol) = self.parked(2, 1, 20)
        for x, lowest in ((v, 10), (plane, 20), (vtol, 10)):
            for alt, wanted in ((None, lowest), (3, lowest), (25, 25)):
                self.assertEqual(x._takeoff_alt(alt), wanted)
        fake.armed, fake.mode = True, 4
        time.sleep(0.3)
        up = v.takeoff(3, wait=False)
        time.sleep(0.5)
        t = threading.Thread(target=lambda: v.goto(52.0002, -4.0, alt=5, wait=False))
        t.start()
        time.sleep(1)
        self.assertFalse(up.done)
        self.assertIsNone(v.target)             # the goto is waiting for the climb
        climb = [x for x in fake.sent if x.get_type() == 'COMMAND_LONG' and x.command == m.MAV_CMD_NAV_TAKEOFF]
        self.assertEqual(climb[0].param7, 10)
        fake.landed, fake.alt = 2, 10
        t.join(5)
        time.sleep(0.5)
        self.assertTrue(up.done and up.error is None)
        self.assertEqual(v.target[2], 5)

    def test_emergency_does_not_wait_for_takeoff(self):
        (fake, v), = self.parked(2)
        fake.armed, fake.mode = True, 4
        time.sleep(0.3)
        up = v.takeoff(20, wait=False)
        time.sleep(0.5)
        fake.landed, fake.alt = 2, 4
        time.sleep(0.3)
        v.rtl(wait=False)
        time.sleep(1.5)
        self.assertTrue(up.done)
        self.assertEqual(v.mode, 'RTL')

    def test_sub_needs_no_position(self):
        fake = FakeVehicle(self.fleet, 110, mav_type=12, mode=19)
        fake.armed, fake.lat, fake.lon, fake.alt = False, 0, 0, -5
        self.fleet.link.vehicles.append(fake)
        threading.Thread(target=fake.run, daemon=True).start()
        self.addCleanup(setattr, fake, 'stop', True)
        s = self.fleet.vehicle(110)
        self.assertEqual((s.kind, s.lat, s.alt), ('sub', None, -5))
        self.fleet.arm()
        self.assertTrue(s.armed)
        s.hold()
        self.assertEqual(s.mode, 'ALT_HOLD')
        time.sleep(3)                           # no lost-position fault
        self.assertIsNone(self.fleet.fault_reason)
        up = s.rtl(wait=False)
        time.sleep(1.5)
        self.assertEqual((s.mode, up.done), ('SURFACE', False))
        fake.alt = -0.3
        up.wait(5)
        with self.assertRaises(errors.Unsupported):
            s.goto(52.0, -4.0)

    def test_plane_hold_climbs_to_20m_before_turning(self):
        fake, v = self.add(120, mav_type=1, mode=13)
        fake.alt = 5
        time.sleep(0.3)
        t = v.hold(wait=False)
        for alt in (9, 14, 19):
            time.sleep(0.6)
            fake.alt = alt
        time.sleep(0.6)
        self.assertEqual(self.modes_sent(fake), [])
        fake.alt = 21
        time.sleep(1)
        self.assertEqual(self.modes_sent(fake)[0], 12)          # LOITER
        self.assertIsNone(t.error)

        high, w = self.add(130, mav_type=1, mode=13)
        high.alt = 21
        time.sleep(0.3)
        w.hold(wait=False)
        time.sleep(0.3)
        self.assertEqual(self.modes_sent(high)[0], 12)

    def test_rtl_is_only_the_vehicles_own_rtl_mode(self):
        for n, (mav_type, rtl) in enumerate(((2, 6), (1, 11), (20, 11), (10, 11), (11, 11))):
            fake, v = self.add(150 + n, mav_type=mav_type, mode=13 if mav_type == 1 else 4)
            fake.alt = 5
            time.sleep(0.3)
            del fake.sent[:]
            v.rtl(wait=False)
            time.sleep(1.3)
            self.assertEqual(set(self.modes_sent(fake)), {rtl}, v.kind)
            others = [x for x in fake.sent if x.get_type() not in ('SET_MODE', 'PARAM_REQUEST_READ')
                      and getattr(x, 'command', 0) not in (m.MAV_CMD_DO_SET_MODE, m.MAV_CMD_SET_MESSAGE_INTERVAL)]
            self.assertEqual(others, [], v.kind)

    def test_rtl_may_change_mode_by_itself(self):
        for n, (mav_type, mode) in enumerate(((1, 10), (20, 21))):      # plane to AUTO, quadplane to QRTL
            fake, v = self.add(160 + n, mav_type=mav_type, mode=15)
            v.tel.params['Q_RTL_MODE'] = 1
            fake.vtol = 4
            t = v.rtl(wait=False)
            time.sleep(1.5)
            fake.mode = mode
            time.sleep(1)
            self.assertTrue(v.in_control)
            self.assertIsNone(v.last_error)
            if mav_type == 20:
                self.assertFalse(t.done)                                # not home until it has landed
                fake.armed = False
                t.wait(5)

    def test_rtl_is_not_repeated_once_the_vehicle_moves_on(self):
        """A quadplane can go RTL -> QRTL between two heartbeats. Asking for RTL again would drag it back."""
        fake, v = self.add(170, mav_type=20, mode=15)
        v.tel.params['Q_RTL_MODE'] = 1
        fake.becomes = {11: 21}
        time.sleep(0.3)
        del fake.sent[:]
        t = v.rtl(wait=False)
        time.sleep(2)
        self.assertEqual(v.mode, 'QRTL')
        self.assertLessEqual(len(self.modes_sent(fake)), 3)        # not every 0.2 s
        self.assertIsNone(v.last_error)
        self.assertFalse(t.done)                                    # still on its way home
        fake.armed = False
        t.wait(5)

    def test_quadplane_needs_guided_hover(self):
        (fake, v), = self.parked(20)
        for value, message in ((None, "can't read Q_GUIDED_MODE"), (0, 'set Q_GUIDED_MODE to 1')):
            if value is not None:
                v.tel.params['Q_GUIDED_MODE'] = value
            self.fleet.clear_faults()
            with self.assertRaisesRegex(errors.NotReady, message):
                self.fleet.arm(timeout=2)
            self.assertNotIn(1, self.arms_sent(fake))
        v.tel.params['Q_GUIDED_MODE'] = 1
        time.sleep(2.5)
        self.fleet.clear_faults()
        self.fleet.arm()
        self.assertTrue(v.armed)

    def test_quadplane_has_two_holds(self):
        for n, (state, mode) in enumerate(((4, 'LOITER'), (3, 'GUIDED'))):      # plane, quad
            fake, v = self.add(140 + n, mav_type=20, mode=15)
            fake.vtol = state
            v.tel.params['Q_GUIDED_MODE'] = 1
            time.sleep(0.3)
            v.hold(wait=False)
            time.sleep(1.5)
            self.assertEqual(v.mode, mode)
            self.assertIsNone(v.last_error)
        self.assertEqual(v.target[:2], (52.0, -4.0))                            # the quad: where it is now

    def test_hold_on_ground_disarms(self):
        fake, v = self.add()
        fake.landed, fake.alt = 1, 0
        time.sleep(0.3)
        v.hold()
        self.assertFalse(v.armed)

    def test_fault_holds_the_others_only_if_used(self):
        fa, a = self.add(20)
        fb, b = self.add(21, mode=5)
        fc, c = self.add(22, mode=5)            # never commanded by the script
        t = a.goto(52.002, -4.0, alt=10, wait=False)
        b.engaged, b.expected = True, {'LOITER'}
        with self.assertRaises(errors.NotReady):
            b.goto(60, -4.0, alt=10)
        time.sleep(1.5)
        self.assertTrue(t.done)
        self.assertEqual(self.modes_sent(fc), [])
        self.assertIsNone(a.last_error)
        self.assertIn('limit', str(b.last_error))
        with self.assertRaises(errors.FleetHeld):
            a.goto(52.0, -4.0, alt=10)
        self.fleet.clear_faults()
        self.assertEqual(len(b.errors), 1)      # still on record

    def test_pilot_takeover(self):
        fake, v = self.add()
        t = v.goto(52.002, -4.0, alt=10, wait=False)
        time.sleep(0.4)
        fake.mode = 2
        time.sleep(0.5)
        fake.sent.clear()
        time.sleep(1)
        self.assertIsInstance(t.error, errors.LostControl)
        self.assertEqual(fake.sent, [])         # left completely alone
        with self.assertRaises(errors.LostControl):
            v.hold()

    def test_link_loss_faults(self):
        fake, v = self.add()
        v.goto(52.002, -4.0, alt=10, wait=False)
        fake.quiet = True
        time.sleep(6)
        self.assertIsInstance(v.last_error, errors.LinkLost)

    def test_hold_after_link_loss_never_loiters_with_stick_down(self):
        fake, v = self.add()
        v.goto(52.002, -4.0, alt=10, wait=False)
        fake.quiet = True
        time.sleep(6)                           # the fault has started a hold by itself
        fake.lat = 52.001                       # it flew on meanwhile
        fake.quiet = False
        time.sleep(2)
        self.assertEqual(v.mode, 'GUIDED')
        self.assertNotIn(5, self.modes_sent(fake))
        last = [x for x in fake.sent if x.get_type() == 'SET_POSITION_TARGET_GLOBAL_INT'][-1]
        self.assertEqual(last.lat_int, 520010000)
        self.assertFalse(v.busy)

    def test_a_different_vehicle_on_the_same_id_gets_nothing(self):
        # A simulator restarted with other vehicles: copter 20 comes back as a plane mid-mission
        fa, a = self.add(20)
        fb, b = self.add(21)
        a.goto(52.002, -4.0, alt=10, wait=False)
        b.goto(52.0, -4.002, alt=10, wait=False)
        time.sleep(0.5)
        fa.type = m.MAV_TYPE_FIXED_WING
        time.sleep(1.5)                         # copter targets are re-sent once a second: the next one is refused
        self.assertIsInstance(a.last_error, errors.WrongVehicle)
        self.assertIn('ID 20 is now a plane, not the copter', str(a.last_error))
        self.assertFalse(a.in_control)
        fa.sent.clear()
        time.sleep(1.5)
        # Nothing that moves it or changes it, not even the fleet-wide hold (reading a parameter is fine)
        reads = ('PARAM_REQUEST_READ',)
        stream = m.MAV_CMD_SET_MESSAGE_INTERVAL
        commands = [x.get_type() for x in fa.sent if x.get_type() not in reads
                    and not (x.get_type() == 'COMMAND_LONG' and x.command == stream)]
        self.assertEqual(commands, [])
        self.assertEqual(b.mode, 'GUIDED')      # the other one is held (copter hold: GUIDED here)
        self.assertIsNotNone(self.fleet.fault_reason)
        with self.assertRaises(errors.VehicleError):
            a.hold()

    def test_a_vehicle_asked_for_as_the_wrong_kind_is_refused(self):
        self.heard_only(30, mav_type=m.MAV_TYPE_GROUND_ROVER)
        with self.assertRaises(errors.WrongVehicle):
            self.fleet.vehicle(30, kind='copter')
        self.heard_only(31, mav_type=m.MAV_TYPE_FIXED_WING)
        self.assertEqual(self.fleet.vehicle(31, kind='vtol').kind, 'vtol')     # a quadplane calling itself a plane

    def test_nothing_is_logged_as_sent_while_the_link_is_down(self):
        fake, v = self.add()
        seen = []
        event = self.fleet.log.event
        self.fleet.log.event = lambda kind, *a, **k: (seen.append(kind), event(kind, *a, **k))[1]
        self.fleet.link.send = lambda fn: False
        v.goto(52.002, -4.0, alt=10, wait=False)
        time.sleep(1.5)
        self.assertNotIn('send', seen)
        self.assertEqual(seen.count('not_sent'), 1)

    def test_limits_and_misuse(self):
        fake, v = self.add()
        for call in (lambda: v.goto(52.0, -4.0, alt=500), lambda: v.goto(float('nan'), -4.0, alt=10),
                     lambda: v.goto(52.0, -4.0, alt=10, speed=99), lambda: v.takeoff(10), lambda: v.disarm()):
            self.fleet.clear_faults()
            with self.assertRaises(errors.NotReady):
                call()
        self.fleet.clear_faults()
        r = self.add(30, mav_type=10)[1]
        with self.assertRaises(errors.Unsupported):
            r.takeoff(5)

    def test_monitor_survives_a_surprise(self):
        fake, v = self.add()
        with mock.patch.object(self.fleet, '_watch_vehicle', side_effect=RuntimeError('boom')), \
                mock.patch.object(self.fleet.net, '_log_state', side_effect=RuntimeError('boom')):
            time.sleep(1)
        v.goto(52.002, -4.0, alt=10, wait=False)
        time.sleep(0.3)
        fake.mode = 2
        time.sleep(0.6)
        self.assertFalse(v.in_control)

    def test_whitelists_match_the_real_objects(self):
        fake, v = self.add()
        for n in remote.VEHICLE_CALLS | remote.VEHICLE_READS:
            self.assertTrue(hasattr(v, n), n)
        for n in remote.FLEET_CALLS | remote.FLEET_READS:
            self.assertTrue(hasattr(self.fleet, n), n)

    def test_geo(self):
        p = geo.offset(52, -4, 100, 50)
        self.assertAlmostEqual(geo.distance(52, -4, *p), 111.8, 1)

    def test_log_is_readable_json(self):
        with tempfile.TemporaryDirectory() as d:
            log = Recorder(d, echo=False)
            log.event('state', 20, kind='x', id=3, alt=1.5)
            with open(os.path.join(log.path, 'events.jsonl')) as f:
                row = json.loads(f.readline())
            log.close()
        self.assertEqual((row['kind'], row['id'], row['alt']), ('state', 20, 1.5))

    # --- roster ---------------------------------------------------------------------------------
    def test_roster_keeps_a_dormant_vehicle_tagged(self):
        with mock.patch('ardufleet.roster.DORMANT_S', 0.5):
            fake = self.heard_only(30, mav_type=10)
            time.sleep(0.3)
            fake.quiet = True
            time.sleep(1.2)
            r = self.fleet.net
            self.assertEqual(r.state_of(30), 'dormant')
            self.assertNotIn(30, r.ids())
            self.assertIn('dormant', r.table())
            fake.quiet = False
            time.sleep(0.5)
            self.assertIn(r.state_of(30), ('new', 'active'))

    def test_roster_forgets_after_n_seconds_but_not_a_vehicle_in_use(self):
        with mock.patch('ardufleet.roster.DORMANT_S', 0.3):
            self.fleet.net.roster.forget_s = 0.6
            idle = self.heard_only(30, mav_type=10, armed=False)
            used = self.add(20)[0]          # add() gets it with fleet.vehicle(), so it's in use
            idle.quiet = used.quiet = True
            time.sleep(1.5)
            self.assertNotIn(30, self.fleet.net.roster)
            self.assertIn(20, self.fleet.net.roster)
            idle.quiet = False
            time.sleep(0.5)
            self.assertIn(30, self.fleet.net.roster)        # back as a new arrival

    def test_roster_never_forgets_an_armed_vehicle(self):
        with mock.patch('ardufleet.roster.DORMANT_S', 0.3):
            self.fleet.net.roster.forget_s = 0.6
            fake = self.heard_only(31, mav_type=10)     # armed, and nobody is using it
            time.sleep(0.3)
            fake.quiet = True
            time.sleep(1.2)
            self.assertEqual(self.fleet.net.state_of(31), 'dormant')

    def test_shared_roster_outlives_the_mission(self):
        with tempfile.TemporaryDirectory() as d:
            session, run = Recorder(d, 'session', echo=False), Recorder(d, 'run', echo=False)
            roster = self.fleet.net
            roster.log = session
            mission = Fleet(log=run, network=roster)
            mission.log.event('script', msg='from the mission')
            session.event('joined', 40, msg='from the roster')
            mission.close()
            session.event('joined', 41, msg='after the mission')
            rows = {n: [json.loads(x)['msg'] for x in open(os.path.join(r.path, 'events.jsonl')) if '"msg"' in x]
                    for n, r in (('session', session), ('run', run))}
            session.close(), run.close()
        self.assertFalse(roster._closed)
        self.assertIn('from the mission', rows['session'])
        self.assertIn('from the roster', rows['run'])
        self.assertNotIn('after the mission', rows['run'])


if __name__ == '__main__':
    unittest.main()
