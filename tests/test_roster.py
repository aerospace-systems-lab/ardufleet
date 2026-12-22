# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""The standalone roster, with no vehicles or router.   Run: python -m unittest tests.test_roster"""
import contextlib
import io
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ardufleet import roster as R                                             # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as m                       # noqa: E402

ARDUPILOT, INVALID = m.MAV_AUTOPILOT_ARDUPILOTMEGA, m.MAV_AUTOPILOT_INVALID


def wire(message, sysid=5, compid=1):
    """The message as it arrives off the network, from sysid/compid"""
    return m.MAVLink(None).parse_char(message.pack(m.MAVLink(None, srcSystem=sysid, srcComponent=compid)))


def heartbeat(mav_type=m.MAV_TYPE_QUADROTOR, autopilot=ARDUPILOT, mode=4, armed=False):
    return m.MAVLink_heartbeat_message(mav_type, autopilot, 1 | (128 if armed else 0), mode, 4, 3)


def position(lat=52.0, lon=-4.0, alt=10.0):
    return m.MAVLink_global_position_int_message(0, int(lat * 1e7), int(lon * 1e7), 60000, int(alt * 1000),
                                                 100, 0, 0, 9000)


def gps(fix=3, lat=52.0, lon=-4.0):
    return m.MAVLink_gps_raw_int_message(0, fix, int(lat * 1e7), int(lon * 1e7), 50000, 90, 90, 250, 18000, 12)


class Standalone(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.roster = R.Roster(own_ids={254}, on_event=lambda *e: self.events.append(e))

    def feed(self, message, sysid=5, compid=1):
        return self.roster.feed(wire(message, sysid, compid))

    def kinds(self):
        return [e[0] for e in self.events]

    def test_any_message_starts_an_entry_and_the_rest_fills_in(self):
        c = self.feed(gps(), sysid=7)
        self.assertIs(self.roster.get(7), c)
        self.assertIsNone(c.kind)
        self.assertEqual(self.events[0], ('joined', 7, 'heard ID 7, not identified yet'))
        self.assertAlmostEqual(c.lat, 52.0)                 # a GPS position, as nothing better came
        self.assertIsNone(c.battery)
        self.assertEqual(c.age('battery'), float('inf'))
        self.assertFalse(c.fresh('battery'))
        self.assertTrue(c.fresh('position'))
        self.assertIn('?', self.roster.table())
        self.feed(heartbeat(), sysid=7)
        self.assertEqual((c.kind, c.mode, c.armed), ('copter', 'GUIDED', False))
        self.assertEqual(self.events[-1], ('identified', 7, 'a copter'))
        self.feed(m.MAVLink_sys_status_message(0, 0, 0, 0, 12600, 0, 77, 0, 0, 0, 0, 0, 0), sysid=7)
        self.assertEqual((c.battery, c.voltage), (77, 12.6))
        self.assertTrue(c.fresh('battery'))
        self.assertEqual(self.roster.ids(), [7])

    def test_heartbeat_first_is_one_joined_line(self):
        self.feed(heartbeat(m.MAV_TYPE_GROUND_ROVER))
        self.assertEqual(self.events, [('joined', 5, 'heard a rover')])

    def test_ground_stations_and_routers_are_listed_apart(self):
        self.feed(heartbeat(m.MAV_TYPE_GCS, INVALID), sysid=255, compid=190)        # Mission Planner
        self.feed(heartbeat(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_GENERIC), sysid=126, compid=191)  # mavp2p
        self.feed(heartbeat(), sysid=254)                                           # ourselves
        self.feed(heartbeat())
        self.assertEqual([c.sysid for c in self.roster.vehicles()], [5])
        self.assertEqual(self.roster.get(255).kind, 'gcs')
        self.assertEqual(self.roster.get(126).kind, 'gcs')
        self.assertNotIn(254, self.roster)
        self.assertIn('also here: gcs 126, gcs 255', self.roster.table())

    def test_a_camera_on_the_vehicle_does_not_move_it(self):
        self.feed(heartbeat())
        self.feed(position(52.0, -4.0))
        self.feed(m.MAVLink_heartbeat_message(m.MAV_TYPE_CAMERA, INVALID, 0, 0, 4, 3), compid=100)
        self.feed(position(10.0, 10.0), compid=100)
        c = self.roster.get(5)
        self.assertEqual((c.kind, c.compid, round(c.lat)), ('copter', 1, 52))
        self.assertEqual(c.components, {1: m.MAV_TYPE_QUADROTOR, 100: m.MAV_TYPE_CAMERA})

    def test_a_quadplane_is_known_by_its_vtol_states(self):
        self.feed(heartbeat(m.MAV_TYPE_FIXED_WING, mode=5))
        c = self.roster.get(5)
        self.assertEqual((c.kind, c.mode), ('plane', 'FBWA'))
        self.feed(m.MAVLink_extended_sys_state_message(m.MAV_VTOL_STATE_UNDEFINED, 1))
        self.assertEqual(c.kind, 'plane')
        self.feed(m.MAVLink_extended_sys_state_message(m.MAV_VTOL_STATE_MC, 1))
        self.assertEqual((c.kind, c.mode), ('vtol', 'FBWA'))
        self.assertEqual(self.events[-1], ('identified', 5, 'a VTOL'))
        self.feed(heartbeat(m.MAV_TYPE_FIXED_WING, mode=5))       # still says plane: stays a VTOL
        self.assertEqual(c.kind, 'vtol')
        self.assertIs(self.roster.get(5), c)

    def test_notes_mode_arming_and_gps(self):
        self.feed(heartbeat())
        self.feed(gps(fix=1))
        self.feed(heartbeat(mode=5, armed=True))
        self.feed(gps(fix=6))
        self.feed(gps(fix=1))
        self.assertEqual(self.events[1:], [('mode', 5, 'GUIDED -> LOITER'), ('armed', 5, 'armed'),
                                           ('gps', 5, 'GPS has a 3D fix (fix type 1 -> 6)'),
                                           ('warning', 5, 'GPS lost its 3D fix (fix type 6 -> 1)')])

    def test_same_id_as_something_else_is_a_new_arrival_unless_in_use(self):
        old = self.feed(heartbeat())
        new = self.feed(heartbeat(m.MAV_TYPE_FIXED_WING))
        self.assertIsNot(old, new)
        self.assertEqual(self.events[-1], ('joined', 5, 'heard a plane (was a copter)'))
        self.roster.in_use.add(5)
        self.assertIs(self.feed(heartbeat()), new)

    def test_dormant_awake_and_forgotten(self):
        with mock.patch.object(R, 'DORMANT_S', 0.2):
            self.roster.forget_s = 0.4
            self.feed(heartbeat(m.MAV_TYPE_GROUND_ROVER), sysid=6)
            self.feed(heartbeat(armed=True), sysid=7)
            time.sleep(0.25)
            self.roster.tick()
            self.assertEqual((self.roster.state_of(6), self.roster.ids()), ('dormant', []))
            self.feed(heartbeat(m.MAV_TYPE_GROUND_ROVER), sysid=6)
            self.roster.tick()
            self.assertEqual(self.roster.state_of(6), 'new')
            time.sleep(0.45)
            self.roster.tick()
            self.assertNotIn(6, self.roster)
            self.assertIn(7, self.roster)                   # armed: never forgotten
            self.assertEqual([k for k in self.kinds() if k in ('dormant', 'awake', 'forgotten')],
                             ['dormant', 'dormant', 'awake', 'dormant', 'forgotten'])

    def test_events_file_has_the_comings_and_goings_only(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'logs', 'roster_events.txt')
            with mock.patch.object(R, 'DORMANT_S', 0.2):
                r = R.Roster(own_ids={253}, events_to=path)
                r.feed(wire(position(), 5))                                 # joined, not identified
                r.feed(wire(heartbeat(), 5))                                # identified
                r.feed(wire(heartbeat(mode=5, armed=True), 5))              # mode and arming: not filed
                r.feed(wire(heartbeat(m.MAV_TYPE_FIXED_WING), 6))
                r.identify(6, 'vtol', 'Q_ENABLE is set')
                r.record('link', None, 'connected to router at tcp:x as ID 253')
                time.sleep(0.25)
                r.tick()
                r.close()
                r.close()                                                   # twice is fine
                R.Roster(events_to=path).close()                            # a second run adds to it
            with open(path, encoding='utf-8') as f:
                lines = f.read().splitlines()
        rows = [ln.split(None, 4)[2:] for ln in lines if not ln.startswith('#')]
        self.assertEqual([(k, i) for k, i, *_ in rows],
                         [('started', '--'), ('joined', '5'), ('identified', '5'), ('joined', '6'),
                          ('identified', '6'), ('link', '--'), ('dormant', '5'), ('dormant', '6'),
                          ('stopped', '--'), ('started', '--'), ('stopped', '--')])
        self.assertEqual(rows[1][2], 'heard ID 5, not identified yet')
        self.assertEqual(rows[4][2], 'a VTOL (Q_ENABLE is set)')
        self.assertIn('own IDs 253, dormant after 0.2 s, forgotten never', rows[0][2])
        self.assertEqual(sum(ln.startswith('# Roster events') for ln in lines), 1)
        self.assertEqual(r.get(6).kind, 'vtol')
        self.assertLess(sum(len(ln) for ln in lines), 1500)

    def test_an_events_file_that_cannot_be_written_is_only_a_warning(self):
        with tempfile.NamedTemporaryFile(delete=False) as f:
            self.addCleanup(os.remove, f.name)
        events = []
        r = R.Roster(events_to=os.path.join(f.name, 'roster_events.txt'), on_event=lambda *e: events.append(e))
        self.assertEqual(events[0][0], 'warning')
        self.assertIsNone(r.events_path)
        self.assertEqual(r.feed(wire(heartbeat())).kind, 'copter')

    def test_message_rate(self):
        c = self.feed(heartbeat())
        c._count(100.0)
        for _ in range(20):
            self.feed(position())
        c._count(102.0)
        self.assertEqual(c.rate, 10.0)


class OnItsOwn(unittest.TestCase):
    def test_works_as_a_single_copied_file(self):
        """roster.py needs nothing else from ArduFleet: copied alone, it imports and runs"""
        with tempfile.TemporaryDirectory() as d:
            shutil.copy(R.__file__, os.path.join(d, 'roster.py'))
            code = ('import sys, roster; '
                    'assert not [n for n in sys.modules if n.startswith("ardufleet")]; '
                    'r = roster.Roster(); print(r.summary())')
            out = subprocess.run([sys.executable, '-c', code], cwd=d, capture_output=True, text=True, timeout=60)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertEqual(out.stdout.strip(), '0 vehicle(s): 0 active, 0 dormant')

    def test_listen_over_udp(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(('127.0.0.1', 0))
            port = s.getsockname()[1]
        events = []
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        roster = R.listen(f'udpin:127.0.0.1:{port}', sysid=253, on_event=lambda *e: events.append(e),
                          events_to=os.path.join(d, 'roster_events.txt'))
        self.addCleanup(roster.close)
        out = m.MAVLink(None, srcSystem=9, srcComponent=1)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            end = time.monotonic() + 5
            while time.monotonic() < end and not (9 in roster and roster.get(9).lat):
                for msg in (heartbeat(), position(53.4, -2.25, 20)):
                    tx.sendto(msg.pack(out), ('127.0.0.1', port))
                time.sleep(0.1)
        c = roster.get(9)
        self.assertEqual((c.kind, round(c.lat, 1), c.alt), ('copter', 53.4, 20.0))
        self.assertIn(('joined', 9, 'heard a copter'), events)
        self.assertTrue(roster.link.up)
        self.assertTrue(roster.link.mav.heartbeat_send(6, 8, 0, 0, 4) in (True, False))  # sends, or drops
        with open(roster.events_path, encoding='utf-8') as f:
            filed = f.read()
        self.assertIn('link        --  connected to', filed)
        self.assertIn('joined       9  heard a copter', filed)
        self.assertNotIn('lost', filed)                     # the sender closing its socket isn't a lost link

    def _tcp_server(self, talk):
        """A one-port TCP server: each connection gets talk(conn), then is closed. Returns the port."""
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.bind(('127.0.0.1', 0))
        srv.listen()
        self.addCleanup(srv.close)

        def serve():
            while True:
                try:
                    conn, _ = srv.accept()
                except OSError:
                    return
                with conn:
                    talk(conn)
        threading.Thread(target=serve, daemon=True).start()
        return srv.getsockname()[1]

    def _watch_link(self, port, seconds):
        """Link events and console output from a Link on the port for a few seconds"""
        events, out = [], io.StringIO()
        with contextlib.redirect_stdout(out):
            link = R.Link(f'tcp:127.0.0.1:{port}', 253, lambda msg: None, lambda *e: events.append(e),
                          must_connect=False, heartbeat=False, name='router')
            time.sleep(seconds)
            status = link.status
            link.close()
        return events, out.getvalue(), status

    def test_tcp_port_that_closes_at_once(self):
        # Docker's port proxy with the router stopped: accepts, then closes. One line, no "connected", no spam.
        port = self._tcp_server(lambda conn: None)
        events, printed, status = self._watch_link(port, 3.5)
        self.assertNotIn('EOF', printed)
        self.assertEqual(len(events), 1, events)
        self.assertIn('no connection to router at tcp:127.0.0.1', events[0][1])
        self.assertIn('the router closed the connection', events[0][1])
        self.assertNotEqual(status, 'up')

    def test_tcp_router_that_goes_away(self):
        # Talks for a while, then every new connection is closed at once: connected, lost once, quiet retries.
        out = m.MAVLink(None, srcSystem=9, srcComponent=1)
        first = []

        def talk(conn):
            if first:
                return
            first.append(1)
            for _ in range(5):
                conn.sendall(heartbeat().pack(out))
                time.sleep(0.2)
        port = self._tcp_server(talk)
        events, printed, status = self._watch_link(port, 4)
        texts = [t for _, t in events]
        self.assertNotIn('EOF', printed)
        self.assertEqual(len(texts), 2, texts)
        self.assertTrue(texts[0].startswith('connected to router at tcp:127.0.0.1'))
        self.assertIn('router connection lost: the router closed the connection. Retrying every second', texts[1])
        self.assertIn(status, ('waiting', 'DOWN'))


if __name__ == '__main__':
    unittest.main()
