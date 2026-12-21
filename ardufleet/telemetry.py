# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""What we know about one vehicle, from its own messages."""
import collections
import threading
import time

from pymavlink import mavutil

mav = mavutil.mavlink
TICK = 0.1

COPTER_TYPES = {mav.MAV_TYPE_QUADROTOR, mav.MAV_TYPE_COAXIAL, mav.MAV_TYPE_HELICOPTER, mav.MAV_TYPE_HEXAROTOR,
                mav.MAV_TYPE_OCTOROTOR, mav.MAV_TYPE_TRICOPTER, mav.MAV_TYPE_DODECAROTOR}
VTOL_TYPES = set(range(19, 26))
MODES = {'copter': mavutil.mode_mapping_acm, 'plane': mavutil.mode_mapping_apm, 'vtol': mavutil.mode_mapping_apm,
         'rover': mavutil.mode_mapping_rover, 'boat': mavutil.mode_mapping_rover, 'sub': mavutil.mode_mapping_sub}

Ack = collections.namedtuple('Ack', 't command result')
Text = collections.namedtuple('Text', 't severity text')


class Telemetry:
    def __init__(self, sysid, compid, mav_type):
        self.sysid, self.compid, self.mav_type = sysid, compid, mav_type
        self.cond = threading.Condition()
        self.mode_number = None
        self.mode_names = {}
        self.armed = False
        self.t_any = self.t_hb = self.t_pos = 0.0       # time.monotonic() of the last one, 0 = never
        self.lat = self.lon = self.alt = self.alt_msl = None
        self.vn = self.ve = self.climb = 0.0
        self.heading = self.speed = self.airspeed = self.roll = self.pitch = None
        self.voltage = self.battery = None
        self.gps_fix = self.satellites = self.hdop = None
        self.ekf_flags = None
        self.prearm_ok = None           # None = the vehicle doesn't say
        self.landed_state = 0
        self.t_landed = 0.0
        self.vtol_state = 0
        self.home = None                # lat, lon, alt_msl
        self.throttle_stick = None      # microseconds, None = no transmitter data
        self.params = {}
        self.acks = collections.deque(maxlen=50)
        self.texts = collections.deque(maxlen=50)
        self.seen = set()

    # --- reading -------------------------------------------------------------------------------
    @property
    def mode(self):
        return self.mode_names.get(self.mode_number, None if self.mode_number is None else f'MODE{self.mode_number}')

    @property
    def airborne(self):
        """In the air (or on its way up or down). Falls back to height when the vehicle doesn't report it."""
        if time.monotonic() - self.t_landed < 5 and self.landed_state:
            return self.landed_state != mav.MAV_LANDED_STATE_ON_GROUND
        return bool(self.armed and self.alt is not None and self.alt > 1.0)

    def age(self, t):
        return time.monotonic() - t if t else float('inf')

    def acks_since(self, t, *commands):
        with self.cond:
            return [a for a in self.acks if a.t >= t and a.command in commands]

    def texts_since(self, t):
        with self.cond:
            return [x.text for x in self.texts if x.t >= t]

    def snapshot(self):
        def r(v, n):
            return None if v is None else round(v, n)
        return {'mode': self.mode, 'armed': self.armed, 'airborne': self.airborne, 'lat': r(self.lat, 7),
                'lon': r(self.lon, 7), 'alt': r(self.alt, 2), 'alt_msl': r(self.alt_msl, 2),
                'heading': r(self.heading, 1), 'roll': r(self.roll, 1), 'pitch': r(self.pitch, 1),
                'speed': r(self.speed, 2), 'airspeed': r(self.airspeed, 2), 'climb': r(self.climb, 2),
                'battery': self.battery, 'voltage': r(self.voltage, 2), 'gps_fix': self.gps_fix,
                'satellites': self.satellites, 'hdop': self.hdop, 'ekf_flags': self.ekf_flags,
                'vtol_state': self.vtol_state, 'link_age': r(min(self.age(self.t_any), 9999), 1), 'pos_age': r(min(self.age(self.t_pos), 9999), 1)}

    # --- updating ------------------------------------------------------------------------------
    def update(self, msg, own_sysid):
        """Take in one message. Returns the changes worth logging, as (kind, text) pairs."""
        t, now, notes = msg.get_type(), time.monotonic(), []
        with self.cond:
            self.t_any = now
            self.seen.add(t)
            if t == 'HEARTBEAT':
                old_mode, old_armed, first = self.mode, self.armed, not self.t_hb
                self.t_hb = now
                self.mode_number = msg.custom_mode
                self.armed = bool(msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                if self.mode != old_mode and not first:
                    notes.append(('mode', f'{old_mode} -> {self.mode}'))
                if self.armed != old_armed:
                    notes.append(('armed', 'armed' if self.armed else 'disarmed'))
            elif t == 'GLOBAL_POSITION_INT':
                if msg.lat or msg.lon:
                    self.t_pos = now
                    self.lat, self.lon = msg.lat / 1e7, msg.lon / 1e7
                    self.alt, self.alt_msl = msg.relative_alt / 1e3, msg.alt / 1e3
                    self.vn, self.ve, self.climb = msg.vx / 100, msg.vy / 100, -msg.vz / 100
                    self.speed = (self.vn ** 2 + self.ve ** 2) ** 0.5
                    if msg.hdg != 65535:
                        self.heading = msg.hdg / 100
                elif self.mav_type == mav.MAV_TYPE_SUBMARINE:
                    self.alt, self.climb = msg.relative_alt / 1e3, -msg.vz / 100    # depth, without a position
            elif t == 'VFR_HUD':
                self.airspeed = msg.airspeed
                if self.heading is None:
                    self.heading = float(msg.heading)
            elif t == 'ATTITUDE':
                self.roll, self.pitch = msg.roll * 57.29578, msg.pitch * 57.29578
            elif t == 'SYS_STATUS':
                self.voltage = None if msg.voltage_battery in (0, 65535) else msg.voltage_battery / 1e3
                self.battery = None if msg.battery_remaining < 0 else msg.battery_remaining
                bit = mav.MAV_SYS_STATUS_PREARM_CHECK
                if msg.onboard_control_sensors_enabled & bit:
                    self.prearm_ok = bool(msg.onboard_control_sensors_health & bit)
            elif t == 'GPS_RAW_INT':
                if self.gps_fix is not None and (self.gps_fix >= 3) != (msg.fix_type >= 3):
                    notes.append(('warning', f'GPS fix type {self.gps_fix} -> {msg.fix_type}'))
                self.gps_fix, self.satellites = msg.fix_type, msg.satellites_visible
                self.hdop = None if msg.eph == 65535 else msg.eph / 100
            elif t == 'EKF_STATUS_REPORT':
                self.ekf_flags = msg.flags
            elif t == 'EXTENDED_SYS_STATE':
                self.landed_state, self.vtol_state, self.t_landed = msg.landed_state, msg.vtol_state, now
            elif t == 'HOME_POSITION':
                self.home = (msg.latitude / 1e7, msg.longitude / 1e7, msg.altitude / 1e3)
            elif t == 'RC_CHANNELS':
                self.throttle_stick = msg.chan3_raw if msg.chancount and 800 < msg.chan3_raw < 2200 else None
            elif t == 'PARAM_VALUE':
                self.params[msg.param_id.strip('\x00')] = msg.param_value
            elif t == 'COMMAND_ACK':
                if getattr(msg, 'target_system', 0) in (0, own_sysid):
                    self.acks.append(Ack(now, msg.command, msg.result))
                    notes.append(('ack', f'{command_name(msg.command)}: {result_name(msg.result)}'))
            elif t == 'STATUSTEXT':
                text = msg.text.strip('\x00').strip()
                self.texts.append(Text(now, msg.severity, text))
                notes.append(('text', text))
            self.cond.notify_all()
        return notes


def command_name(n):
    if n == mav.MAVLINK_MSG_ID_SET_MODE:
        return 'SET_MODE'
    e = mav.enums['MAV_CMD'].get(n)
    return e.name.replace('MAV_CMD_', '') if e else f'CMD{n}'


def result_name(n):
    e = mav.enums['MAV_RESULT'].get(n)
    return e.name.replace('MAV_RESULT_', '') if e else f'RESULT{n}'
