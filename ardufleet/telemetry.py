# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""
What ArduFleet knows about one vehicle: the roster's Contact, plus what flying it needs (attitude, EKF,
home, sticks, parameters, command ACKs and the vehicle's own text messages), with a condition to wait on.
"""
import collections
import threading
import time

from pymavlink import mavutil

from .roster import COPTER_TYPES, MODES, VTOL_TYPES, Contact        # noqa: F401 (re-exported)

mav = mavutil.mavlink
TICK = 0.1

Ack = collections.namedtuple('Ack', 't command result')
Text = collections.namedtuple('Text', 't severity text')


class Telemetry(Contact):
    GPS_FALLBACK = False        # positions only from the autopilot's own estimate

    def __init__(self, sysid, own_sysid=-1):
        super().__init__(sysid)
        self.own_sysid = own_sysid      # ACKs for this ID (or for everyone) are ours
        self.cond = threading.Condition()
        self.armed = False
        self.roll = self.pitch = None
        self.ekf_flags = None
        self.prearm_ok = None           # None = the vehicle doesn't say
        self.home = None                # lat, lon, alt_msl
        self.throttle_stick = None      # microseconds, None = no transmitter data
        self.params = {}
        self.acks = collections.deque(maxlen=50)
        self.texts = collections.deque(maxlen=50)

    # --- reading -------------------------------------------------------------------------------
    def acks_since(self, t, *commands):
        with self.cond:
            return [a for a in self.acks if a.t >= t and a.command in commands]

    def texts_since(self, t):
        with self.cond:
            return [x.text for x in self.texts if x.t >= t]

    def snapshot(self):
        row = super().snapshot()
        row.update(roll=None if self.roll is None else round(self.roll, 1),
                   pitch=None if self.pitch is None else round(self.pitch, 1), ekf_flags=self.ekf_flags)
        return row

    # --- updating ------------------------------------------------------------------------------
    def update(self, msg):
        """Take in one message. Returns the changes worth logging, as (kind, text) pairs."""
        with self.cond:
            notes = super().update(msg)
            if not self.is_main(msg.get_srcComponent()):
                return notes
            t, now = msg.get_type(), time.monotonic()
            if t == 'ATTITUDE':
                self.roll, self.pitch = msg.roll * 57.29578, msg.pitch * 57.29578
            elif t == 'SYS_STATUS':
                bit = mav.MAV_SYS_STATUS_PREARM_CHECK
                if msg.onboard_control_sensors_enabled & bit:
                    self.prearm_ok = bool(msg.onboard_control_sensors_health & bit)
            elif t == 'EKF_STATUS_REPORT':
                self.ekf_flags = msg.flags
            elif t == 'HOME_POSITION':
                self.home = (msg.latitude / 1e7, msg.longitude / 1e7, msg.altitude / 1e3)
            elif t == 'RC_CHANNELS':
                self.throttle_stick = msg.chan3_raw if msg.chancount and 800 < msg.chan3_raw < 2200 else None
            elif t == 'PARAM_VALUE':
                self.params[msg.param_id.strip('\x00')] = msg.param_value
            elif t == 'COMMAND_ACK':
                if getattr(msg, 'target_system', 0) in (0, self.own_sysid):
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
