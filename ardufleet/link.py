# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""The one connection to the router. Knows nothing about vehicles."""
import os
import threading
import time

os.environ['MAVLINK20'] = '1'       # must be set before pymavlink is imported
from pymavlink import mavutil       # noqa: E402

from .errors import ArduFleetError    # noqa: E402

mav = mavutil.mavlink


class Link:
    def __init__(self, address, sysid, on_message, log, must_connect=True):
        """With must_connect=False, a router that isn't there yet is retried in the background"""
        self.address, self.sysid = address, sysid
        self.on_message, self.log = on_message, log
        self._send_lock = threading.Lock()
        self._closed = False
        self.up = False
        self.master = None
        try:
            self._open()
        except Exception as e:
            if must_connect:
                raise ArduFleetError(f"Can't reach the MAVLink router at {address} ({e}). Is it running?") from None
            self.log.event('link', msg=f"can't reach the router at {address} ({e}), still trying")
        threading.Thread(target=self._receive, name='link-rx', daemon=True).start()
        threading.Thread(target=self._heartbeat, name='link-hb', daemon=True).start()

    def _open(self):
        self.master = mavutil.mavlink_connection(self.address, source_system=self.sysid,
                                                 source_component=mav.MAV_COMP_ID_MISSIONPLANNER,
                                                 dialect='ardupilotmega', retries=1)
        self.up = True
        self.log.event('link', msg=f'connected to router at {self.address} as ID {self.sysid}')

    def _down(self, why):
        # Reconnect with a fresh socket. Nothing is queued meanwhile: a command that can't go out now
        # must never arrive late.
        if self.up:
            self.up = False
            self.log.event('link', msg=f'router connection lost: {why}')
        with self._send_lock:
            try:
                if self.master:
                    self.master.close()
            except Exception:
                pass
        while not self._closed:
            try:
                self._open()
                return
            except Exception:
                time.sleep(1)

    def _receive(self):
        last = time.monotonic()
        while not self._closed:
            if not self.up:
                self._down('not connected')
                last = time.monotonic()
                continue
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception as e:
                self._down(e)
                last = time.monotonic()
                continue
            now = time.monotonic()
            if msg is None:
                # pymavlink reports a closed TCP socket as silence, so treat long silence as closed
                if now - last > 5 and self.address.startswith('tcp:'):
                    self._down('nothing received for 5 s')
                    last = time.monotonic()
                continue
            last = now
            if msg.get_type() == 'BAD_DATA':
                continue
            try:
                self.on_message(msg)
            except Exception as e:      # one odd message must not stop telemetry
                self.log.event('warning', msg=f'could not handle {msg.get_type()}: {e!r}')

    def _heartbeat(self):
        while not self._closed:
            self.send(lambda m: m.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0,
                                                 mav.MAV_STATE_ACTIVE))
            time.sleep(1)

    def send(self, fn):
        """Send now or not at all. True if it was handed to the network."""
        with self._send_lock:
            if not self.up or self._closed:
                return False
            try:
                fn(self.master.mav)
                return True
            except Exception:
                return False

    def close(self):
        self._closed = True
        self.up = False
        try:
            self.master.close()
        except Exception:
            pass
