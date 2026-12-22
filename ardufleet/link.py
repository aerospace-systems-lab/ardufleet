# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""The one connection to the router: the roster's Link, writing to ArduFleet's log. Knows nothing about vehicles."""
from . import roster
from .errors import ArduFleetError


class Link(roster.Link):
    def __init__(self, address, sysid, on_message, log, must_connect=True, also=None):
        """With must_connect=False, a router that isn't there yet is retried in the background.
        also(kind, sysid, text), if given, hears the connection events too (the roster's events file)."""
        self.log = log

        def event(kind, text):
            log.event(kind, msg=text)
            if also:
                also(kind, None, text)
        try:
            super().__init__(address, sysid, on_message, event, must_connect, name='router')
        except ConnectionError as e:
            raise ArduFleetError(f"{str(e)[0].upper()}{str(e)[1:]}. Is it running?") from None
