# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Everything that can go wrong, in words a script writer can act on."""


class ArduFleetError(Exception):
    """Base class. `code` is a short fixed word, `sysid` the vehicle (None for the whole fleet)."""
    code = 'error'

    def __init__(self, message, sysid=None):
        super().__init__(message)
        self.message = message
        self.sysid = sysid


class VehicleError(ArduFleetError):
    code = 'vehicle_error'


class NotReady(VehicleError):
    """A safety check failed, so nothing was sent."""
    code = 'not_ready'


class Refused(VehicleError):
    """The vehicle answered, and said no."""
    code = 'refused'


class NoReply(VehicleError):
    """The vehicle never answered, or said yes and then nothing happened."""
    code = 'no_reply'


class Unsupported(VehicleError):
    """This kind of vehicle can't do that."""
    code = 'unsupported'


class LostControl(VehicleError):
    """Something else (pilot, ground station, failsafe) changed the vehicle's mode."""
    code = 'lost_control'


class LinkLost(VehicleError):
    code = 'link_lost'


class WrongVehicle(VehicleError):
    """The system ID now belongs to a different type of vehicle (a simulator restarted, or IDs reused), or
    isn't the kind a script asked for. Nothing more is sent to it."""
    code = 'wrong_vehicle'


class Interrupted(VehicleError):
    """This command was replaced by a newer or more urgent one. Not a fault in itself."""
    code = 'interrupted'


class FleetHeld(ArduFleetError):
    """An earlier fault put the fleet on hold. Only hold, land, rtl and disarm work until
    fleet.clear_faults() is called."""
    code = 'fleet_held'


BY_NAME = {c.__name__: c for c in (ArduFleetError, VehicleError, NotReady, Refused, NoReply, Unsupported,
                                   LostControl, LinkLost, WrongVehicle, Interrupted, FleetHeld)}
