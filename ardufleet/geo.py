# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Small-distance geometry on lat/lon (good to well under 1% over a few km)."""
import math

R = 6378137.0


def offset(lat, lon, north=0.0, east=0.0):
    """The point `north` and `east` metres away from lat, lon."""
    return (lat + math.degrees(north / R),
            lon + math.degrees(east / (R * math.cos(math.radians(lat)))))


def north_east(lat1, lon1, lat2, lon2):
    """Metres north and east from point 1 to point 2."""
    return (math.radians(lat2 - lat1) * R,
            math.radians(lon2 - lon1) * R * math.cos(math.radians((lat1 + lat2) / 2)))


def distance(lat1, lon1, lat2, lon2):
    """Horizontal distance in metres."""
    return math.hypot(*north_east(lat1, lon1, lat2, lon2))
