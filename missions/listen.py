# ArduFleet
# Copyright (c) 2025-2026 Kieran Wood and The University of Manchester (Aerospace Systems Lab)
# Licensed under the PolyForm Noncommercial License 1.0.0. See LICENSE.
"""Commands nothing. Logs every vehicle until you press Ctrl-C."""
import time


def main(fleet):
    while True:
        print('hearing', fleet.ids())
        time.sleep(30)
