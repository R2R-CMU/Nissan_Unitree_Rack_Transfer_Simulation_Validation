"""Stall rule for walk primitives (TRIM_ONE_CLOSEOUT, coordinator 2026-12-22). Pure: no simulator, no I/O.

A walk primitive is commanded at a speed; if the measured travel stays below STALL_TRAVEL_M after STALL_S seconds
of command, the speed is raised once to the next measured level (STALL_LEVELS, empty until measured). With no
level left the primitive fails at once with reason 'stall' instead of waiting for the watchdog.
"""
import os

STALL_S = 1.5                # s of command before the stall test applies
STALL_TRAVEL_M = 0.03        # measured travel below this after STALL_S is a stall
STALL_LEVELS = ()            # measured speed levels (m/s, magnitude), ascending; empty until measured


def enabled():
    # same predicate as navigation.ONE_CLOSEOUT: the close-out needs TRIM_ONE_NEW as well
    return os.environ.get('TRIM_ONE_CLOSEOUT', '0') == '1' and os.environ.get('TRIM_ONE_NEW', '0') == '1'


def check(elapsed, travel, speed, levels=None):
    """(verdict, speed). verdict 'ok' (keep going), 'raise' (speed raised to the next measured level) or 'fail'
    (stall with no level left). speed is the magnitude in use; measured levels above it are candidates."""
    levels = STALL_LEVELS if levels is None else levels
    if elapsed < STALL_S or travel >= STALL_TRAVEL_M:
        return 'ok', speed
    higher = [v for v in levels if v > speed + 1e-9]
    if higher:
        return 'raise', float(min(higher))
    return 'fail', speed
