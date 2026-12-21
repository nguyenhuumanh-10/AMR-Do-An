"""Offline-safe HOME ending sequence: LEFT 30, RIGHT 30, CENTER.

Spin action angles are relative; yaw checks are relative to captured HOME heading.
This helper cannot authorize a spin or declare the area clear.
"""
import math


def home_sweep_plan(degrees):
    """Return relative spin actions (+a,-2a,+a) in radians.

    Values outside a bounded small visual sweep fail closed.
    """
    if isinstance(degrees, bool):
        raise ValueError('Invalid HOME sweep degrees')
    try:
        degrees = float(degrees)
    except (TypeError, ValueError, OverflowError):
        raise ValueError('Invalid HOME sweep degrees') from None
    if not math.isfinite(degrees) or not 15.0 <= degrees <= 35.0:
        raise ValueError('HOME sweep degrees must be between 15 and 35')
    a = math.radians(degrees)
    return (a, -2.0*a, a)


def heading_matches(actual_yaw, home_yaw, relative_offset, tolerance_deg):
    """Verify actual map yaw near original HOME heading + offset, wrap-safe."""
    try:
        values = tuple(float(v) for v in
                       (actual_yaw, home_yaw, relative_offset, tolerance_deg))
    except (TypeError, ValueError, OverflowError):
        return False
    if not all(math.isfinite(v) for v in values):
        return False
    actual_yaw, home_yaw, relative_offset, tolerance_deg = values
    if not 2.0 <= tolerance_deg <= 10.0:
        return False
    error = math.atan2(math.sin(actual_yaw-home_yaw-relative_offset),
                       math.cos(actual_yaw-home_yaw-relative_offset))
    return abs(error) <= math.radians(tolerance_deg)
