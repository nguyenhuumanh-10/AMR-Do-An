"""ROS-independent LiDAR gate for in-place search spins.

This is deliberately conservative: incomplete scans, invalid beams, unknown
robot rotation radius and any obstacle in that radius must block a spin.
No filtering of the robot's own reflected scan is performed.
"""
import math


def scan_rotation_clear(scan, tx, ty, yaw, clearance_radius_m):
    """Return True only for a complete recent *caller-verified* full scan.

    tx/ty/yaw describe laser_frame in base_link; radius is measured from
    base_link and must include swept robot body and safety margin.
    Caller is responsible for timestamp, TF freshness, and bridge/nav health.
    """
    try:
        radius = float(clearance_radius_m)
        ranges = list(scan.ranges)
        step = float(scan.angle_increment)
        start = float(scan.angle_min)
        lower = float(scan.range_min)
        upper = float(scan.range_max)
        tx, ty, yaw = float(tx), float(ty), float(yaw)
    except (AttributeError, TypeError, ValueError, OverflowError):
        return False

    if (not all(math.isfinite(v) for v in
                (radius, step, start, lower, upper, tx, ty, yaw))
            or radius <= 0 or lower <= 0 or upper <= lower
            or not ranges or step <= 0
            or (len(ranges) - 1) * step < 5.90
            or upper < radius + math.hypot(tx, ty)):
        return False

    # All angular bins need a valid finite return or +inf (no obstacle up
    # to range_max). NaN, zero, negative, below min, missing sectors -> STOP.
    for i, raw in enumerate(ranges):
        try:
            r = float(raw)
        except (TypeError, ValueError, OverflowError):
            return False
        if math.isnan(r) or r == float('-inf') or r < lower:
            return False
        if math.isinf(r):
            continue
        if r > upper:
            return False
        a = start + i * step + yaw
        x = tx + r * math.cos(a)
        y = ty + r * math.sin(a)
        if math.hypot(x, y) <= radius:
            return False
    return True
