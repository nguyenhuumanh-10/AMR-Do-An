"""Straight-axis extraction after confirmed pickup or placement (IEKF odom)."""
import math
from robot_core.geometry import wrap


def reverse_metrics(origin, pose):
    """Progress is positive backwards; cross is left of the captured axis."""
    x0, y0, theta = origin
    dx, dy = pose[0]-x0, pose[1]-y0
    c, s = math.cos(theta), math.sin(theta)
    return -(c*dx+s*dy), -s*dx+c*dy, wrap(pose[2]-theta)


def straight_reverse_command(origin, pose, distance, previous_speed, dt,
                             *, speed, lookahead, w_max, accel, tolerance):
    """Bounded reverse with constant reference yaw and cross-track feedback.

    The captured start pose is in odom, so a SLAM correction cannot rotate
    this line. Steering is proportional to reverse speed: if v==0, w==0.
    No bearing-to-endpoint rotate, replan, or waypoint yaw replay.
    Completion uses axial distance, not the bearing to a point behind us.
    """
    if not all(math.isfinite(v) and v > 0 for v in
               (distance, speed, lookahead, w_max, accel, tolerance)) or tolerance >= distance:
        raise ValueError('Invalid straight reverse configuration')
    if not all(math.isfinite(v) for v in (*origin, *pose, previous_speed, dt)):
        raise ValueError('Invalid straight reverse measurement')
    progress, cross, yaw_error = reverse_metrics(origin, pose)
    remaining = distance-progress
    if remaining <= 0.0:
        # Never reverse further or move forward to correct an overshoot.
        return 0.0, 0.0, progress, cross, yaw_error, True
    dt = max(0.0, min(0.15, dt))
    # Brake towards the interior of the existing acceptance interval.
    # Finish the deceleration before relinquishing velocity ownership.
    # No fixed pause or additional pose acceptance threshold.
    target = min(speed, math.sqrt(2*accel*max(0.0, remaining-tolerance/2)))
    previous = max(0.0, previous_speed)
    if remaining <= tolerance:
        target = 0.0
    mag = min(previous+accel*dt, max(target, previous-accel*dt))
    if remaining <= tolerance and mag <= 1e-9:
        return 0.0, 0.0, progress, cross, yaw_error, True
    # In reverse, a positive yaw corrects a positive cross-track error.
    # Unlike a point follower, the lookahead does not collapse at the end.
    heading_error = wrap(math.atan2(cross, lookahead)-yaw_error)
    mag *= max(0.0, math.cos(heading_error))
    omega = 2.0*mag*math.sin(heading_error)/lookahead
    omega = max(-w_max, min(w_max, omega))
    return -mag, omega, progress, cross, yaw_error, False
