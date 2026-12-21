#!/usr/bin/env python3
"""ScanGuard: LiDAR scan filtering, dynamic footprint and front-only NAV bypass.

NAV bypass reacts only to verified forward external LiDAR returns and does
not require a previously mapped area. DockRobot owns steering; the guard
checks only measured front returns on a short braking arc. This is not an E-stop.
"""
import json
import math
import copy
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Polygon, Point32, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


# Values below match the TF/URDF reviewed in this conversation only.
# They MUST be checked against the built robot before geometry_verified=True.
DEFAULT_LASER_X = 0.105
DEFAULT_LASER_Y = 0.0
DEFAULT_LASER_YAW = math.pi
# Provisional conservative guard: a sector with only 2/33 rays is NOT covered.
MIN_SECTOR_OBSERVATION_RATIO = 0.25
# AMR_LIDAR_FRONT_ONLY_V1
# Only the forward 180-degree half-plane counts for motion gating.
FRONT_REQUIRED_ZONES = (3, 4, 5, 6, 7, 8)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def parse_self_rectangles(text, physical_half_x, physical_half_y):
    """Return verified narrowly bounded self-reflection rectangles, or reject.

    Format: 'xmin,xmax,ymin,ymax; xmin,xmax,ymin,ymax'.
    Never use the padded Nav2 footprint as a self-reflection mask.
    """
    if not text.strip():
        return ()
    rectangles = []
    for entry in text.split(';'):
        values = [float(v.strip()) for v in entry.split(',')]
        if len(values) != 4 or not all(map(math.isfinite, values)):
            raise ValueError('SELF_MASK_BAD_RECTANGLE')
        xmin, xmax, ymin, ymax = values
        if not (-physical_half_x <= xmin < xmax <= physical_half_x):
            raise ValueError('SELF_MASK_OUTSIDE_BODY_X')
        if not (-physical_half_y <= ymin < ymax <= physical_half_y):
            raise ValueError('SELF_MASK_OUTSIDE_BODY_Y')
        # A small, measured patch is acceptable; a whole-body blind mask is not.
        if xmax - xmin > 0.055 or ymax - ymin > 0.055:
            raise ValueError('SELF_MASK_TOO_LARGE')
        rectangles.append((xmin, xmax, ymin, ymax))
    if len(rectangles) > 12:
        raise ValueError('SELF_MASK_TOO_MANY')
    return tuple(rectangles)


def remove_verified_chassis_returns(scan, laser_x, laser_y, laser_yaw,
                                    physical_half_x, physical_half_y):
    """A mapping-only copy without LiDAR hits *inside physical chassis*.

    A self-return is NaN/UNKNOWN, NEVER +Inf/free. Preserve raw /scan for
    the existing motion safety guard, and retain every external obstacle,
    including pallets and people and hits inside the padded Nav2 footprint.
    """
    values = (laser_x, laser_y, laser_yaw, physical_half_x, physical_half_y)
    if not all(math.isfinite(float(v)) for v in values):
        raise ValueError('INVALID_SELF_FILTER_GEOMETRY')
    if not (0.05 <= physical_half_x <= 0.25 and
            0.05 <= physical_half_y <= 0.25 and
            abs(laser_x) <= physical_half_x and
            abs(laser_y) <= physical_half_y):
        raise ValueError('SELF_FILTER_GEOMETRY_UNVERIFIED')
    if (scan.header.frame_id != 'laser_frame' or
            not math.isfinite(scan.angle_min) or
            not math.isfinite(scan.angle_increment) or
            abs(scan.angle_increment) < 1e-7 or
            not math.isfinite(scan.range_min) or
            not math.isfinite(scan.range_max) or
            scan.range_min <= 0 or scan.range_min >= scan.range_max):
        raise ValueError('INVALID_SCAN_FOR_SELF_FILTER')
    filtered = copy.deepcopy(scan)
    ranges = list(filtered.ranges)
    intensity = list(filtered.intensities)
    c,s = math.cos(laser_yaw), math.sin(laser_yaw)
    n = 0
    for i,r in enumerate(ranges):
        if not (math.isfinite(r) and scan.range_min <= r <= scan.range_max):
            continue
        a = scan.angle_min + i*scan.angle_increment
        px,py = r*math.cos(a), r*math.sin(a)
        x = laser_x + c*px-s*py
        y = laser_y + s*px+c*py
        if abs(x) <= physical_half_x and abs(y) <= physical_half_y:
            ranges[i] = float('nan')
            if len(intensity) == len(ranges):
                intensity[i] = float('nan')
            n += 1
    filtered.ranges = ranges
    if len(intensity) == len(ranges):
        filtered.intensities = intensity
    return filtered,n


# Pallet is 0.30 x 0.46 m, inner width 0.36 m. The corner posts are
# modelled as 0.05 x 0.05 m; a small tolerance covers scan/pose error.
# This is NOT the loaded navigation footprint or an occlusion/free-space ray.
def remove_carried_pallet_returns(scan, laser_x, laser_y, laser_yaw,
                                  cargo_pose=(-.045, 0., 0.),
                                  depth=.30, width=.46, inner_width=.36,
                                  leg_depth=.05, padding=.015):
    """Filter only positive returns in the four carried corner-post patches.

    The caller must establish CARRY + TOP_CONFIRMED. Raw /scan stays intact.
    NaN means the beam was occluded; do not raytrace it as a no-hit/free ray.
    """
    cx, cy, yaw = cargo_pose
    if not all(map(math.isfinite, (cx,cy,yaw,depth,width,inner_width,
                                  leg_depth,padding))):
        return scan, 0
    if not (0 < leg_depth < depth/2 and 0 < inner_width < width and
            0 <= padding <= .02):
        return scan, 0
    out = copy.deepcopy(scan)
    ranges = list(out.ranges)
    intensity = list(out.intensities)
    c, si = math.cos(yaw), math.sin(yaw)
    count = 0
    for i,r in enumerate(ranges):
        if not (math.isfinite(r) and scan.range_min <= r <= scan.range_max):
            continue
        a = scan.angle_min + i*scan.angle_increment + laser_yaw
        dx = laser_x + r*math.cos(a) - cx
        dy = laser_y + r*math.sin(a) - cy
        x, y = c*dx + si*dy, -si*dx + c*dy
        if (depth/2-leg_depth-padding <= abs(x) <= depth/2+padding and
                inner_width/2-padding <= abs(y) <= width/2+padding):
            ranges[i] = float('nan')
            if len(intensity) == len(ranges):
                intensity[i] = float('nan')
            count += 1
    out.ranges = ranges
    if len(intensity) == len(ranges):
        out.intensities = intensity
    return out, count


def carried_pose_from_face(face, robot, depth=.30, nominal_offset=-.045):
    """Convert last verified stationary pallet face into a frozen base pose.

    An unusable measurement is not a motion gate: use nominal docking geometry.
    The bounds limit only the position of the self-return mask.
    """
    if face is None or robot is None:
        return nominal_offset, 0., 0.
    fx,fy,fyaw = face[:3]
    rx,ry,ryaw = robot
    dx = fx + depth/2*math.cos(fyaw) - rx
    dy = fy + depth/2*math.sin(fyaw) - ry
    c,si=math.cos(ryaw),math.sin(ryaw)
    x,y,h=c*dx+si*dy,-si*dx+c*dy,wrap(fyaw-ryaw)
    if (not all(map(math.isfinite,(x,y,h))) or
            abs(x-nominal_offset) > .04 or abs(y) > .025 or abs(h) > math.radians(8)):
        return nominal_offset, 0., 0.
    return x,y,h


def forward_ray_scan(scan, laser_yaw):
    """Keep the physically observable front half-plane for Nav2 only.

    Rear rays are UNKNOWN (NaN), never free (+Inf). Preserve scan angles,
    timestamps, and front no-hit rays. Mapping gets its original scan copy.
    """
    filtered = copy.deepcopy(scan)
    ranges = list(filtered.ranges)
    intensity = list(filtered.intensities)
    for i in range(len(ranges)):
        if math.cos(scan.angle_min + i * scan.angle_increment + laser_yaw) < -1e-9:
            ranges[i] = float('nan')
            if len(intensity) == len(ranges):
                intensity[i] = float('nan')
    filtered.ranges = ranges
    if len(intensity) == len(ranges):
        filtered.intensities = intensity
    return filtered


def dock_front_points(scan, cfg):
    """Measured external front points, without coverage or scan-count gates.

    Unlike transit filtering, retain side hits near the front chassis that
    could intersect a turning footprint. Never interpret unknown rays as free.
    """
    if (scan is None or scan.header.frame_id != 'laser_frame' or
            not all(math.isfinite(float(v)) for v in
                    (scan.angle_min, scan.angle_increment,
                     scan.range_min, scan.range_max)) or
            abs(scan.angle_increment) < 1e-7 or
            scan.range_min <= 0.0 or scan.range_min >= scan.range_max or
            not scan.ranges):
        return None
    hx, hy = cfg['body_half_x'], cfg['body_half_y']
    lx, ly, yaw = cfg['laser_x'], cfg['laser_y'], cfg['laser_yaw']
    points = []
    for i, r in enumerate(scan.ranges):
        if not (math.isfinite(r) and scan.range_min <= r <= scan.range_max):
            continue
        a = scan.angle_min + i * scan.angle_increment + yaw
        if math.cos(a) < -1e-9:
            continue
        x, y = lx + r * math.cos(a), ly + r * math.sin(a)
        if abs(x) <= hx and abs(y) <= hy:
            continue
        points.append((x, y))
    return tuple(points)


def inspect_scan(scan, laser_x, laser_y, laser_yaw,
                 physical_half_x, physical_half_y,
                 trusted_self_rectangles=(), min_fov_deg=170.0):
    """Map all valid LaserScan returns into robot base coordinates.

    Keep every *external* hit, including those within the padded Nav2 footprint.
    Returns inside the physical chassis rectangle are NOT external obstacles.
    They also do NOT count as evidence that the external direction is visible.
    External hits within the larger Nav2 footprint MUST remain obstacles.
    +inf is an observed no-hit ray; NaN/invalid/self-hits are UNKNOWN outside.
    """
    ranges = scan.ranges
    angle_step = float(scan.angle_increment)
    if (len(ranges) < 30 or not math.isfinite(angle_step) or
            abs(angle_step) < 1e-7 or not math.isfinite(scan.angle_min) or
            not math.isfinite(scan.range_min) or not math.isfinite(scan.range_max) or
            scan.range_min <= 0 or scan.range_max <= scan.range_min):
        return {'valid': False, 'reason': 'SCAN_METADATA_INVALID'}
    span = abs(angle_step) * (len(ranges) - 1)
    if math.degrees(span) < min_fov_deg or span > 2 * math.pi + 0.2:
        return {'valid': False, 'reason': 'SCAN_FOV_INCOMPLETE'}

    hit_points = []
    in_body_ignored = []
    zone_body_ignored = [0] * 12
    zone_coverage = [0] * 12  # external measured hits or explicit +inf
    zone_total = [0] * 12
    zone_nan = [0] * 12
    zone_hits = [0] * 12
    zone_inf = [0] * 12
    zone_other_invalid = [0] * 12
    cos_yaw, sin_yaw = math.cos(laser_yaw), math.sin(laser_yaw)
    for index, r in enumerate(ranges):
        angle = scan.angle_min + index * angle_step
        body_bearing = wrap(angle + laser_yaw)
        zone = int(((body_bearing + math.pi) / (2 * math.pi)) * 12) % 12
        zone_total[zone] += 1
        if math.isnan(r):
            zone_nan[zone] += 1
            continue  # UNKNOWN ray: NEVER interpreted as obstacle-free.
        if r == math.inf:
            zone_inf[zone] += 1
            zone_coverage[zone] += 1
            continue
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            zone_other_invalid[zone] += 1
            continue
        zone_hits[zone] += 1
        px, py = r * math.cos(angle), r * math.sin(angle)
        x = laser_x + cos_yaw * px - sin_yaw * py
        y = laser_y + sin_yaw * px + cos_yaw * py
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if abs(x) <= physical_half_x and abs(y) <= physical_half_y:
            # Known physical body envelope: never treat this hit as an EXTERNAL
            # obstacle. Do not claim the beam saw beyond the chassis either.
            in_body_ignored.append((x, y))
            zone_body_ignored[zone] += 1
        else:
            zone_coverage[zone] += 1
            hit_points.append((x, y))

    # Preserve actual geometry/obstacles even if a different angular region
    # is unobserved. This makes DISARMED diagnostics useful without weakening
    # the fail-closed decision for a movement command.
    ratios = [round(good / total, 3) if total else 0.0
              for good, total in zip(zone_coverage, zone_total)]
    # Missing returns behind the robot are not a motion condition.
    missing = [i for i in FRONT_REQUIRED_ZONES if zone_coverage[i] == 0]
    sparse = [i for i in FRONT_REQUIRED_ZONES
              if zone_total[i] == 0 or ratios[i] < MIN_SECTOR_OBSERVATION_RATIO]
    reason = ('SCAN_ANGULAR_COVERAGE_GAP' if missing else
              'SCAN_ANGULAR_COVERAGE_SPARSE' if sparse else 'OK')
    return {
        'valid': reason == 'OK',
        'reason': reason,
        'points': hit_points,
        'body_unknown': [],  # legacy field for existing diagnostic consumers
        'body_hits_ignored': in_body_ignored,
        'self_masked_count': len(in_body_ignored),
        'zone_body_ignored': zone_body_ignored,
        'zone_coverage': zone_coverage,
        'zone_total': zone_total,
        'zone_nan': zone_nan,
        'zone_hits': zone_hits,
        'zone_inf': zone_inf,
        'zone_other_invalid': zone_other_invalid,
        'zone_observed_ratio': ratios,
        'missing_zones': missing,
        'sparse_zones': sparse,
        'min_sector_observation_ratio': MIN_SECTOR_OBSERVATION_RATIO,
    }


def point_in_rotated_footprint(x, y, px, py, yaw, half_x, half_y):
    dx, dy = x - px, y - py
    c, s = math.cos(yaw), math.sin(yaw)
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    return abs(local_x) <= half_x and abs(local_y) <= half_y


def collides_on_path(points, linear, angular, footprint_half_x,
                     footprint_half_y, safety_margin, horizon_s,
                     front_stop_m, rear_stop_m, turn_stop_m):
    """Conservative, planar swept-footprint collision test in base_link.

    A lateral object outside the swept footprint must not trigger a stop.
    A near-body UNKNOWN is handled by the caller, not silently discarded.
    """
    if not points or (abs(linear) <= 1e-4 and abs(angular) <= 1e-4):
        return False

    hx = footprint_half_x + safety_margin
    hy = footprint_half_y + safety_margin
    # Preserve existing forward/reverse stop thresholds, measured from the
    # bumper/footprint edge, not from the LiDAR optical origin.
    if linear > 1e-4:
        for x, y in points:
            if hx < x <= hx + front_stop_m and abs(y) <= hy:
                return True
    elif linear < -1e-4:
        for x, y in points:
            if -hx - rear_stop_m <= x < -hx and abs(y) <= hy:
                return True

    # A pivot is checked by the same swept rectangle below, not by the
    # nearest point in the whole 360-degree scan. A side point is relevant
    # only when the loaded footprint will actually sweep across it.

    # Evaluate a moving/turning chassis at <=~5 cm traveled/rotated boundary.
    max_boundary_speed = abs(linear) + abs(angular) * math.hypot(hx, hy)
    step = min(0.10, 0.04 / max(0.01, max_boundary_speed))
    count = max(1, int(math.ceil(horizon_s / step)))
    for i in range(count + 1):
        t = horizon_s * i / count
        yaw = angular * t
        if abs(angular) < 1e-5:
            px, py = linear * t, 0.0
        else:
            px = linear * math.sin(yaw) / angular
            py = linear * (1 - math.cos(yaw)) / angular
        for x, y in points:
            if point_in_rotated_footprint(x, y, px, py, yaw, hx, hy):
                return True
    return False


def movement_coverage(result, linear, angular, supervised='NONE'):
    """Coverage for forward translation ONLY; turns still receive LiDAR data.

    Missing scan coverage at the sides/rear must never block an in-place turn
    or backward translation. The ScanGuard scan callback and /scan_filtered
    publisher remain active in every motion state for SLAM and perception.
    The ``supervised`` argument is retained for compatibility.
    """
    required = list(FRONT_REQUIRED_ZONES) if linear > 1e-4 else []
    if 'zone_observed_ratio' not in result:
        return {'required_zones': required, 'coverage_clear': False,
                'coverage_reason': result['reason']}
    missing = [z for z in required if result['zone_coverage'][z] == 0]
    sparse = [z for z in required
              if result['zone_observed_ratio'][z] < MIN_SECTOR_OBSERVATION_RATIO]
    why = ('REQUIRED_SECTOR_GAP' if missing else
           'REQUIRED_SECTOR_SPARSE' if sparse else 'OK')
    return {'required_zones': required, 'coverage_clear': why == 'OK',
            'coverage_reason': why, 'required_missing_zones': missing,
            'required_sparse_zones': sparse}


def evaluate_snapshot(scan, linear, angular, cfg):
    # Collision/visibility gating applies ONLY to forward translation. This
    # helper must not make a pure turn or reverse depend on unseen sectors.
    # LiDAR reception / publication to SLAM is independent in on_scan().
    if linear <= 1e-4:
        return {'clear': True, 'reason': 'LIDAR_OBSERVE_ONLY',
                'coverage_clear': True, 'required_zones': []}
    result = inspect_scan(
        scan,
        cfg['laser_x'], cfg['laser_y'], cfg['laser_yaw'],
        cfg['body_half_x'], cfg['body_half_y'],
        cfg['trusted_self_rectangles'], cfg['min_fov_deg']
    )
    if result['reason'] in ('SCAN_METADATA_INVALID', 'SCAN_FOV_INCOMPLETE'):
        return {**result, 'clear': False, 'reason': result['reason']}
    # Preserve conservative collision priority even when some sectors are blind.
    # Never use rear LiDAR returns to block motion in this demo policy.
    # Keep forward measured obstacles and the existing swept footprint.
    front_points = [(x, y) for x, y in result['points'] if x >= 0.0]
    collision = collides_on_path(
        front_points, linear, angular,
        cfg['footprint_half_x'], cfg['footprint_half_y'],
        cfg['safety_margin'], cfg['horizon_s'],
        cfg['front_stop_m'], cfg['rear_stop_m'], cfg['turn_stop_m']
    )
    coverage = movement_coverage(result, linear, angular,
                                 cfg.get('supervised_maneuver', 'NONE'))
    if collision:
        return {**result, **coverage, 'clear': False, 'reason': 'PATH_BLOCKED'}
    if not coverage['coverage_clear']:
        return {**result, **coverage, 'clear': False,
                'reason': coverage['coverage_reason']}
    return {**result, **coverage, 'clear': True, 'reason': 'CLEAR'}


# Apply a common scale to linear/angular velocity. Curvature is preserved;
# Nav2 DWB + costmaps keep authority over path direction / left-vs-right choice.
# Last nonzero candidate is intentionally conservative. If none is safe,
# the output remains zero and Nav2 must replan or stop.
ADAPTIVE_SLOW_SCALES = (1.0, 0.85, 0.70, 0.55, 0.40, 0.30, 0.25)


def choose_safe_speed_scale(scans, linear, angular, config, adaptive=True):
    """Return a safe speed ratio and its reason for independently stamped scans.

    Reject invalid coverage at ANY scale; never turn a blind sector into
    evidence of clear path. Preserve clearance evaluation from the original
    scan guard. Zero means full stop (not an authorized new motion command).
    """
    if not scans:
        return 0.0, 'CLEARANCE_VERIFYING'
    scales = ADAPTIVE_SLOW_SCALES if adaptive else (1.0,)
    for ratio in scales:
        # Check the newest frame first to avoid an expensive full history
        # evaluation for every rejected candidate on low-power ARM boards.
        v, w = linear * ratio, angular * ratio
        if not evaluate_snapshot(scans[-1], v, w, config)['clear']:
            continue
        if all(evaluate_snapshot(scan, v, w, config)['clear']
               for scan in scans[:-1]):
            return ratio, 'OK'
    newest = evaluate_snapshot(scans[-1], linear, angular, config)
    if not newest['clear']:
        return 0.0, newest['reason']
    return 0.0, 'CLEARANCE_VERIFYING'


def dock_goal_in_base(robot_odom, goal_odom):
    """Convert a frozen odom dock goal to the present robot's base frame.

    Return (forward, left, target_heading). The goal is NOT recomputed from
    whichever pallet legs happen to be visible in this LiDAR scan.
    """
    rx, ry, ryaw = (float(v) for v in robot_odom)
    gx, gy, gyaw = (float(v) for v in goal_odom)
    if not all(map(math.isfinite, (rx, ry, ryaw, gx, gy, gyaw))):
        return None
    dx, dy = gx-rx, gy-ry
    c, ss = math.cos(ryaw), math.sin(ryaw)
    return (c*dx+ss*dy, -ss*dx+c*dy, wrap(gyaw-ryaw))


def dock_lidar_side_clearances(robot_odom, lidar_corridor, half_x, half_y,
                               safety_margin=0.0, arc_base=(0.0, 0.0, 0.0)):
    """Projected side gaps inside the *measured* two-inner-edge Pn aperture.

    LiDAR/TaskManager supplies face_odom and the actual inner-edge separation;
    IEKF supplies the robot pose. We project the whole rectangular footprint
    onto the PALLET transverse axis, including current heading error and the
    candidate arc, so the result is not merely point-center alignment.

    Positive left/right values mean lateral clearance in the entrance frame.
    They are NOT proof that the full path is clear: raw-scan swept-footprint
    collision checks remain authoritative for obstacles along the path.
    """
    try:
        rx, ry, ryaw = (float(v) for v in robot_odom)
        fx, fy, fyaw, inner = (float(v) for v in lidar_corridor)
        px, py, da = (float(v) for v in arc_base)
        hx, hy, margin = float(half_x), float(half_y), float(safety_margin)
    except (TypeError, ValueError, OverflowError):
        return None
    if not (all(map(math.isfinite, (rx, ry, ryaw, fx, fy, fyaw, inner,
                                   px, py, da, hx, hy, margin)))
            and 0.0 < inner and hx > 0.0 and hy > 0.0 and margin >= 0.0):
        return None
    cr, sr = math.cos(ryaw), math.sin(ryaw)
    future_x = rx + cr*px - sr*py
    future_y = ry + sr*px + cr*py
    # Current robot is left (+) or right (-) of the measured pallet centerline.
    lateral = (-math.sin(fyaw)*(future_x-fx) +
               math.cos(fyaw)*(future_y-fy))
    yaw_error = wrap(ryaw + da - fyaw)
    # Rectangle projected onto the pallet's lateral normal. This accounts for
    # both chassis corners when it is not square to the 0.36 m opening.
    lateral_half_envelope = (hy*abs(math.cos(yaw_error)) +
                             hx*abs(math.sin(yaw_error)) + margin)
    left_gap = 0.5*inner - lateral - lateral_half_envelope
    right_gap = 0.5*inner + lateral - lateral_half_envelope
    return left_gap, right_gap


def dock_corridor_matches_goal(corridor, goal_odom):
    """Use measured Pn geometry only with its own locked docking goal.

    A mismatch disables LiDAR steering guidance, never the existing motion
    controller or collision checks. Dock target is about 15 cm behind the face.
    """
    if corridor is None or goal_odom is None:
        return False
    try:
        fx, fy, fyaw, width = (float(v) for v in corridor)
        gx, gy, gyaw = (float(v) for v in goal_odom)
    except (TypeError, ValueError, OverflowError):
        return False
    if not all(map(math.isfinite, (fx, fy, fyaw, width, gx, gy, gyaw))):
        return False
    forward = math.cos(fyaw)*(gx-fx)+math.sin(fyaw)*(gy-fy)
    lateral = -math.sin(fyaw)*(gx-fx)+math.cos(fyaw)*(gy-fy)
    return (0.0 <= forward <= 0.32 and abs(lateral) <= 0.10 and
            abs(wrap(gyaw-fyaw)) <= math.radians(12.0))


def dock_short_arc_pose(linear, angular, horizon_s):
    """Base-frame endpoint for one short differential-drive arc."""
    t = min(1.25, float(horizon_s))
    if abs(angular) < 1e-7:
        return (linear*t, 0.0, 0.0)
    yaw = angular*t
    return (linear*math.sin(yaw)/angular,
            linear*(1.0-math.cos(yaw))/angular, yaw)


def dock_candidate_error(goal_base, linear, angular, horizon_s):
    """Predict terminal lateral error from the LOCKED docking centerline."""
    tx, ty, heading = goal_base
    px, py, a = dock_short_arc_pose(linear, angular, horizon_s)
    # Signed distance from the robot's predicted center to the pallet axis.
    cross = -(px-tx)*math.sin(heading)+(py-ty)*math.cos(heading)
    remaining = math.hypot(tx-px, ty-py)
    heading_error = abs(wrap(heading-a))
    bearing_error = abs(math.atan2(ty-py, max(0.10, tx-px))-a)
    return abs(cross), heading_error, remaining, bearing_error


def choose_dock_centered_avoidance(scans, linear, angular, cfg, goal_base,
                                   max_angular=0.28,
                                   robot_odom=None, lidar_corridor=None):
    """Search safe short arcs while keeping the locked pallet-center goal.

    Only called when the original DockRobot arc is blocked or slowed too much.
    The ORIGINAL raw-scan swept footprint and four-scan checks are applied to
    each alternative; no obstacle/leg is deleted from the LiDAR geometry.
    This is local avoidance, NOT a global way-around planner.
    """
    # ScanGuard allows forward commands up to 0.12 m/s.  DockRobot in
    # this installation has actually published ~0.064 m/s, so the previous
    # 0.050 cutoff silently disabled arc selection during real docking.
    # An alternative retains the SAME requested linear speed and is still
    # checked against every retained LiDAR sweep before being authorized.
    if not scans or goal_base is None or not 0.020 <= linear <= 0.120:
        return None
    forward, left, heading = goal_base
    if forward <= 0.0 or not all(map(math.isfinite, goal_base)):
        return None
    # Camera is not used here; odom target is locked by Task Manager and LiDAR.
    aim = math.atan2(left, max(0.20, forward))
    guide = max(-max_angular, min(max_angular, 1.4*aim+0.65*heading))
    trial_w = (angular, guide,
               angular-0.06, angular+0.06,
               guide-0.06, guide+0.06,
               angular-0.12, angular+0.12,
               guide-0.12, guide+0.12,
               angular-0.20, angular+0.20,
               -max_angular, max_angular)
    # Inspect each frame ONCE: 20 Hz ScanGuard must not decode the entire
    # LaserScan for every candidate. A point farther than the maximum swept
    # circumscribed circle can never meet the footprint on this horizon.
    hx = cfg['footprint_half_x'] + cfg['safety_margin']
    hy = cfg['footprint_half_y'] + cfg['safety_margin']
    swept_max = max(math.hypot(hx, hy) + linear*cfg['horizon_s'],
                    hx + max(0.0, cfg['front_stop_m']))
    sweep_r2 = swept_max*swept_max
    verified_points = []
    for scan in scans:
        result = inspect_scan(scan, cfg['laser_x'], cfg['laser_y'],
                              cfg['laser_yaw'], cfg['body_half_x'],
                              cfg['body_half_y'], cfg['trusted_self_rectangles'],
                              cfg['min_fov_deg'])
        if (result['reason'] in ('SCAN_METADATA_INVALID','SCAN_FOV_INCOMPLETE') or
                not movement_coverage(result, linear, angular)['coverage_clear']):
            return None
        verified_points.append([(x, y) for x, y in result['points']
                                if x >= 0.0 and x*x+y*y <= sweep_r2])
    scored = []
    checked = set()
    for w0 in trial_w:
        w = max(-max_angular, min(max_angular, float(w0)))
        key = round(w, 3)
        if key in checked:
            continue
        checked.add(key)
        # Do not amplify a low DockRobot speed. One alternative full-speed arc
        # is preferable to 25% creep that may be below ESP32 motor breakaway.
        if any(collides_on_path(
                pts, linear, w, cfg['footprint_half_x'],
                cfg['footprint_half_y'], cfg['safety_margin'],
                cfg['horizon_s'], cfg['front_stop_m'],
                cfg['rear_stop_m'], cfg['turn_stop_m'])
               for pts in verified_points):
            continue
        cross, yaw_err, remaining, bearing = dock_candidate_error(
            goal_base, linear, w, cfg['horizon_s'])
        # Strongest preference: converge toward the pallet centerline. A small
        # steering change wins over a large off-axis excursion when both are
        # collision-free. All scoring is SOFT; only collision checks can stop.
        score = (15.0*cross + 0.45*yaw_err + 0.20*remaining +
                 0.30*bearing + 0.30*abs(w-angular))
        # When the correct Pn INNER EDGES are visible/locked, prefer arcs
        # yielding equal measured LEFT/RIGHT chassis clearance. This is
        # a soft selection term, not a new FAULT or motion-stopping gate.
        if lidar_corridor is not None and robot_odom is not None:
            gaps = dock_lidar_side_clearances(
                robot_odom, lidar_corridor, cfg['footprint_half_x'],
                cfg['footprint_half_y'], cfg['safety_margin'],
                dock_short_arc_pose(linear, w, cfg['horizon_s']))
            if gaps is not None:
                gl, gr = gaps
                score += 15.0*abs(gl-gr) + 3.0*max(0.0, -min(gl, gr))
        scored.append((score, abs(w-angular), w))
    if not scored:
        return None
    scored.sort()
    _, _, best_w = scored[0]
    return (float(linear), float(best_w))


def front_proximity_ratio(scans, config, slow_begin_m, hard_stop_m):
    """Conservative front approach speed ratio; distance from padded footprint.

    Only use externally measured points. Angular coverage validity is checked
    separately by choose_safe_speed_scale() before any nonzero command passes.
    Obstacles outside the forward swept corridor do not slow straight driving.
    """
    if slow_begin_m <= hard_stop_m or hard_stop_m <= 0:
        raise ValueError('BAD_SLOWDOWN_CONFIG')
    hx = config['footprint_half_x'] + config['safety_margin']
    hy = config['footprint_half_y'] + config['safety_margin']
    nearest = float('inf')
    for scan in scans:
        result = inspect_scan(
            scan, config['laser_x'], config['laser_y'], config['laser_yaw'],
            config['body_half_x'], config['body_half_y'],
            config['trusted_self_rectangles'], config['min_fov_deg'])
        # Rear blind spots must not silently become clear, but for straight
        # forward movement the original guard requires only front sectors.
        # Match that policy rather than unnecessarily demanding 360 degrees.
        if (result['reason'] in ('SCAN_METADATA_INVALID', 'SCAN_FOV_INCOMPLETE')
                or not movement_coverage(result, 0.10, 0.0)['coverage_clear']):
            return 0.0
        for x, y in result['points']:
            if x >= hx and abs(y) <= hy:
                nearest = min(nearest, x - hx)
    if nearest >= slow_begin_m:
        return 1.0
    if nearest <= hard_stop_m:
        return 0.0
    # Gradually reduce from 100% toward a 25% creep near the hard-stop zone.
    fraction = (nearest - hard_stop_m) / (slow_begin_m - hard_stop_m)
    return 0.25 + 0.75 * fraction


# AMR_NAV_FRONT_REACTIVE_V2
# A lightweight, map-independent bypass layer for NAV commands. This does not
# replace Nav2 planning: when the local forward corridor is free the *original*
# Nav2 (v,w) is forwarded unchanged. Only measured LiDAR points AHEAD OF THE
# CURRENT FRONT EDGE may cause a detour. Rear and chassis returns never take
# part in NAV avoidance, including during reverse and pure spin.
def nav_front_points(scan, cfg, max_ahead_m=1.10):
    """Return sampled external front returns in base_link, no rear scan input.

    Never turn NaN or self reflection into an obstacle. Unknown rays are not
    called FREE either; Nav2's live costmap remains responsible for them.
    """
    if (scan is None or scan.header.frame_id != 'laser_frame' or
            len(scan.ranges) < 30 or
            not all(math.isfinite(float(v)) for v in
                    (scan.angle_min, scan.angle_increment,
                     scan.range_min, scan.range_max)) or
            abs(scan.angle_increment) < 1e-7 or
            scan.range_min <= 0.0 or scan.range_min >= scan.range_max):
        return None
    front = cfg['footprint_half_x']
    lyaw = cfg['laser_yaw']
    c, si = math.cos(lyaw), math.sin(lyaw)
    lx, ly = cfg['laser_x'], cfg['laser_y']
    # 3 cm voxel grid removes repeated beam returns without deleting the
    # closest point of each cell. On Orange Pi this bounds 20-Hz CPU load.
    grid = {}
    for i, r in enumerate(scan.ranges):
        if not (math.isfinite(r) and scan.range_min <= r <= scan.range_max):
            continue
        a = scan.angle_min + scan.angle_increment * i
        if math.cos(a + lyaw) < -1e-9:
            continue
        px, py = r * math.cos(a), r * math.sin(a)
        x = lx + c * px - si * py
        # IMPORTANT: rear half-plane, body points and returns behind the front
        # edge are excluded before ANY steering/slowdown calculation.
        if x <= front + 0.005 or x > front + max_ahead_m:
            continue
        y = ly + si * px + c * py
        if abs(y) > 0.95:
            continue
        key = (int(x / 0.03), int(y / 0.03))
        old = grid.get(key)
        if old is None or x < old[0]:
            grid[key] = (x, y)
    return tuple(grid.values())


def nav_nearest_front_gap(points, half_x, half_y):
    """Clearance from leading edge, only for obstacles on straight corridor."""
    return min((x-half_x for x, y in points if abs(y) <= half_y),
               default=float('inf'))



class ScanGuard(Node):
    def __init__(self):
        super().__init__('scan_guard')
        # Defaults are deliberately fail-closed, including geometry_verified.
        self.declare_parameter('motion_enabled', False)
        self.declare_parameter('geometry_verified', False)
        self.declare_parameter('front_stop_m', 0.20)
        self.declare_parameter('rear_stop_m', 0.38)
        self.declare_parameter('turn_stop_m', 0.50)
        self.declare_parameter('scan_timeout_s', 0.50)
        self.declare_parameter('odom_timeout_s', 0.50)
        self.declare_parameter('command_timeout_s', 0.35)
        self.declare_parameter('storage_linear_decel_mps2', 0.16)
        self.declare_parameter('storage_angular_decel_radps2', 0.30)
        self.declare_parameter('adaptive_slowdown_enabled', True)
        self.declare_parameter('front_slow_begin_m', 0.60)
        self.declare_parameter('clear_scans_required', 4)
        self.declare_parameter('clear_scans_max_age_s', 1.2)
        self.declare_parameter('min_scan_fov_deg', 170.0)
        # Verified URDF geometry, not yet physically checked on the live AMR.
        self.declare_parameter('laser_x_m', DEFAULT_LASER_X)
        self.declare_parameter('laser_y_m', DEFAULT_LASER_Y)
        self.declare_parameter('laser_yaw_rad', DEFAULT_LASER_YAW)
        self.declare_parameter('physical_length_m', 0.30)
        self.declare_parameter('physical_width_m', 0.278)
        # Loaded envelope matches the virtual warehouse's pallet width.
        # navigation.launch.py supplies the shared warehouse dimensions.
        self.declare_parameter('footprint_length_m', 0.38)
        self.declare_parameter('footprint_width_m', 0.46)
        self.declare_parameter('safety_margin_m', 0.10)
        # Narrow-body docking only: 27.8 cm chassis in 36 cm pallet opening.
        # Actual side clearance is 4.1 cm per side; keep 1.5 cm as geometric
        # reserve while DockRobot controls a CONFIRMED empty AMR.
        # Normal navigation and loaded motion retain the original 10 cm margin.
        self.declare_parameter('dock_empty_safety_margin_m', 0.015)
        self.declare_parameter('trajectory_horizon_s', 1.7)
        # Legacy narrow masks remain accepted for compatibility, but the
        # entire known physical chassis envelope is automatically ignored.
        self.declare_parameter('self_reflection_mask_verified', False)
        self.declare_parameter('self_reflection_rectangles', '')
        # Nav2 owns steering; this guard checks the requested braking arc.
        self.declare_parameter('nav_front_slow_m', 0.10)
        self.declare_parameter('nav_front_avoid_margin_m', 0.015)

        self.scan = None
        self.scan_at = None
        self.scan_stamp = None
        self.recent_scans = deque(maxlen=8)
        # Observability only: LiDAR keeps publishing to SLAM during all turns.
        self.scan_received_count = 0
        self.scan_filtered_published_count = 0
        self.scan_filtered_last_pub_at = None
        self.odom_at = None
        # DockRobot follows IEKF odom; use the SAME odom frame for guidance.
        # This does not replace /wheel/odom freshness for ScanGuard motion.
        self.dock_robot_odom = None
        self.dock_robot_odom_at = None
        self.locked_dock_goal = None
        self.locked_dock_goal_at = None
        self.lidar_dock_corridor_odom = None
        self.lidar_dock_corridor_at = None
        self.lidar_dock_corridor_source = None
        self.lidar_dock_corridor_scan_age_s = None
        self.cmd_at = None
        self.cmd = Twist()
        self.supervised_maneuver = 'NONE'
        self.supervised_at = None
        # Cargo is reported by the ESP32 bridge. Unknown cargo always uses the
        # large, loaded shape; an empty shape is used only after EMPTY + BOTTOM.
        self.bridge_cargo = 'UNKNOWN'
        self.bridge_lift_pos = 'UNKNOWN'
        self.motion_mode = 'STOP'
        self.task_state = 'UNKNOWN'
        self.pick_predock_axis_active = False
        self.nav_front_cache_key = None
        self.nav_front_cache_points = None
        self.footprint_profile_last = None
        self.footprint_publish_at = -1e9
        self.last_state = None
        self.last_diag = 0.0
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        # Filter self reflections for SLAM/Nav2 and carried posts for the guard.
        self.filtered_scan_pub = self.create_publisher(
            LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.nav_front_scan_pub = self.create_publisher(
            LaserScan, '/scan_nav_front', qos_profile_sensor_data)
        self.mapping_self_hits_last = 0
        self.mapping_cargo_hits_last = 0
        self.cargo_filter_active = False
        self.carried_pallet_pose = (-.045, 0., 0.)
        self.create_subscription(Odometry, '/wheel/odom', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/iekf/odom', self.on_iekf_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/robot_task/pallet_dock_pose',
                                 self.on_dock_goal, 10)
        self.create_subscription(String, '/robot_task/pallet_lidar_corridor',
                                 self.on_lidar_dock_corridor, 10)
        self.create_subscription(Twist, '/cmd_vel_nav_candidate', self.on_cmd, 10)
        self.create_subscription(String, '/robot_task/supervised_maneuver',
                                 self.on_supervised, 10)
        self.create_subscription(String, '/robot_base/status',
                                 self.on_base_status, 10)
        self.create_subscription(String, '/robot_task/motion_mode',
                                 self.on_motion_mode, 10)
        # Identify NAV_SLOT specifically; other Nav2 movements retain the
        # existing ScanGuard policy and are not altered by this fix.
        self.create_subscription(String, '/robot_task/status',
                                 self.on_task_status, 10)
        # Nav2 Humble Costmap2DROS subscribes to <costmap>/footprint (Polygon).
        # Update BOTH maps: DWB/LocalDock and global planning share the same
        # shape as ScanGuard, without replacing the costmap obstacle layers.
        self.local_footprint_pub = self.create_publisher(
            Polygon, '/local_costmap/footprint', 10)
        self.global_footprint_pub = self.create_publisher(
            Polygon, '/global_costmap/footprint', 10)
        self.footprint_profile_pub = self.create_publisher(
            String, '/safety/footprint_profile', 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.final_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/safety/lidar_status', 10)
        self.detail = self.create_publisher(String, '/safety/lidar_guard_detail', 10)
        self.create_timer(0.05, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def p(self, name):
        return self.get_parameter(name).value

    def on_scan(self, msg):
        # Always process/publish LiDAR for SLAM, independent of linear/angular
        # velocity or supervised SPIN/REVERSE mode. Only motion gating changes.
        # A repeated scan stamp must not count as a second independent scan.
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == (0, 0) or stamp == self.scan_stamp:
            return
        at = self.now()
        self.scan_stamp = stamp
        self.scan_at = at
        self.scan_received_count += 1
        motion_scan = msg
        carrying = (self.bridge_cargo == 'CARRY' and
                    self.bridge_lift_pos == 'TOP_CONFIRMED' and
                    self.p('geometry_verified'))
        if carrying != self.cargo_filter_active:
            self.recent_scans.clear()  # do not mix pre-lift/post-drop histories
            self.nav_front_cache_key = None
            self.cargo_filter_active = carrying
        self.mapping_cargo_hits_last = 0
        if self.p('geometry_verified'):
            try:
                laser = (float(self.p('laser_x_m')), float(self.p('laser_y_m')),
                         float(self.p('laser_yaw_rad')))
                if carrying and msg.header.frame_id == 'laser_frame':
                    motion_scan, self.mapping_cargo_hits_last = remove_carried_pallet_returns(
                        msg, *laser, self.carried_pallet_pose)
                filtered, count = remove_verified_chassis_returns(
                    motion_scan, *laser,
                    float(self.p('physical_length_m')) / 2.0,
                    float(self.p('physical_width_m')) / 2.0)
                self.mapping_self_hits_last = count
                self.filtered_scan_pub.publish(filtered)
                self.nav_front_scan_pub.publish(forward_ray_scan(
                    filtered, float(self.p('laser_yaw_rad'))))
                self.scan_filtered_published_count += 1
                self.scan_filtered_last_pub_at = at
            except (ValueError, TypeError, OverflowError) as exc:
                self.get_logger().warn('SCAN_FILTER_REJECTED: ' + str(exc),
                                       throttle_duration_sec=5.0)
        # The guard uses its original body filter plus the same cargo-only mask.
        # The physical raw topic remains available to docking/survey and RViz.
        self.scan = motion_scan
        self.recent_scans.append((at, motion_scan))

    def on_odom(self, msg):
        self.odom_at = self.now()

    @staticmethod
    def msg_yaw(q):
        return math.atan2(2.0*(q.w*q.z+q.x*q.y),
                          1.0-2.0*(q.y*q.y+q.z*q.z))

    def on_iekf_odom(self, msg):
        if msg.header.frame_id != 'odom':
            return
        pos, orient = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (pos.x, pos.y, self.msg_yaw(orient))
        if all(map(math.isfinite, pose)):
            self.dock_robot_odom = pose
            self.dock_robot_odom_at = self.now()

    def on_dock_goal(self, msg):
        if msg.header.frame_id != 'odom':
            return
        pos, orient = msg.pose.position, msg.pose.orientation
        pose = (pos.x, pos.y, self.msg_yaw(orient))
        if all(map(math.isfinite, pose)):
            self.locked_dock_goal = pose
            self.locked_dock_goal_at = self.now()

    def on_lidar_dock_corridor(self, msg):
        """Only the LiDAR-verified, Pn-associated inner opening from TaskManager.

        Heartbeat repeats the last verified measurement on P1 occlusion,
        but the actual observed age is preserved for diagnostics.
        """
        try:
            data = json.loads(msg.data)
            if data.get('frame_id') != 'odom':
                return
            face = tuple(float(v) for v in data['face_odom'])
            width = float(data['inner_width_m'])
            sid = int(data['source_id'])
            age = float(data['lidar_measurement_age_s'])
            if (len(face) != 3 or not all(map(math.isfinite, face)) or
                    not math.isfinite(width) or not math.isfinite(age) or
                    not 0.29 <= width <= 0.50 or age < 0.0 or sid < 1):
                return
            self.lidar_dock_corridor_odom = (*face, width)
            self.lidar_dock_corridor_source = sid
            self.lidar_dock_corridor_at = self.now()
            self.lidar_dock_corridor_scan_age_s = age
        except (ValueError, TypeError, KeyError, OverflowError, AttributeError):
            return

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_at = self.now()

    def on_base_status(self, msg):
        # Keep in sync with the same ESP32-proven cargo/lift state that Task
        # Manager uses to decide when lifting is permitted. Do not infer EMPTY
        # merely from a low lift limit, or from an active dock action.
        values = {}
        for token in msg.data.split():
            if '=' in token:
                key, val = token.split('=', 1)
                values[key] = val
        was_carry = (self.bridge_cargo == 'CARRY' and
                     self.bridge_lift_pos == 'TOP_CONFIRMED')
        self.bridge_cargo = values.get('cargo', 'UNKNOWN')
        self.bridge_lift_pos = values.get('lift_pos', 'UNKNOWN')
        is_carry = (self.bridge_cargo == 'CARRY' and
                    self.bridge_lift_pos == 'TOP_CONFIRMED')
        if is_carry and not was_carry:
            now = self.now()
            face = self.lidar_dock_corridor_odom if (
                self.lidar_dock_corridor_at is not None and
                0 <= now-self.lidar_dock_corridor_at <= 15.) else None
            robot = self.dock_robot_odom if (
                self.dock_robot_odom_at is not None and
                0 <= now-self.dock_robot_odom_at <= .65) else None
            self.carried_pallet_pose = carried_pose_from_face(face, robot)
            self.get_logger().info('CARRIED_PALLET_MASK: x=%+.3fm y=%+.3fm yaw=%+.2fdeg' % (
                self.carried_pallet_pose[0],self.carried_pallet_pose[1],
                math.degrees(self.carried_pallet_pose[2])))
        elif was_carry and not is_carry:
            self.get_logger().info('CARRIED_PALLET_MASK_OFF')
        if was_carry != is_carry:
            self.nav_front_cache_key = None

    def on_motion_mode(self, msg):
        if msg.data in ('STOP', 'NAV', 'DOCK', 'DOCK_NAV2'):
            self.motion_mode = msg.data

    def on_task_status(self, msg):
        try:
            payload = json.loads(msg.data)
            self.task_state = str(payload.get('state', 'UNKNOWN'))
            self.pick_predock_axis_active = bool(payload.get('pick_predock_axis_active', False)) and self.task_state == 'NAV_TO_PICK_STANDOFF'
        except (ValueError, TypeError, AttributeError):
            self.task_state = 'UNKNOWN'
            self.pick_predock_axis_active = False

    def storage_nav_guard(self, now, command, cfg, detail, require_live_scan=True, docking=False):
        """Forward live scan safety only; Nav2 owns path avoidance and rejoin.

        No fixed standoff, coverage quorum, stale historical scans or second
        steering algorithm. Preserve the selected curvature and let DWB/global
        replanning select an alternate path when a collision is measured.
        """
        out = Twist()
        v, w = float(command.linear.x), float(command.angular.z)
        detail['lidar_motion_policy'] = ('DOCK_FRONT_SINGLE_PATH_OWNER' if docking else
                                         'STORAGE_NAV2_SINGLE_PATH_OWNER')
        detail['guard_input_v_mps'] = v
        detail['guard_input_w_radps'] = w
        detail['fixed_front_standoff_active'] = False
        detail['rear_collision_checks_active'] = False
        detail['front_coverage_gates_nav'] = False
        if v <= 1e-4:
            out.linear.x, out.angular.z = v, w
            return out, 'STORAGE_NAV2_NONFORWARD'
        if self.scan is None or self.scan_at is None or now-self.scan_at > self.p('scan_timeout_s'):
            return (out, 'STORAGE_LIVE_SCAN_STALE') if require_live_scan else (command, 'NAV_SCAN_UNAVAILABLE_NAV2_CONTROL')
        key = (self.scan_stamp, docking, cfg['footprint_half_x'], cfg['laser_x'],
               cfg['laser_y'], cfg['laser_yaw'])
        if key != self.nav_front_cache_key:
            self.nav_front_cache_points = (dock_front_points(self.scan, cfg) if docking
                                           else nav_front_points(self.scan, cfg))
            self.nav_front_cache_key = key
        points = self.nav_front_cache_points
        if points is None:
            return (out, 'STORAGE_LIVE_SCAN_INVALID') if require_live_scan else (command, 'NAV_SCAN_INVALID_NAV2_CONTROL')
        hx, hy = cfg['footprint_half_x'], cfg['footprint_half_y']
        # Check only the physically traversable braking arc, not a long
        # lookahead that can extend beyond the terminal placement pose.
        # Deceleration comes from the existing velocity smoother configuration.
        margin = (cfg['safety_margin'] if docking else
                  float(self.p('nav_front_avoid_margin_m')))
        def braking_collision(vv, ww):
            a = abs(float(self.p('storage_linear_decel_mps2')))
            alpha = abs(float(self.p('storage_angular_decel_radps2')))
            if a <= 0.0 or alpha <= 0.0:
                return True
            horizon = float(self.p('command_timeout_s')) + max(abs(vv)/a, abs(ww)/alpha)/2.0
            return collides_on_path(points, vv, ww, hx, hy, margin,
                                    horizon, 0.0, 0.0, 0.0)
        gap = nav_nearest_front_gap(points, hx, hy+margin)
        detail['nav_nearest_forward_gap_m'] = round(gap, 3) if math.isfinite(gap) else None
        if not braking_collision(v, w):
            out.linear.x, out.angular.z = v, w
            detail['speed_mode'] = 'PASS'
            return out, 'STORAGE_NAV2_PATH_CLEAR'
        # Evaluate a shorter physically traversed arc at reduced speed,
        # only near a measured obstacle. No alternate angular command.
        slow = float(self.p('nav_front_slow_m'))
        if 0.0 < gap <= slow:
            scale = max(0.0, min(1.0, gap/slow))
            if not braking_collision(v*scale, w*scale):
                out.linear.x, out.angular.z = v*scale, w*scale
                detail['speed_mode'] = 'SLOW'
                return out, 'STORAGE_NAV2_PATH_SLOW'
        detail['speed_mode'] = 'STOP'
        return out, 'STORAGE_NAV2_PATH_COLLISION_REPLAN'

    def active_footprint(self):
        # The source of truth is ESP32 cargo state; changes in robot heading,
        # face pose, or which pallet legs are currently visible do NOT switch
        # the footprint. These are static physical geometry values in base_link.
        unloaded = (self.bridge_cargo == 'EMPTY' and
                    self.bridge_lift_pos == 'BOTTOM_CONFIRMED')
        dock_empty = unloaded and self.motion_mode == 'DOCK_NAV2'
        # Measured bare chassis is 0.30 m in every unloaded mode.
        # Keep the loaded navigation envelope (cargo may not be centred).
        length = (float(self.p('physical_length_m')) if unloaded
                  else float(self.p('footprint_length_m')))
        width = (float(self.p('physical_width_m')) if unloaded
                 else float(self.p('footprint_width_m')))
        margin = (float(self.p('dock_empty_safety_margin_m')) if dock_empty
                  else float(self.p('safety_margin_m')))
        profile = 'EMPTY_DOCK' if dock_empty else 'EMPTY' if unloaded else 'LOADED'
        return profile, length, width, margin

    def publish_costmap_footprint(self, now, geometry):
        profile, length, width, margin = geometry
        # The margin belongs to ScanGuard's swept geometry. Nav2 uses its
        # existing footprint_padding (1 cm in the reviewed configuration).
        poly = Polygon()
        for x, y in ((length/2, width/2), (length/2, -width/2),
                     (-length/2, -width/2), (-length/2, width/2)):
            point = Point32()
            point.x = float(x)
            point.y = float(y)
            poly.points.append(point)
        identity = (profile, length, width, margin)
        if (identity == self.footprint_profile_last and
                now - self.footprint_publish_at < 1.0):
            return
        self.local_footprint_pub.publish(poly)
        self.global_footprint_pub.publish(poly)
        self.footprint_profile_pub.publish(String(data=json.dumps({
            'profile': profile,
            'bridge_cargo': self.bridge_cargo,
            'bridge_lift_pos': self.bridge_lift_pos,
            'motion_mode': self.motion_mode,
            'length_m': round(length, 4),
            'width_m': round(width, 4),
            'scan_guard_margin_m': round(margin, 4),
        })))
        if identity != self.footprint_profile_last:
            self.get_logger().info(
                f'ACTIVE_FOOTPRINT: profile={profile} '
                f'length={length:.3f} width={width:.3f} '
                f'guard_margin={margin:.3f}')
        self.footprint_profile_last = identity
        self.footprint_publish_at = now

    def cfg(self, active_footprint=None):
        # Reject impossible or misleading geometry rather than silently clamp.
        physical_x = float(self.p('physical_length_m')) / 2
        physical_y = float(self.p('physical_width_m')) / 2
        _, footprint_length, footprint_width, active_margin = (
            active_footprint if active_footprint is not None
            else self.active_footprint())
        footprint_x = footprint_length / 2
        footprint_y = footprint_width / 2
        values = [physical_x, physical_y, footprint_x, footprint_y,
                  active_margin,
                  float(self.p('trajectory_horizon_s')),
                  float(self.p('laser_x_m')), float(self.p('laser_y_m')),
                  float(self.p('laser_yaw_rad')),
                  float(self.p('front_stop_m')),
                  float(self.p('rear_stop_m')),
                  float(self.p('turn_stop_m')),
                  float(self.p('min_scan_fov_deg'))]
        if not all(map(math.isfinite, values)) or min(values[:6]) <= 0:
            raise ValueError('BAD_GEOMETRY')
        if (footprint_x < physical_x or footprint_y < physical_y or
                float(self.p('safety_margin_m')) < 0.05 or
                active_margin <= 0.0 or
                float(self.p('trajectory_horizon_s')) < 1.0 or
                min(values[9:12]) < 0.1 or
                not 160 <= self.p('min_scan_fov_deg') <= 360):
            raise ValueError('UNSAFE_GEOMETRY_SETTINGS')
        mask_text = str(self.p('self_reflection_rectangles'))
        mask_verified = bool(self.p('self_reflection_mask_verified'))
        if mask_text.strip() and not mask_verified:
            raise ValueError('SELF_MASK_UNVERIFIED')
        masks = parse_self_rectangles(mask_text, physical_x, physical_y) if mask_verified else ()
        return dict(laser_x=values[6], laser_y=values[7], laser_yaw=values[8],
                    body_half_x=physical_x, body_half_y=physical_y,
                    footprint_half_x=footprint_x, footprint_half_y=footprint_y,
                    safety_margin=values[4], horizon_s=values[5],
                    front_stop_m=values[9], rear_stop_m=values[10],
                    turn_stop_m=values[11], min_fov_deg=values[12],
                    trusted_self_rectangles=masks)

    def on_supervised(self, msg):
        if msg.data in ('REVERSE', 'SPIN', 'NONE'):
            self.supervised_maneuver = msg.data
            self.supervised_at = self.now()
        else:
            self.supervised_maneuver = 'NONE'
            self.supervised_at = None

    def step(self):
        now = self.now()
        active_footprint = self.active_footprint()
        output = Twist()  # Never forward stale/nonfinite commands.
        reason = 'DISARMED'
        detail = {'motion_enabled': bool(self.p('motion_enabled')),
                  'geometry_verified': bool(self.p('geometry_verified')),
                  'scans_buffered': len(self.recent_scans),
                  'scan_recent': self.scan_at is not None and
                                 now - self.scan_at <= self.p('scan_timeout_s'),
                  # These counters confirm /scan_filtered keeps flowing during
                  # SPIN and REVERSE; they do not claim SLAM has updated a map.
                  'scan_received_count': self.scan_received_count,
                  'scan_filtered_published_count': self.scan_filtered_published_count,
                  'scan_filtered_recent': self.scan_filtered_last_pub_at is not None and
                                          now - self.scan_filtered_last_pub_at <=
                                          self.p('scan_timeout_s'),
                  'lidar_collision_gate_active':
                      math.isfinite(self.cmd.linear.x) and self.cmd.linear.x > 1e-4}
        try:
            config = self.cfg(active_footprint)
            # DockRobot already controls an empty chassis inside the frozen
            # P1 opening. The normal fixed front bumper standoff (0.48 m)
            # makes that approach impossible: pallet legs remain nearby even
            # when the commanded curved path has enough clearance.
            #
            # Remove ONLY this redundant fixed-front-range gate while
            # EMPTY_DOCK is active. The independent swept-footprint collision
            # test uses the measured forward returns and short braking arc;
            # missing angular coverage is diagnostic, not a motion gate.
            dock_corridor_profile = (active_footprint[0] == 'EMPTY_DOCK')
            if dock_corridor_profile:
                config['front_stop_m'] = 0.0
            # Publish only validated geometry, including to both Nav2 maps.
            self.publish_costmap_footprint(now, active_footprint)
            detail['footprint_profile'] = active_footprint[0]
            detail['footprint_length_m'] = active_footprint[1]
            detail['footprint_width_m'] = active_footprint[2]
            detail['safety_margin_m'] = config['safety_margin']
            axis_nav = self.task_state in ('NAV_SLOT', 'DOCK_SLOT') or self.pick_predock_axis_active
            detail['storage_front_profile'] = self.task_state in ('NAV_SLOT', 'DOCK_SLOT')
            detail['precise_axis_nav_profile'] = axis_nav
            detail['fixed_front_standoff_active'] = not (dock_corridor_profile or axis_nav)
            detail['front_standoff_m'] = round(config['front_stop_m'], 3)
            detail['swept_footprint_check_active'] = True
            config['supervised_maneuver'] = (
                self.supervised_maneuver
                if self.supervised_at is not None and
                   0 <= now - self.supervised_at <= 0.20 else 'NONE')
            detail['supervised_maneuver'] = config['supervised_maneuver']
            detail['mapping_self_hits_filtered'] = self.mapping_self_hits_last
            detail['mapping_cargo_hits_filtered'] = self.mapping_cargo_hits_last
            detail['cargo_filter_active'] = self.cargo_filter_active
            detail['cargo_filter_pose_base'] = list(self.carried_pallet_pose) if self.cargo_filter_active else None
            if self.scan is not None:
                # Diagnostics run even while DISARMED. No motion needed.
                current = inspect_scan(self.scan, config['laser_x'], config['laser_y'],
                                       config['laser_yaw'], config['body_half_x'],
                                       config['body_half_y'],
                                       config['trusted_self_rectangles'],
                                       config['min_fov_deg'])
                detail['scan_valid'] = bool(current['valid'])
                detail['scan_reason'] = current['reason']
                # Report per-angle NaN holes even when global clearance is invalid.
                # Index 0 = robot -180..-150 deg; index 6 = 0..30 deg.
                if 'zone_nan' in current:
                    for key in ('zone_total', 'zone_hits', 'zone_inf', 'zone_nan',
                                'zone_body_ignored',
                                'zone_other_invalid', 'zone_observed_ratio',
                                'missing_zones', 'sparse_zones',
                                'min_sector_observation_ratio'):
                        detail[key] = current[key]
                    detail['near_body_unknown_count'] = 0
                    detail['body_hits_ignored_count'] = len(current['body_hits_ignored'])
                    detail['external_points'] = len(current['points'])
                    detail['self_masked_count'] = current['self_masked_count']
                    # Forward sector coverage is diagnostic for every mode;
                    # docking and navigation use measured front points instead.
                    front_coverage = movement_coverage(current, 0.10, 0.0)
                    detail['front_coverage_valid'] = front_coverage['coverage_clear']
                    detail['front_coverage_reason'] = front_coverage['coverage_reason']
                    detail['front_required_zones'] = front_coverage['required_zones']
                    # Legacy field reports front-only coverage diagnostics.
                    detail['reverse_turn_coverage_valid'] = front_coverage['coverage_clear']
                    detail['lidar_motion_policy'] = 'FRONT_ONLY'
                    forward_hits = [(x, y) for x, y in current['points'] if x >= 0.0]
                    # Explicit +Inf means no measured obstacle within range.
                    detail['nearest_external_center_m'] = (
                        round(min(map(lambda q: math.hypot(*q), forward_hits)), 3)
                        if forward_hits else float(self.scan.range_max)
                        if front_coverage['coverage_clear'] else None)
            if not self.p('motion_enabled'):
                pass
            elif (self.motion_mode == 'NAV' or
                  (dock_corridor_profile and self.cmd.linear.x > 1e-4) or
                  (self.motion_mode == 'DOCK' and self.task_state in ('NAV_SLOT', 'DOCK_SLOT')
                   and active_footprint[0] == 'LOADED')):
                # All Nav2 travel states, including NAV_SLOT, use *only*
                # measured external FRONT returns for local bypass. A clear
                # path receives the identical Nav2 command; no secondary
                # standoff, four-scan delay, rear-sector or odom gate.
                if self.motion_mode != 'NAV' and not self.p('geometry_verified'):
                    reason = 'GEOMETRY_UNVERIFIED'
                elif (self.motion_mode != 'NAV' and (self.odom_at is None or
                        now-self.odom_at > self.p('odom_timeout_s'))):
                    reason = 'ODOM_STALE'
                elif self.cmd_at is None or now - self.cmd_at > self.p('command_timeout_s'):
                    reason = 'CMD_STALE'
                else:
                    vals = (self.cmd.linear.x, self.cmd.linear.y,
                            self.cmd.linear.z, self.cmd.angular.x,
                            self.cmd.angular.y, self.cmd.angular.z)
                    if not all(map(math.isfinite, vals)):
                        reason = 'INVALID_COMMAND'
                    elif any(abs(v) > 0.001 for v in vals[1:5]):
                        reason = 'UNSUPPORTED_COMMAND'
                    else:
                        command = self.cmd
                        if dock_corridor_profile:
                            command = Twist()
                            command.linear.x = max(0.0, min(0.12, self.cmd.linear.x))
                            command.angular.z = max(-0.50, min(0.50, self.cmd.angular.z))
                            detail['dock_avoidance'] = 'CONTROLLER_OWNS_AXIS'
                        output, reason = self.storage_nav_guard(
                            now, command, config, detail,
                            require_live_scan=axis_nav or dock_corridor_profile,
                            docking=dock_corridor_profile)
                        if dock_corridor_profile:
                            reason = reason.replace('STORAGE_', 'DOCK_', 1)
                            detail['front_coverage_gates_dock'] = False
                            detail['clearance_scans_used'] = 1
                        if self.motion_mode == 'DOCK':
                            detail['lidar_motion_policy'] = 'STORAGE_AXIS_SINGLE_OWNER'
            elif not self.p('geometry_verified'):
                reason = 'GEOMETRY_UNVERIFIED'
            elif self.odom_at is None or now - self.odom_at > self.p('odom_timeout_s'):
                reason = 'ODOM_STALE'
            elif self.cmd_at is None or now - self.cmd_at > self.p('command_timeout_s'):
                reason = 'CMD_STALE'
            elif self.cmd.linear.x <= 1e-4:
                # Only FORWARD motion uses LiDAR obstacle avoidance.
                # Pure pivots and reverses have no rear-scanning requirement;
                # keep normal motion/geometry/odom/command freshness gates.
                vals = [self.cmd.linear.x, self.cmd.linear.y,
                        self.cmd.linear.z, self.cmd.angular.x,
                        self.cmd.angular.y, self.cmd.angular.z]
                if not all(map(math.isfinite, vals)):
                    reason = 'INVALID_COMMAND'
                elif any(abs(val) > 0.001 for val in vals[1:5]):
                    reason = 'UNSUPPORTED_COMMAND'
                else:
                    linear = max(-0.08, min(0.0, self.cmd.linear.x))
                    angular = max(-0.50, min(0.50, self.cmd.angular.z))
                    if config['supervised_maneuver'] == 'REVERSE':
                        # The retrace controller owns the reverse speed (up to
                        # the existing overall 0.08 m/s bound above).
                        # No additional 0.035 m/s clamp or rear LiDAR gate.
                        angular = max(-0.12, min(0.12, angular))
                    elif config['supervised_maneuver'] == 'SPIN' and abs(linear) <= 1e-4:
                        # Retain the existing bounded-pivot angular limit.
                        angular = max(-0.35, min(0.35, angular))
                    output.linear.x = linear
                    output.angular.z = angular
                    # NO_SCAN means no obstacle gating, NOT sensor shutdown.
                    # on_scan() still forwards filtered scans to SLAM.
                    reason = ('REVERSE_NO_SCAN' if linear < -1e-4 else
                              'SPIN_NO_SCAN' if abs(angular) > 1e-4 else
                              'STOP_NO_SCAN')
                    detail['lidar_motion_policy'] = 'FORWARD_ONLY'
                    detail['rear_collision_checks_active'] = False
                    detail['swept_footprint_check_active'] = False
                    detail['speed_scale'] = 1.0
                    detail['speed_mode'] = 'PASS'
            elif self.scan_at is None or now - self.scan_at > self.p('scan_timeout_s'):
                reason = 'SCAN_STALE'
            else:
                components = [self.cmd.linear.x, self.cmd.linear.y, self.cmd.linear.z,
                              self.cmd.angular.x, self.cmd.angular.y, self.cmd.angular.z]
                if not all(map(math.isfinite, components)):
                    reason = 'INVALID_COMMAND'
                elif any(abs(v) > 0.001 for v in components[1:5]):
                    reason = 'UNSUPPORTED_COMMAND'
                elif not self.scan or self.scan.header.frame_id != 'laser_frame':
                    reason = 'SCAN_FRAME_UNVERIFIED'
                else:
                    linear = max(-0.08, min(0.12, self.cmd.linear.x))
                    angular = max(-0.50, min(0.50, self.cmd.angular.z))
                    if config['supervised_maneuver'] == 'REVERSE':
                        linear = min(0.0, linear)
                        angular = max(-0.12, min(0.12, angular))
                    elif config['supervised_maneuver'] == 'SPIN':
                        linear = 0.0
                        angular = max(-0.35, min(0.35, angular))
                    # Preserve the existing four-independent-scan debounce.
                    # Select the highest collision-free speed ratio across ALL
                    # recent scans, instead of abruptly zeroing when only the
                    # full-speed predicted trajectory is unsafe.
                    required = int(self.p('clear_scans_required'))
                    max_age = float(self.p('clear_scans_max_age_s'))
                    if not 2 <= required <= 8 or not 0.5 <= max_age <= 3.0:
                        reason = 'CLEARANCE_CONFIG_INVALID'
                    else:
                        frames = [(t, s) for t, s in self.recent_scans
                                  if now - t <= max_age]
                        frames = frames[-required:]
                        if len(frames) < required:
                            reason = 'CLEARANCE_VERIFYING'
                        else:
                            scale, reason = choose_safe_speed_scale(
                                [s for _, s in frames], linear, angular,
                                config,
                                adaptive=bool(self.p('adaptive_slowdown_enabled')))
                            # Proximity reduction acts only on approximately
                            # straight forward motion; curved avoidance remains
                            # under DWB trajectory choice and swept-path guard.
                            if (scale > 0.0 and linear > 0.005 and
                                    not dock_corridor_profile and
                                    abs(angular) <= 0.12 and
                                    bool(self.p('adaptive_slowdown_enabled'))):
                                proximity_ratio = front_proximity_ratio(
                                    [s for _, s in frames], config,
                                    float(self.p('front_slow_begin_m')),
                                    config['front_stop_m'])
                                detail['front_proximity_scale'] = round(proximity_ratio, 3)
                                scale = min(scale, proximity_ratio)
                                if scale > 0.0 and not all(
                                    evaluate_snapshot(s, linear * scale,
                                                      angular * scale, config)['clear']
                                    for _, s in frames):
                                    scale, reason = 0.0, 'PATH_BLOCKED'
                            # DOCK_NAV2 ONLY: when the usual command stalls
                            # against a nearby obstacle, search alternative
                            # short forward arcs. The locked center pose comes
                            # from Task Manager and the current frame from IEKF.
                            # All candidate arcs must satisfy the SAME raw
                            # LiDAR footprint and temporal-scan collision test.
                            detail['dock_avoidance'] = 'INACTIVE'
                            lidar_corridor = None
                            dock_corridor_fresh = (
                                self.lidar_dock_corridor_odom is not None and
                                self.lidar_dock_corridor_at is not None and
                                0.0 <= now-self.lidar_dock_corridor_at <= 0.45)
                            if (dock_corridor_profile and dock_corridor_fresh and
                                    dock_corridor_matches_goal(
                                        self.lidar_dock_corridor_odom,
                                        self.locked_dock_goal)):
                                lidar_corridor = self.lidar_dock_corridor_odom
                                if (self.dock_robot_odom is not None and
                                        self.dock_robot_odom_at is not None and
                                        now-self.dock_robot_odom_at <= 0.45):
                                    gaps = dock_lidar_side_clearances(
                                        self.dock_robot_odom, lidar_corridor,
                                        config['footprint_half_x'],
                                        config['footprint_half_y'],
                                        config['safety_margin'])
                                    if gaps is not None:
                                        gl, gr = gaps
                                        detail['dock_lidar_left_gap_m'] = round(gl, 4)
                                        detail['dock_lidar_right_gap_m'] = round(gr, 4)
                                        detail['dock_lidar_gap_diff_m'] = round(gl-gr, 4)
                                        detail['dock_lidar_inner_width_m'] = round(
                                            lidar_corridor[3], 4)
                                        detail['dock_lidar_source'] = (
                                            self.lidar_dock_corridor_source)
                                        detail['dock_lidar_age_s'] = round(
                                            self.lidar_dock_corridor_scan_age_s or 0.0, 2)
                            dock_goal_fresh = (self.locked_dock_goal is not None and
                                self.locked_dock_goal_at is not None and
                                0.0 <= now-self.locked_dock_goal_at <= 0.45)
                            dock_odom_fresh = (self.dock_robot_odom is not None and
                                self.dock_robot_odom_at is not None and
                                0.0 <= now-self.dock_robot_odom_at <= 0.45)
                            outside_alignment = False
                            if lidar_corridor is not None and dock_odom_fresh:
                                fx, fy, fyaw, _ = lidar_corridor
                                rx, ry, _ = self.dock_robot_odom
                                face_gap = (fx-rx)*math.cos(fyaw) + (fy-ry)*math.sin(fyaw)
                                # Same outside boundary as OpenNav. Inside,
                                # apply collision speed scaling but do not
                                # invent a second steering command.
                                outside_alignment = face_gap > 0.35
                                detail['dock_face_gap_m'] = round(face_gap, 3)
                            if (dock_corridor_profile and outside_alignment and
                                    config['supervised_maneuver'] == 'NONE' and
                                    0.020 <= linear <= 0.120 and
                                    scale <= 0.55 and dock_goal_fresh and dock_odom_fresh):
                                goal_base = dock_goal_in_base(
                                    self.dock_robot_odom, self.locked_dock_goal)
                                if goal_base is not None:
                                    detail['dock_goal_base_x_m'] = round(goal_base[0], 3)
                                    detail['dock_goal_base_y_m'] = round(goal_base[1], 3)
                                    detail['dock_goal_yaw_error_deg'] = round(
                                        math.degrees(goal_base[2]), 2)
                                    alt = choose_dock_centered_avoidance(
                                        [s for _, s in frames], linear, angular,
                                        config, goal_base,
                                        robot_odom=self.dock_robot_odom,
                                        lidar_corridor=lidar_corridor)
                                    if alt is not None:
                                        output.linear.x, output.angular.z = alt
                                        reason = 'DOCK_CENTERED_AVOIDANCE'
                                        detail['dock_avoidance'] = 'ACTIVE'
                                        detail['dock_avoid_linear_mps'] = round(alt[0], 4)
                                        detail['dock_avoid_angular_radps'] = round(alt[1], 4)
                                        scale = 1.0
                                    else:
                                        detail['dock_avoidance'] = 'NO_SAFE_ARC'
                            detail['speed_scale'] = round(scale, 3)
                            detail['speed_mode'] = (
                                'AVOID' if reason == 'DOCK_CENTERED_AVOIDANCE' else
                                'SLOW' if 0.0 < scale < 1.0 else
                                'PASS' if scale == 1.0 else 'STOP')
                            if scale > 0.0 and reason != 'DOCK_CENTERED_AVOIDANCE':
                                # Keep the same instantaneous curvature so
                                # a reduced command does not steer robot into
                                # a different arc than the verified footprint.
                                output.linear.x = linear * scale
                                output.angular.z = angular * scale
        except (ValueError, TypeError, OverflowError) as exc:
            reason = str(exc) or 'GUARD_CONFIG_ERROR'
        self.pub.publish(output)
        self.final_pub.publish(output)
        status = String()
        status.data = reason
        self.status.publish(status)
        if now - self.last_diag >= 0.5:
            self.last_diag = now
            state = String()
            detail['state'] = reason
            detail['output_v_mps'] = float(output.linear.x)
            detail['output_w_radps'] = float(output.angular.z)
            state.data = json.dumps(detail, ensure_ascii=True, allow_nan=False)
            self.detail.publish(state)
        if reason != self.last_state:
            self.get_logger().warn('LiDAR safety: ' + reason)
            self.last_state = reason


def main(args=None):
    rclpy.init(args=args)
    node = ScanGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
