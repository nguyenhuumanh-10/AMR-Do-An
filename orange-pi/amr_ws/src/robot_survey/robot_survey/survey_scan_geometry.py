"""Pure LaserScan -> base_link point conversion, with caller-provided TF."""
import math


def laser_scan_to_base_xy(scan, tx, ty, yaw):
    """Transform each valid range exactly once; laser mounting yaw is TF-owned."""
    angle = float(scan.angle_min)
    step = float(scan.angle_increment)
    min_r = float(scan.range_min)
    max_r = float(scan.range_max)
    if not all(map(math.isfinite, (tx, ty, yaw, angle, step, min_r, max_r))):
        raise ValueError('NONFINITE_LIDAR_METADATA')
    if step == 0.0 or min_r <= 0.0 or max_r <= min_r:
        raise ValueError('INVALID_LIDAR_METADATA')
    ca, sa = math.cos(yaw), math.sin(yaw)
    points = []
    for raw in scan.ranges:
        try:
            r = float(raw)
        except (TypeError, ValueError, OverflowError):
            angle += step
            continue
        if math.isfinite(r) and min_r <= r <= max_r:
            lx, ly = r*math.cos(angle), r*math.sin(angle)
            x, y = tx + ca*lx - sa*ly, ty + sa*lx + ca*ly
            if math.isfinite(x) and math.isfinite(y):
                points.append((x, y))
        angle += step
    return points


def reproject_scan_to_image_base(points_scan_base, pose_scan_map, pose_image_map):
    """Rigidly transport LiDAR base_link XY from scan instant to image instant.

    Both base_link poses must be TF at their respective sensor timestamps.
    Camera detection bearing and LiDAR cluster gating now use ONE image pose.
    """
    sx, sy, sa = (float(v) for v in pose_scan_map[:3])
    ix, iy, ia = (float(v) for v in pose_image_map[:3])
    if not all(math.isfinite(v) for v in (sx, sy, sa, ix, iy, ia)):
        raise ValueError('NONFINITE_SENSOR_POSE')
    cs, ss = math.cos(sa), math.sin(sa)
    ci, si = math.cos(ia), math.sin(ia)
    out = []
    for px, py in points_scan_base:
        map_x = sx + cs * px - ss * py
        map_y = sy + ss * px + cs * py
        dx, dy = map_x - ix, map_y - iy
        out.append((ci * dx + si * dy, -si * dx + ci * dy))
    return out
