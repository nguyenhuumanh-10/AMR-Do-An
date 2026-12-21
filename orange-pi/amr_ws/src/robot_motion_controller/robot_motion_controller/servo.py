"""Differential-drive local servo math, no ROS dependency."""
import math

def body_goal_to_map(
    robot_x,
    robot_y,
    robot_yaw,
    rel_x,
    rel_y,
    rel_yaw
):
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)

    return (
        robot_x + c * rel_x - s * rel_y,
        robot_y + s * rel_x + c * rel_y,
        math.atan2(
            math.sin(robot_yaw + rel_yaw),
            math.cos(robot_yaw + rel_yaw)
        )
    )

def servo_to_target(
    x,
    y,
    yaw,
    max_v=0.035,
    max_w=0.25
):
    """
    Dieu khien vi tri tuong doi cho robot vi sai.

    x   : khoang cach tien
    y   : lech trai/phai
    yaw : sai lech huong

    Tra ve (v, w, done).
    """

    if not all(
        map(math.isfinite, (x, y, yaw))
    ):
        return 0.0, 0.0, False

    if (
        x < 0
        or x > 1.2
        or abs(y) > 0.35
        or abs(yaw) > 0.7
    ):
        return 0.0, 0.0, False

    if (
        x <= 0.02
        and abs(y) <= 0.015
        and abs(yaw) <= 0.04
    ):
        return 0.0, 0.0, True

    aim = math.atan2(
        y,
        max(x, 0.12)
    )

    w = max(
        -max_w,
        min(max_w, 1.3 * aim + 0.7 * yaw)
    )

    if (
        abs(aim) < 0.17
        and abs(yaw) < 0.20
    ):
        v = min(
            max_v,
            max(0.0, 0.5 * x)
        )
    else:
        v = 0.0

    return v, w, False



def storage_front_obstruction(points_base, x, y, front_edge, half_width,
                              wall_gap):
    """Nearest measured hit in the front corridor to the virtual drop goal.

    x,y are goal coordinates in the current robot frame. Only points ahead
    of the configured loaded front edge are considered. Do not use missing
    rays as proof of clearance; the independent motion guard owns that.
    """
    nearest = None
    for px, py in points_base:
        if not (math.isfinite(px) and math.isfinite(py)):
            continue
        if px <= front_edge or px > max(0.0, x)+front_edge+wall_gap:
            continue
        center_y = y * min(1.0, max(0.0, (px-front_edge)/max(x, 1e-6)))
        if abs(py-center_y) <= half_width:
            gap = px-front_edge
            nearest = gap if nearest is None else min(nearest, gap)
    return nearest



def reproject_storage_front_points(points, scan_pose, robot_pose, front_edge):
    """Move only measured FRONT points from scan-time base into current base."""
    sx, sy, sa = scan_pose
    rx, ry, ra = robot_pose
    cs, ss = math.cos(sa), math.sin(sa)
    cr, sr = math.cos(ra), math.sin(ra)
    out = []
    for px, py in points:
        if not (math.isfinite(px) and math.isfinite(py)) or px <= front_edge:
            continue
        dx = sx + cs*px - ss*py - rx
        dy = sy + ss*px + cs*py - ry
        out.append((cr*dx + sr*dy, -sr*dx + cr*dy))
    return out
