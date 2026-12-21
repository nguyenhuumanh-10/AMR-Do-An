"""Pure geometry helpers for Nav2 pallet observation and odometry checks.

The observation position is on the frozen pallet's own entrance normal.
The Nav2 observation goal includes the selected pallet's entrance-facing
heading so final approach alignment is handled within NavigateToPose;
the Lock2 handoff only corrects any residual camera-bearing error.
"""
import math


def source_home_bearing(item):
    """Azimuth in frozen HOME frame: positive is physically LEFT of robot X."""
    projection = item.get('projection') or {}
    try:
        x = float(projection['x_home_m'])
        y = float(projection['y_home_m'])
        if math.isfinite(x) and math.isfinite(y) and math.hypot(x, y) > 0.05:
            return math.atan2(y, x)
    except (ValueError, TypeError, KeyError, OverflowError):
        pass
    try:
        a = float(item['bearing_home_rad'])
        if math.isfinite(a):
            return math.atan2(math.sin(a), math.cos(a))
    except (ValueError, TypeError, KeyError, OverflowError):
        pass
    return -math.pi  # insufficient geometry is never preferred as leftmost


def source_left_to_right_key(item):
    """Stable physical ordering, independent of discovery/YOLO track ID."""
    bearing = source_home_bearing(item)
    projection = item.get('projection') or {}
    try:
        y = float(projection.get('y_home_m', 0.0))
        x = float(projection.get('x_home_m', 1e3))
    except (ValueError, TypeError, OverflowError):
        y, x = 0.0, 1e3
    return (-bearing, -y, x)


def center_error(robot_odom, target_odom):
    """XY error and heading error, in world-stable odom metric units."""
    x,y,yaw=(float(v) for v in robot_odom)
    tx,ty,tyaw=(float(v) for v in target_odom)
    return (math.hypot(tx-x,ty-y),
            math.atan2(math.sin(tyaw-yaw),math.cos(tyaw-yaw)))


def observation_view_goal(robot_map, face_map, view_distance_m=0.90,
                          min_axial_clearance_m=0.55, min_nav_travel_m=0.18):
    """Viewpoint ON THE FROZEN PALLET'S OWN ENTRANCE NORMAL.

    face_map is the selected ACTIVE pallet's measured entrance center and
    inward normal, never a generic world/road normal.  The earlier robot->face
    sightline waypoint could aim the camera diagonally across neighbouring
    pallets: it did not identify the selected entrance axis.  This goal is
    always face - standoff * normal, and faces along that normal.

    This is only a camera observation waypoint.  Insertion still requires
    YOLO Lock2 followed by fresh, independently verified LiDAR inner edges.
    """
    rx, ry, ryaw = (float(v) for v in robot_map)
    fx, fy, fyaw = (float(v) for v in face_map)
    standoff = float(view_distance_m)
    minimum = float(min_axial_clearance_m)
    min_motion = float(min_nav_travel_m)
    vals = (rx, ry, ryaw, fx, fy, fyaw, standoff, minimum, min_motion)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError('NONFINITE_VIEWPOINT_GEOMETRY')
    if not (0.75 <= standoff <= 1.15 and
            0.42 <= minimum <= 0.75 and 0.10 <= min_motion <= 0.30):
        raise ValueError('VIEWPOINT_CONFIGURATION_OUT_OF_RANGE')

    nx, ny = math.cos(fyaw), math.sin(fyaw)
    tx, ty = -ny, nx
    dx, dy = fx-rx, fy-ry
    distance = math.hypot(dx, dy)
    if distance < 0.05 or distance > 5.0:
        raise ValueError('VIEWPOINT_FACE_DISTANCE_OUT_OF_RANGE')
    axial = dx*nx + dy*ny
    lateral = dx*tx + dy*ty
    if axial <= 0.0:
        raise ValueError('ROBOT_NOT_OUTSIDE_PALLET_ENTRY')
    # A pose already at the pallet mouth is not suitable for another Nav2
    # approach.  Lock2/LiDAR may recover locally, but don't command a blind
    # traverse across a neighbouring pallet's face.
    if axial < minimum - 0.025 and abs(lateral) > 0.12:
        raise ValueError('VIEWPOINT_TOO_CLOSE_AND_LATERALLY_OFFSET')

    # Never request a retreat simply to recover the nominal camera standoff.
    # A shorter-than-nominal clearance may still permit YOLO Lock2; later
    # LiDAR verification separately controls entry into the 36-cm opening.
    desired_axial = min(standoff, axial)
    if desired_axial < minimum - 0.025:
        if abs(lateral) <= 0.12:
            return ((rx, ry, ryaw), {
                'mode': 'ROTATE_ONLY', 'travel_m': 0.0,
                'distance_to_face_m': distance, 'remaining_m': distance,
                'axial_clearance_m': axial, 'axial_advance_m': 0.0,
                'lateral_correction_m': lateral,
                'reason': 'CLOSE_TO_ENTRANCE_NO_TRANSLATION'})
        raise ValueError('VIEWPOINT_INSUFFICIENT_OUTSIDE_CLEARANCE')

    gx = fx - desired_axial*nx
    gy = fy - desired_axial*ny
    move = math.hypot(gx-rx, gy-ry)
    if move < min_motion:
        return ((rx, ry, ryaw), {
            'mode': 'ROTATE_ONLY', 'travel_m': 0.0,
            'distance_to_face_m': distance, 'remaining_m': distance,
            'axial_clearance_m': axial, 'axial_advance_m': 0.0,
            'lateral_correction_m': lateral,
            'reason': 'ALREADY_AT_SELECTED_ENTRANCE_VIEW'})

    # Verify that the destination lies outside the selected pallet's face,
    # directly on its normal, and is closer to THIS pallet than current pose.
    normal_gap = (fx-gx)*nx + (fy-gy)*ny
    tangent_gap = (fx-gx)*tx + (fy-gy)*ty
    if (normal_gap < minimum-0.025 or abs(tangent_gap) > 1e-6 or
            math.hypot(fx-gx,fy-gy) >= distance - 1e-6):
        raise ValueError('VIEWPOINT_NOT_ON_SELECTED_PALLET_NORMAL')
    # Nav2 owns both travelling to the observation point and FINAL goal yaw.
    # Setting yaw to the selected pallet's axis makes the robot finish facing
    # that pallet; no separate arbitrary HOME turn is requested. Nav2 can
    # still rotate at start if needed to follow a feasible path.
    travel_yaw = math.atan2(gy - ry, gx - rx)
    return ((gx, gy, fyaw), {
        'mode': 'NAV_TO_SELECTED_FACE_AXIS', 'travel_m': move,
        'pallet_axis_yaw_rad': fyaw,
        'travel_yaw_rad': travel_yaw,
        'distance_to_face_m': distance, 'remaining_m': normal_gap,
        'axial_clearance_m': normal_gap,
        'axial_advance_m': axial-desired_axial,
        'lateral_correction_m': lateral,
        'reason': 'SELECTED_PALLET_FACE_NORMAL'})


def lidar_roi_observation_goal(robot_map, point_map, view_distance_m=1.10,
                               min_nav_travel_m=0.18):
    """Observation ONLY: drive toward a measured LiDAR point on robot->point LOS.

    An oblique scan may not resolve both pallet legs, so do NOT interpret
    the ROI point as the entrance center or infer a pallet face normal.
    Nav2 approaches to the camera observation distance, with camera facing
    the source. After YOLO Lock2, fresh LiDAR must confirm the physical face
    and aperture before any insertion.
    """
    rx, ry, ryaw = (float(v) for v in robot_map)
    px, py = (float(v) for v in point_map[:2])
    stand = float(view_distance_m)
    minimum = float(min_nav_travel_m)
    if not all(math.isfinite(v) for v in (rx, ry, ryaw, px, py, stand, minimum)):
        raise ValueError('NONFINITE_LIDAR_ROI_VIEW')
    if not (0.75 <= stand <= 1.15 and 0.10 <= minimum <= 0.30):
        raise ValueError('INVALID_LIDAR_ROI_VIEW_CONFIG')
    dx, dy = px-rx, py-ry
    distance = math.hypot(dx, dy)
    if not (0.05 < distance <= 5.0):
        raise ValueError('INVALID_LIDAR_ROI_DISTANCE')
    view_yaw = math.atan2(dy, dx)
    move = max(0.0, distance-stand)
    if move < minimum:
        return (rx, ry, ryaw), {
            'mode':'ROTATE_ONLY', 'travel_m':0.0,
            'distance_to_point_m':distance, 'nominal_view_yaw_rad':view_yaw,
            'remaining_m':distance, 'reason':'ROI_ALREADY_WITHIN_CAMERA_VIEW',
        }
    gx, gy = rx+move*dx/distance, ry+move*dy/distance
    if math.hypot(px-gx, py-gy) < stand-1e-6:
        raise ValueError('LIDAR_ROI_VIEW_TOO_CLOSE')
    return (gx, gy, view_yaw), {
        'mode':'LIDAR_ROI_VIEW_ONLY', 'travel_m':move,
        'distance_to_point_m':distance, 'nominal_view_yaw_rad':view_yaw,
        'remaining_m':math.hypot(px-gx, py-gy),
        'reason':'LIDAR_METRIC_ROI_NO_FACE_NORMAL',
    }


def single_observation_goal(home, source_xy, face_yaw, standoff):
    """One camera observation pose on the surveyed entrance side."""
    sx, sy = map(float, source_xy)
    hx, hy = map(float, home[:2])
    yaw = math.atan2(sy-hy, sx-hx) if face_yaw is None else float(face_yaw)
    standoff = float(standoff)
    if not all(math.isfinite(v) for v in (sx,sy,hx,hy,yaw,standoff)) or standoff <= 0.0:
        raise ValueError('Invalid source observation geometry')
    return (sx-standoff*math.cos(yaw), sy-standoff*math.sin(yaw),
            math.atan2(math.sin(yaw), math.cos(yaw)))


def adaptive_observation_goal(robot, source_xy, entry_yaw, nominal_gap,
                              min_motion, recovery=False):
    """Outside view only: lateral correction can maintain or increase range.

    The seed point is a Nav2 planning reference, not a handoff condition.
    For a recovery never make a closer radial approach on coarse geometry.
    """
    rx, ry, _ = map(float, robot)
    sx, sy = map(float, source_xy)
    yaw, gap, step = map(float, (entry_yaw, nominal_gap, min_motion))
    if not all(math.isfinite(v) for v in (rx, ry, sx, sy, yaw, gap, step)) or gap <= 0 or step <= 0:
        raise ValueError('Invalid adaptive observation geometry')
    c, sn = math.cos(yaw), math.sin(yaw)
    dx, dy = sx-rx, sy-ry
    axial = c*dx+sn*dy
    cross = -sn*dx+c*dy
    distance = math.hypot(dx,dy)
    if recovery:
        # Not another fixed forward standoff. Move sideways/back to a view
        # on the candidate normal, without reducing range to the face.
        gap = max(distance, min(gap, distance+step))
    elif axial > 0 and abs(cross) <= step and axial < gap:
        # Already near the viewing axis; don't retreat just to hit 1.10 m.
        # Do not set an initial goal inside the minimum outside-view envelope.
        gap = max(axial, min(gap, .55))
    return (sx-gap*c, sy-gap*sn, math.atan2(sn,c))


def clear_observed_approach(points, face_x, face_y, body_half_width, front_edge, rear_edge):
    """Positive obstacle evidence keeps the early handoff with Nav2.

    Check only route before the entrance; pallet posts and points behind it
    remain OpenNav's responsibility. This is not a motion authorization.
    """
    distance = math.hypot(face_x,face_y)
    if distance <= front_edge or face_x <= 0:
        return False
    c,s = face_x/distance,face_y/distance
    for x,y in points:
        if rear_edge <= x <= front_edge and abs(y)<=body_half_width:
            continue
        along = c*x+s*y
        cross = -s*x+c*y
        if 0 < along < distance-front_edge and abs(cross) <= body_half_width:
            return False
    return True
