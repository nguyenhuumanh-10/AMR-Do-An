"""Pallet geometry and projection calculations, no ROS dependency."""
import math
from robot_survey.initial_survey import CAMERA_X_M, CAMERA_Y_M
from robot_survey.survey_scan_geometry import reproject_scan_to_image_base

from robot_core.geometry import wrap

def lidar_direct_stage_distance(face_x, face_y, face_yaw, standoff,
                                opening_verified, lateral_tol, stage_count):
    """Outside straight approach only for a measured, already-aligned opening.

    Return None for every coarse/off-axis/too-long case so the old Nav2
    NavigateToPose stage remains available. Never authorize entry here.
    """
    try:
        x, y, yaw, stand, tol = (float(face_x), float(face_y), float(face_yaw),
                                  float(standoff), float(lateral_tol))
        n = int(stage_count)
    except (TypeError, ValueError, OverflowError):
        return None
    if not all(math.isfinite(v) for v in (x, y, yaw, stand, tol)):
        return None
    distance = x - stand
    if (opening_verified is True and 0 <= n < 2 and
            x > stand + 0.11 and 0.15 <= distance <= 0.85 and
            abs(y) <= 0.012 and abs(yaw) <= math.radians(1.0) and
            abs(y - distance * math.sin(yaw)) <= tol):
        return distance
    return None

def automatic_swept_radius(settings, margin_m=0.10):
    """Conservative center-mounted pallet + robot circumscribed radius."""
    length = max(float(settings['robot_length_m']), float(settings['pallet_depth_m']))
    width = max(float(settings['robot_width_m']), float(settings['pallet_width_m']))
    if (not all(math.isfinite(v) for v in (length, width, margin_m))
            or length <= 0 or width <= 0 or not 0.05 <= margin_m <= 0.20):
        raise ValueError('INVALID_SWEPT_RADIUS_GEOMETRY')
    return math.hypot(length / 2.0, width / 2.0) + margin_m

def initial_roi_view_handoff_ready(current_map, start_map, source_map,
                                   nominal_view_m, approach_step_m,
                                   min_departure_m=0.18):
    """Only enter the existing camera-view zone after physically approaching it.

    The desired Nav2 goal is UNCHANGED; this permits its observation-only
    handoff before DWB's vanishing terminal commands immobilize the robot.
    source_map is the frozen ACTIVE survey ROI, not a verified LiDAR aperture.
    """
    try:
        x, y = float(current_map[0]), float(current_map[1])
        x0, y0 = float(start_map[0]), float(start_map[1])
        sx, sy = float(source_map[0]), float(source_map[1])
        nominal = float(nominal_view_m)
        step = float(approach_step_m)
        departed = float(min_departure_m)
        if not all(math.isfinite(v) for v in
                   (x, y, x0, y0, sx, sy, nominal, step, departed)):
            return False
        if nominal <= 0.0 or step <= 0.0 or departed <= 0.0:
            return False
        return (math.hypot(sx - x, sy - y) <= nominal + step and
                math.hypot(x - x0, y - y0) >= departed)
    except (TypeError, ValueError, IndexError, OverflowError):
        return False

def camera_target_pixel_from_odom(target_xy_odom, robot_odom, *, fx, cx):
    """Project a frozen Pn front-face centre into a horizontal YOLO image.

    The 15.5 cm camera offset is the same physical calibration used for the
    initial survey. A location behind the camera has no meaningful image u.
    """
    try:
        px, py = (float(v) for v in target_xy_odom)
        rx, ry, yaw = (float(v) for v in robot_odom)
        fx, cx = float(fx), float(cx)
        c, ss = math.cos(yaw), math.sin(yaw)
        dx, dy = px-rx, py-ry
        ahead = c*dx + ss*dy - CAMERA_X_M
        lateral = -ss*dx + c*dy - CAMERA_Y_M
        if (not all(math.isfinite(v) for v in
                    (ahead, lateral, fx, cx)) or ahead <= 0.0 or fx <= 0.0):
            return None
        return cx - fx*lateral/ahead
    except (ValueError, TypeError, IndexError, OverflowError, ZeroDivisionError):
        return None

def camera_filter_lidar_points(points_base, scan_odom, image_odom, bbox,
                               *, fx, cx, pixel_margin):
    """Intersect LiDAR returns with the actual YOLO Pn bounding-box rays.

    Unlike a robot-heading-relative gap search, this uses the camera image at
    its own timestamp. Coordinates are reprojected through odom; the result
    retains the original scan-frame coordinates for detect_pallet_opening().
    The allowed pixel margin reuses existing search_track_tolerance_px.
    """
    try:
        x1, _, x2, _ = (float(v) for v in bbox)
        fx, cx, margin = float(fx), float(cx), float(pixel_margin)
        if (not all(math.isfinite(v) for v in (x1,x2,fx,cx,margin))
                or not 0.0 < fx or margin < 0.0 or x1 >= x2):
            return []
        projected = reproject_scan_to_image_base(
            points_base, scan_odom, image_odom)
        selected = []
        for original, point in zip(points_base, projected):
            depth = float(point[0]) - CAMERA_X_M
            if depth <= 0.0:
                continue
            u = cx - fx*(float(point[1])-CAMERA_Y_M)/depth
            if math.isfinite(u) and x1-margin <= u <= x2+margin:
                selected.append(original)
        return selected
    except (ValueError, TypeError, OverflowError, ZeroDivisionError):
        return []

def pallet_docking_odom_metrics(start_pose, robot_pose, goal_pose):
    """Measured forward travel and remaining offset on the frozen pallet axis.

    Frames must all be odom. Positive remaining_along means forward travel
    remains, negative means the robot has passed the selected lift-center.
    """
    if robot_pose is None or goal_pose is None:
        return None
    rx, ry, ryaw = (float(v) for v in robot_pose)
    gx, gy, gyaw = (float(v) for v in goal_pose)
    c, t = math.cos(gyaw), math.sin(gyaw)
    delta_x, delta_y = gx - rx, gy - ry
    remain_along = c * delta_x + t * delta_y
    remain_lateral = -t * delta_x + c * delta_y
    distance_xy = math.hypot(delta_x, delta_y)
    yaw_error = wrap(gyaw - ryaw)
    progress = None
    required = None
    if start_pose is not None:
        sx, sy = (float(start_pose[0]), float(start_pose[1]))
        progress = c * (rx - sx) + t * (ry - sy)
        required = c * (gx - sx) + t * (gy - sy)
    return dict(
        moved_along_m=progress, required_along_m=required,
        remain_along_m=remain_along, remain_lateral_m=remain_lateral,
        error_xy_m=distance_xy, yaw_error_rad=yaw_error)

def pallet_lidar_front_gap(robot_odom, front_face_odom, lidar_forward_m=0.105):
    """Signed distance from LiDAR to the frozen FRONT plane (positive outside).

    Both poses must share the same odom frame. No rear points are involved.
    """
    try:
        rx, ry, ryaw = (float(v) for v in robot_odom)
        fx, fy, fyaw = (float(v) for v in front_face_odom)
        offset = float(lidar_forward_m)
        if not all(map(math.isfinite, (rx, ry, ryaw, fx, fy, fyaw, offset))):
            return None
        return (math.cos(fyaw)*(fx-rx-offset*math.cos(ryaw)) +
                math.sin(fyaw)*(fy-ry-offset*math.sin(ryaw)))
    except (TypeError, ValueError, OverflowError):
        return None


def measure_rear_pallet_legs(scan_points_base, robot_odom, frozen_front_legs_odom,
                             pallet_yaw_odom, pallet_depth_m, lidar_forward_m=0.105,
                             pallet_inner_width_m=None):
    """Two REAR posts of the SAME frozen pallet, in the odom coordinate system.

    LaserScan points have already been converted laser_frame -> base_link
    by laser_scan_to_base_xy(), so do NOT add 10.5 cm twice. The 10.5 cm
    offset is only used for the diagnostic range from LiDAR to rear plane.
    A missing or incomplete rear pair is a normal occlusion, not a stop.
    """
    try:
        rx, ry, robot_yaw = (float(v) for v in robot_odom)
        theta = float(pallet_yaw_odom)
        depth = float(pallet_depth_m)
        left, right = frozen_front_legs_odom
        legs = [(float(p[0]), float(p[1])) for p in (left, right)]
        if not all(map(math.isfinite, (rx, ry, robot_yaw, theta, depth))):
            return None
        if not 0.20 <= depth <= 0.45:
            return None
        c, s = math.cos(theta), math.sin(theta)
        predicted = [(x+depth*c, y+depth*s) for x,y in legs]
        cr, sr = math.cos(robot_yaw), math.sin(robot_yaw)
        # Cluster only returns close to the two predicted rear-post sites.
        # Site predictions inherit the frozen Pn identity, never find a new pallet.
        groups = ([], [])
        gate2 = 0.080 * 0.080  # spatial association, NOT a motion interlock
        for pair in scan_points_base:
            bx, by = float(pair[0]), float(pair[1])
            if not (math.isfinite(bx) and math.isfinite(by)):
                continue
            ox = rx + cr*bx - sr*by
            oy = ry + sr*bx + cr*by
            distances = [((ox-x)**2 + (oy-y)**2) for x,y in predicted]
            nearest = 0 if distances[0] < distances[1] else 1
            if distances[nearest] <= gate2:
                groups[nearest].append((ox,oy))
        if not groups[0] or not groups[1]:
            return None
        # Compute robust medians in the shared pallet frame, not odom X/Y.
        # Independent odom X/Y medians need not represent the same axial
        # station on a rotated post; this made depth depend on map heading.
        def median(values):
            v = sorted(values)
            return (v[(len(v)-1)//2] + v[len(v)//2])*0.5
        rear = []
        for pts in groups:
            axial = median([c*x+s*y for x,y in pts])
            transverse = median([-s*x+c*y for x,y in pts])
            rear.append((c*axial-s*transverse, s*axial+c*transverse))
        front_mid = ((legs[0][0]+legs[1][0])*0.5,
                     (legs[0][1]+legs[1][1])*0.5)
        rear_mid = ((rear[0][0]+rear[1][0])*0.5,
                    (rear[0][1]+rear[1][1])*0.5)
        measured_front = (rear_mid[0]-depth*c, rear_mid[1]-depth*s)
        # A rear detection must belong to Pn's frozen front/rear footprint.
        # No mission failure: unmatched returns are simply not used.
        if math.hypot(measured_front[0]-front_mid[0],
                      measured_front[1]-front_mid[1]) > 0.080:
            return None
        front_spacing = math.hypot(legs[0][0]-legs[1][0],
                                  legs[0][1]-legs[1][1])
        rear_spacing = math.hypot(rear[0][0]-rear[1][0],
                                 rear[0][1]-rear[1][1])
        if abs(front_spacing-rear_spacing) > 0.10:
            return None
        # The matched rear pair measures the real transverse direction.
        # Pick the forward normal closest to the frozen Pn heading.
        dx, dy = rear[1][0]-rear[0][0], rear[1][1]-rear[0][1]
        if math.hypot(dx, dy) < 1e-9:
            return None
        rear_yaw = wrap(math.atan2(dy, dx) + math.pi/2.0)
        if math.cos(rear_yaw-theta) < 0.0:
            rear_yaw = wrap(rear_yaw + math.pi)
        # Unequal visible faces bias the chord between the two medians.
        # Retain that angle for diagnostics ONLY. Depth and inner edges
        # share the locked FRONT normal, so neither can rotate the axis.
        raw_pair_yaw = rear_yaw
        rear_yaw = theta
        # c,s still describe the locked FRONT normal.
        # Signed distance along that normal from the actual LiDAR origin.
        lx = rx + float(lidar_forward_m)*cr
        ly = ry + float(lidar_forward_m)*sr
        rear_lidar_axial = c*(rear_mid[0]-lx) + s*(rear_mid[1]-ly)
        # Depth is intentionally unchanged (rear midpoint plane). Steering
        # needs a separately verified inner-gap centre, not centroid symmetry.
        # A partial/single-return group may still measure depth as before;
        # it must not invent an inner edge or interrupt motion.
        inner_axis = None
        inner_width = None
        inner_edges = None
        if pallet_inner_width_m is not None and all(len(g) >= 2 for g in groups):
            nominal = float(pallet_inner_width_m)
            if math.isfinite(nominal) and nominal > 0.0:
                left_t = min(-s*x+c*y for x,y in groups[0])
                right_t = max(-s*x+c*y for x,y in groups[1])
                width = left_t-right_t
                if abs(width-nominal) <= max(0.025, 0.075*nominal):
                    along = c*rear_mid[0]+s*rear_mid[1]
                    inner_edges = ((c*along-s*left_t, s*along+c*left_t),
                                   (c*along-s*right_t, s*along+c*right_t))
                    center_t = 0.5*(left_t+right_t)
                    inner_axis = (c*along-s*center_t, s*along+c*center_t, rear_yaw)
                    inner_width = width
        return {
            'rear_inner_axis_odom': inner_axis,
            'rear_inner_width_m': inner_width,
            'rear_inner_edges_odom': inner_edges,
            'front_odom': (measured_front[0], measured_front[1], rear_yaw),
            'rear_yaw_odom': rear_yaw,
            'rear_raw_pair_yaw_odom': raw_pair_yaw,
            'rear_mid_odom': rear_mid,
            'rear_from_lidar_axis_m': rear_lidar_axial,
            'rear_posts_odom': rear,
            'post_return_counts': (len(groups[0]),len(groups[1])),
        }
    except (IndexError, TypeError, ValueError, OverflowError, ZeroDivisionError):
        return None
