"""Initial pallet survey with camera-bearing + 2D LiDAR metric fusion.

ROS convention:
  base_link: +X forward, +Y left.
  camera optical bearing is converted to base yaw assuming camera optical axis
  is aligned with base +X and the camera origin is CAMERA_X_M ahead of base.

Camera pallet bbox and goods are used for identity and coarse bearing.
LiDAR line fit is authoritative for metric x_home/y_home and forward x1/x2/x3.
"""
import math
from statistics import median
from robot_pallet.lidar_opening import detect_pallet_opening

LABELS = ('hang_a', 'hang_b')
CAMERA_X_M = 0.155
CAMERA_Y_M = 0.0


def _bbox(d):
    try:
        b = tuple(float(x) for x in d['bbox_xyxy'])
        if (len(b) == 4 and all(math.isfinite(x) for x in b)
                and b[2] > b[0] + 3 and b[3] > b[1] + 3):
            return b
    except (ValueError, TypeError, OverflowError, KeyError):
        pass
    return None


def _center(box):
    return ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)


def _angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _axial_angle(a):
    """Normalize an unoriented line angle to [-pi/2, pi/2)."""
    while a >= math.pi / 2:
        a -= math.pi
    while a < -math.pi / 2:
        a += math.pi
    return a


def _extract_xy(p):
    """Safely extract (x, y) in base_link from tuple/list/dict/object."""
    try:
        if isinstance(p, dict):
            x = p.get('x', p.get('x_m'))
            y = p.get('y', p.get('y_m'))
        elif isinstance(p, (tuple, list)):
            if len(p) >= 4:
                # Format (angle, range, x, y)
                x, y = p[2], p[3]
            elif len(p) >= 2:
                # Format (x, y)
                x, y = p[0], p[1]
            else:
                return None
        else:
            x = getattr(p, 'x')
            y = getattr(p, 'y')
        x = float(x)
        y = float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        return x, y
    except (TypeError, ValueError, AttributeError, IndexError):
        return None


def pallet_observations(detections, image_width=640):
    """Independently associate a pallet YOLO box with its goods YOLO box."""
    if not isinstance(detections, list):
        return []
    pallets = [(d, _bbox(d)) for d in detections if d.get('label') == 'pallet']
    pallets = [(d, b) for d, b in pallets if b is not None]
    goods = [(d, _bbox(d)) for d in detections if d.get('label') in LABELS]
    goods = [(d, b) for d, b in goods if b is not None]
    owned_goods = [[] for _ in pallets]
    for g, q in goods:
        gx, gy = _center(q)
        owners = [k for k, (_, pb) in enumerate(pallets)
                  if pb[0] - 8 <= gx <= pb[2] + 8
                  and pb[1] - 45 <= gy <= pb[3] + 10]
        if len(owners) == 1:
            owned_goods[owners[0]].append(g['label'])

    result = []
    for i, (d, b) in enumerate(pallets):
        bx, by = _center(b)
        # SURVEY_VISION_TARGET_GATE_V1: exactly one goods detection owned
        # by this pallet (do not accept two overlapping labels).
        label = owned_goods[i][0] if len(owned_goods[i]) == 1 else None
        # Pallet + uniquely owned goods is sufficient for camera identity.
        # Geometry authorization is a SEPARATE 2D LiDAR opening check.
        ready = label in LABELS and not (b[0] <= 12 or b[2] >= image_width - 12)
        reason = ('READY' if ready else
                  'MISSING_OR_AMBIGUOUS_GOODS' if label is None else
                  'PALLET_CLIPPED_IN_IMAGE')
        result.append({
            'cx': bx, 'cy': by, 'width': b[2] - b[0],
            'height': b[3] - b[1], 'bbox': b,
            'near_edge': b[0] <= 12 or b[2] >= image_width - 12,
            'label': label,
            'goods_count': len(owned_goods[i]),
            'confirmed_target': ready, 'vision_reject_reason': reason,
            'confidence': float(d.get('confidence', 0.0)),
        })
    return result


def camera_coarse_projection(obs, *, fx, cx, pallet_width=0.46,
                             pose_home=None):
    """Monocular coarse projection. Never grants motion authority."""
    if pose_home is None:
        pose_home = {'x': 0.0, 'y': 0.0, 'yaw': -math.pi / 2}
    try:
        yaw = float(pose_home['yaw'])
        camera_x = float(pose_home['x']) + CAMERA_X_M * math.cos(yaw)
        camera_y = float(pose_home['y']) + CAMERA_X_M * math.sin(yaw)

        if not obs.get('near_edge', False):
            span = float(obs['width'])
            u = float(obs['cx'])
            actual = pallet_width
            method = 'PALLET_WIDTH_COARSE'
        else:
            return None

        if not (fx > 0 and 0.20 <= actual <= 0.80 and 35 <= span <= 630):
            return None

        optical_depth = float(fx) * actual / span
        beta = math.atan2(float(cx) - u, float(fx))
        if abs(beta) >= math.radians(38):
            return None
        slant = optical_depth / math.cos(beta)
        bearing = yaw + beta
        x = camera_x + slant * math.cos(bearing)
        y = camera_y + slant * math.sin(bearing)

        x_base_approx = CAMERA_X_M + optical_depth
        y_base_approx = CAMERA_Y_M + optical_depth * math.tan(beta)

        if not (all(math.isfinite(v) for v in (x, y, slant, optical_depth))
                and .20 <= optical_depth <= 5.0):
            return None
        return {
            'x_home_m': x,
            'y_home_m': y,
            'x_forward_m': x_base_approx,
            'y_lateral_m': y_base_approx,
            'depth_approx_m': x_base_approx,
            'slant_range_approx_m': slant,
            'bearing_home_rad': bearing,
            'camera_beta_rad': beta,
            'camera_bearing_rad': beta,
            'method': method,
            'movement_authorized': False,
        }
    except (TypeError, KeyError, ValueError, OverflowError, ZeroDivisionError):
        return None


def _fit_tls_line(points_xy):
    """Total-least-squares 2D line. Return (mx,my,theta,rms,span,min_a,max_a)."""
    if len(points_xy) < 3:
        return None
    mx = sum(p[0] for p in points_xy) / len(points_xy)
    my = sum(p[1] for p in points_xy) / len(points_xy)
    sxx = sum((p[0] - mx) ** 2 for p in points_xy) / len(points_xy)
    syy = sum((p[1] - my) ** 2 for p in points_xy) / len(points_xy)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points_xy) / len(points_xy)
    if sxx + syy < 1e-8:
        return None
    theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    dx, dy = math.cos(theta), math.sin(theta)
    nx, ny = -dy, dx
    residuals = [nx * (x - mx) + ny * (y - my) for x, y in points_xy]
    rms = math.sqrt(sum(r * r for r in residuals) / len(residuals))
    along = [dx * (x - mx) + dy * (y - my) for x, y in points_xy]
    span = max(along) - min(along)
    return mx, my, theta, rms, span, min(along), max(along)


def lidar_fused_projection(
    obs, fx, cx, pose_home, lidar_points_base, coarse=None, road_yaw=0.0,
    pallet_width=0.46, pallet_inner_width=0.36, robot_width=0.278, pallet_depth=0.30
):
    """Fuse Camera bearing/ROI with 2D LiDAR cluster to compute exact x_forward (x1,x2,x3)."""
    def _finite(v):
        try:
            return math.isfinite(float(v))
        except (TypeError, ValueError):
            return False

    def _wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def _pose_xyyaw(p):
        try:
            if isinstance(p, dict):
                x = float(p['x'])
                y = float(p['y'])
                yaw = float(p['yaw'])
            elif isinstance(p, (tuple, list)) and len(p) >= 3:
                x, y, yaw = float(p[0]), float(p[1]), float(p[2])
            else:
                x = float(getattr(p, 'x'))
                y = float(getattr(p, 'y'))
                yaw = float(getattr(p, 'yaw'))
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                return None
            return x, y, yaw
        except (KeyError, TypeError, ValueError, AttributeError):
            return None

    if not isinstance(obs, dict):
        return None
    if not (_finite(fx) and float(fx) > 1.0 and _finite(cx)):
        return None

    robot = _pose_xyyaw(pose_home)
    if robot is None:
        return None

    # Marker-free: camera identifies the PALLET bounding box, while the
    # actual entrance metric geometry comes from the two LiDAR side returns.
    if lidar_points_base is not None:
        try:
            beta = -math.atan2(float(obs['cx'])-float(cx), float(fx))
            # YOLO supplies a bearing/label ONLY.  Monocular bbox width must
            # never reject a valid LiDAR depth or influence the Nav2 target.
            face = detect_pallet_opening(
                lidar_points_base, expected_bearing_rad=beta,
                pallet_width_m=pallet_width,
                pallet_inner_width_m=pallet_inner_width,
                pallet_depth_m=pallet_depth, robot_width_m=robot_width,
                coarse_range_m=None, max_distance_m=3.5,
                require_inner_edges=False)
        except (TypeError, ValueError, KeyError, OverflowError):
            face = None
        if face is not None:
            xb, yb = float(face['face_x_m']), float(face['face_y_lidar_m'])
            rx, ry, rz = robot
            c, ss = math.cos(rz), math.sin(rz)
            xh, yh = rx+c*xb-ss*yb, ry+ss*xb+c*yb
            ra = float(road_yaw) if _finite(road_yaw) else 0.0
            return {
                'x_home_m': xh, 'y_home_m': yh,
                'x_forward_m': xb, 'y_lateral_m': yb,
                'x_aisle_m': xb*math.cos(ra)+yb*math.sin(ra),
                'y_aisle_m': -xb*math.sin(ra)+yb*math.cos(ra),
                'depth_approx_m': xb,
                'slant_range_approx_m': math.hypot(xb,yb),
                'method': ('LIDAR_OPENING_FUSED' if face['opening_verified']
                           else 'LIDAR_SURVEY_FACE'),
                'opening_verified': face['opening_verified'],
                'lidar_points': face['left_points']+face['right_points'],
                'lidar_line_rms_m': 0.0,
                'side_x_delta_m': face['side_x_delta_m'],
                'side_separation_m': face['side_separation_m'],
                'entry_yaw_home_rad': _wrap(rz+face['entry_yaw_base_rad']),
            }

    # 1) CAMERA: bearing in camera frame (at CAMERA_X_M, CAMERA_Y_M)
    camera_bearing = None
    coarse_slant = None

    if isinstance(coarse, dict):
        for key in ('camera_beta_rad', 'camera_bearing_rad', 'bearing_base_rad', 'bearing_rad'):
            value = coarse.get(key)
            if _finite(value):
                camera_bearing = float(value)
                break
        # Do not apply monocular range to LiDAR cluster selection.
        # Geometry from this fallback is diagnostic only, never authorized.

    if camera_bearing is None:
        if not _finite(obs.get('cx')):
            return None
        u = float(obs['cx'])
        camera_bearing = -math.atan2(u - float(cx), float(fx))

    if _finite(obs.get('width')) and float(obs['width']) > 1.0:
        half_bbox = abs(math.atan2(0.5 * float(obs['width']), float(fx)))
    else:
        half_bbox = math.radians(5.0)

    gate_half = min(
        math.radians(18.0),
        max(math.radians(3.5), half_bbox + math.radians(2.0)),
    )

    # 2) LIDAR: convert each point to camera-origin polar coords to eliminate parallax
    candidates = []
    for raw in (lidar_points_base or []):
        xy = _extract_xy(raw)
        if xy is None:
            continue

        x, y = xy
        rng_base = math.hypot(x, y)
        if not (0.12 <= rng_base <= 8.0):
            continue

        # Shift from base_link to camera optical center (CAMERA_X_M, CAMERA_Y_M)
        dx_cam = x - CAMERA_X_M
        dy_cam = y - CAMERA_Y_M
        rng_cam = math.hypot(dx_cam, dy_cam)
        angle_cam = math.atan2(dy_cam, dx_cam)

        if abs(_wrap(angle_cam - camera_bearing)) <= gate_half:
            # Coarse range gating to prevent far pallets (x3) from grabbing near pallet (x1) rays
            if coarse_slant is not None:
                range_gate = max(0.65, 0.35 * coarse_slant)
                if abs(rng_cam - coarse_slant) > range_gate:
                    continue
            candidates.append((angle_cam, rng_base, x, y, rng_cam))

    if len(candidates) < 3:
        return None

    candidates.sort(key=lambda q: q[0])

    # 3) Split contiguous LiDAR points into object clusters
    clusters = []
    current = []

    for q in candidates:
        if not current:
            current = [q]
            continue

        prev = current[-1]
        angular_gap = abs(_wrap(q[0] - prev[0]))
        spatial_gap = math.hypot(q[2] - prev[2], q[3] - prev[3])

        if angular_gap <= math.radians(2.5) and spatial_gap <= 0.20:
            current.append(q)
        else:
            if len(current) >= 3:
                clusters.append(current)
            current = [q]

    if len(current) >= 3:
        clusters.append(current)

    if not clusters:
        return None

    def _cluster_score(cluster):
        angles = [q[0] for q in cluster]
        ranges_cam = [q[4] for q in cluster]
        sa = sum(math.sin(a) for a in angles)
        ca = sum(math.cos(a) for a in angles)
        center_angle = math.atan2(sa, ca)
        center_range_cam = median(ranges_cam)
        angle_err = abs(_wrap(center_angle - camera_bearing))
        range_err = (
            abs(center_range_cam - coarse_slant)
            if coarse_slant is not None else center_range_cam
        )
        return (angle_err + 0.08 * range_err, center_range_cam, -len(cluster))

    selected = min(clusters, key=_cluster_score)

    # 4) Robust LiDAR-only metric estimate
    range_values = [q[1] for q in selected]
    median_range0 = median(range_values)
    range_tol = max(0.08, 0.06 * median_range0)

    inliers = [
        q for q in selected
        if abs(q[1] - median_range0) <= range_tol
    ]

    if len(inliers) < 3:
        return None

    # Exact forward distance x_i and lateral offset y_i in base_link
    x_base = median(q[2] for q in inliers)
    y_base = median(q[3] for q in inliers)
    lidar_range = median(math.hypot(q[2], q[3]) for q in inliers)

    # Forward distance along aisle if robot is slightly angled relative to road_yaw
    ry = float(road_yaw) if _finite(road_yaw) else 0.0
    x_aisle = x_base * math.cos(ry) + y_base * math.sin(ry)
    y_aisle = -x_base * math.sin(ry) + y_base * math.cos(ry)

    # Line RMS diagnostic
    mean_x = sum(q[2] for q in inliers) / len(inliers)
    mean_y = sum(q[3] for q in inliers) / len(inliers)
    sxx = sum((q[2] - mean_x) ** 2 for q in inliers) / len(inliers)
    syy = sum((q[3] - mean_y) ** 2 for q in inliers) / len(inliers)
    sxy = sum((q[2] - mean_x) * (q[3] - mean_y) for q in inliers) / len(inliers)

    trace = sxx + syy
    disc = max(0.0, (sxx - syy) ** 2 + 4.0 * sxy * sxy)
    lambda_min = max(0.0, 0.5 * (trace - math.sqrt(disc)))
    line_rms = math.sqrt(lambda_min)

    # 5) base_link -> HOME from fused robot pose
    robot_x, robot_y, robot_yaw = robot
    c = math.cos(robot_yaw)
    s = math.sin(robot_yaw)

    x_home = robot_x + c * x_base - s * y_base
    y_home = robot_y + s * x_base + c * y_base

    if not all(math.isfinite(v) for v in (x_home, y_home, x_base, y_base, lidar_range)):
        return None

    return {
        'x_home_m': x_home,
        'y_home_m': y_home,

        # Khoang cach X tien (x1, x2, x3) va do lech ngang Y trong base_link
        'x_forward_m': x_base,
        'y_lateral_m': y_base,
        'x_aisle_m': x_aisle,
        'y_aisle_m': y_aisle,

        # depth_approx_m la khoang cach tien X; slant_range_approx_m la duong cheo r_i
        'depth_approx_m': x_base,
        'slant_range_approx_m': lidar_range,

        'method': 'CAMERA_LIDAR_FUSED',
        'lidar_points': len(inliers),
        'lidar_line_rms_m': line_rms,

        # diagnostics
        'camera_bearing_rad': camera_bearing,
        'lidar_bearing_rad': math.atan2(y_base, x_base),
        'lidar_range_m': lidar_range,
        'lidar_x_base_m': x_base,
        'lidar_y_base_m': y_base,
        'lidar_gate_half_rad': gate_half,
    }


def filter_lidar_obstacles(
    lidar_points_base,
    *,
    detections=None,
    inventory_items=None,
    fx=764.583,
    cx=292.832,
    image_width=640,
    margin_rad=math.radians(3.0),
    cluster_radius_m=0.35,
):
    """Remove target pallet LiDAR points so they are NOT treated as obstacles.

    Safety feature: Only removes points matching the pallet's spatial cluster or
    range window, so a real obstacle standing closer in front of a far pallet is
    STILL detected!
    """
    if not lidar_points_base:
        return []

    # 1. Build exclusion zones from tracked inventory (metric x_forward, y_lateral)
    metric_zones = []
    angular_cones = []

    for item in (inventory_items or []):
        proj = item.get('projection') if isinstance(item, dict) else None
        if isinstance(proj, dict) and proj.get('x_forward_m') is not None:
            metric_zones.append((
                float(proj['x_forward_m']),
                float(proj['y_lateral_m']),
                cluster_radius_m,
            ))

    # 2. Build angular + coarse-range cones from live camera detections
    if detections:
        obs_list = pallet_observations(detections, image_width=image_width)
        for obs in obs_list:
            # Exclude both labeled pallets (hang_a, hang_b) and raw detected pallets
            u = float(obs['cx'])
            cam_bearing = -math.atan2(u - float(cx), float(fx))
            half_w = abs(math.atan2(0.5 * float(obs['width']), float(fx))) + margin_rad
            coarse = camera_coarse_projection(obs, fx=fx, cx=cx)
            coarse_slant = (
                coarse['slant_range_approx_m'] if isinstance(coarse, dict) else None
            )
            angular_cones.append((cam_bearing, half_w, coarse_slant))

    filtered_obstacles = []
    for raw in lidar_points_base:
        xy = _extract_xy(raw)
        if xy is None:
            continue
        x, y = xy

        # Check 1: Inside known 2D pallet bounding circle (x_i, y_i)
        is_pallet_point = False
        for px, py, rad in metric_zones:
            if math.hypot(x - px, y - py) <= rad:
                is_pallet_point = True
                break
        if is_pallet_point:
            continue

        # Check 2: Inside live Camera pallet cone (near pallet depth)
        dx_cam = x - CAMERA_X_M
        dy_cam = y - CAMERA_Y_M
        angle_cam = math.atan2(dy_cam, dx_cam)
        rng_cam = math.hypot(dx_cam, dy_cam)

        for bearing, half_cone, c_slant in angular_cones:
            if abs(_angle_diff(angle_cam, bearing)) <= half_cone:
                # If coarse range is known, only mask points near the pallet (don't mask
                # an obstacle right in front of the robot when looking at far pallet x3)
                if c_slant is None or abs(rng_cam - c_slant) <= max(0.60, 0.35 * c_slant):
                    is_pallet_point = True
                    break

        if not is_pallet_point:
            filtered_obstacles.append(raw)

    return filtered_obstacles


def estimate_road_axis_relative(lidar_points_base):
    """Estimate straight aisle direction relative to base_link from long LiDAR lines."""
    points = []
    for row in lidar_points_base or []:
        xy = _extract_xy(row)
        if xy is None:
            continue
        x, y = xy
        r = math.hypot(x, y)
        a = math.atan2(y, x)
        if 0.25 <= r <= 5.5:
            points.append((a, r, x, y))
    points.sort(key=lambda p: p[0])
    if len(points) < 12:
        return None

    clusters, cur, last = [], [], None
    for p in points:
        if last is None:
            cur = [p]
        elif abs(p[0] - last[0]) <= math.radians(1.5) and abs(p[1] - last[1]) <= 0.18:
            cur.append(p)
        else:
            if cur:
                clusters.append(cur)
            cur = [p]
        last = p
    if cur:
        clusters.append(cur)

    candidates = []
    for cl in clusters:
        if len(cl) < 7:
            continue
        fit = _fit_tls_line([(p[2], p[3]) for p in cl])
        if fit is None:
            continue
        mx, my, theta, rms, span, _, _ = fit
        theta = _axial_angle(theta)
        if abs(theta) > math.radians(28):
            continue
        if span < 0.55 or rms > 0.065:
            continue
        side_bonus = min(abs(my), 1.5)
        score = span / (0.02 + rms) + 0.4 * side_bonus
        candidates.append((score, theta))

    if not candidates:
        return None
    candidates.sort(reverse=True)
    best = [a for _, a in candidates[:3]]
    yaw = median(best)
    if abs(yaw) > math.radians(20):
        return None
    return yaw



# Survey only: sparse laser feet are accumulated by physical scan ID in HOME.
# This does NOT infer the insertion face yaw or the clear opening width.
def _collect_sparse_roi_scan(obs, *, fx, cx, pose_home, points_base, scan_ns):
    try:
        stamp = int(scan_ns)
        px = float(pose_home['x'])
        py = float(pose_home['y'])
        yaw = float(pose_home['yaw'])
        beta = -math.atan2(float(obs['cx']) - float(cx), float(fx))
        half = min(math.radians(18.0), max(math.radians(3.5),
            math.atan2(float(obs['width'])*0.5, float(fx))+math.radians(2.0)))
        if stamp <= 0 or not all(math.isfinite(v) for v in (px,py,yaw,beta,half)):
            return None
    except (ValueError, KeyError, TypeError, OverflowError, ZeroDivisionError):
        return None
    c, si = math.cos(yaw), math.sin(yaw)
    rows = []
    for raw in points_base or ():
        xy = _extract_xy(raw)
        if xy is None:
            continue
        x, y = xy
        if not 0.15 <= math.hypot(x,y) <= 3.5:
            continue
        cam_ang = math.atan2(y - CAMERA_Y_M, x - CAMERA_X_M)
        if abs(_angle_diff(cam_ang,beta)) > half:
            continue
        rows.append((px+c*x-si*y,py+si*x+c*y))
    return {'stamp':stamp,'xy':rows[:75], 'pose':(px,py,yaw)} if rows else None


def _multiview_sparse_two_legs(scans, bearing, *, width, inner_width):
    """Locate two compact foot supports in HOME, independent of view angle.

    1-2 points/foot/scan are permitted. Use the pair's own physical plane
    for central occupancy, not equal range along the camera sightline.
    Background is optional evidence for a VIEW ONLY target; absence of a
    return does not verify a clear opening. Docking must remeasure the pair.
    """
    scans_by_stamp = {row['stamp']:row for row in scans if row.get('xy')}
    if len(scans_by_stamp) < 5:
        return None
    c, si = math.cos(bearing), math.sin(bearing)
    pts = []
    for stamp, row in scans_by_stamp.items():
        for x,y in row['xy']:
            pts.append((x*c+y*si, -x*si+y*c, stamp, x, y))
    if len(pts)<10:
        return None
    # Build local support for all occupied 6 cm cells. Nearby cells in HOME
    # merge TF jitter and sub-2-ray laser sampling of a narrow foot.
    grid = {}
    for q,t,stamp,x,y in pts:
        key=(round(q/0.06),round(t/0.06))
        grid.setdefault(key,[]).append((q,t,stamp,x,y))
    groups = []
    for (iq,it) in grid:
        q0,t0=iq*0.06,it*0.06
        neighbors=[p for di in (-2,-1,0,1,2) for dj in (-2,-1,0,1,2)
                   for p in grid.get((iq+di,it+dj),())
                   if abs(p[0]-q0)<0.075 and abs(p[1]-t0)<0.075]
        stamps={p[2] for p in neighbors}
        if len(stamps)<2 or len(neighbors)<3:
            continue
        q=median(p[0] for p in neighbors)
        t=median(p[1] for p in neighbors)
        if not (0.30 <= q <= 3.5):
            continue
        if any(abs(q-old[0])<0.045 and abs(t-old[1])<0.045 for old in groups):
            continue
        groups.append((q,t,stamps))
    # At 1.25m, a 5cm foot spans about 2.3 degrees. Requiring >=3 rays in
    # ONE scan rejects it; requiring independent scans does not.
    best = None
    nominal=(width+inner_width)*0.5
    for a in groups:
        for b in groups:
            if a[1]<=b[1]:
                continue
            separation=math.hypot(a[0]-b[0], a[1]-b[1])
            if not max(0.27,nominal-0.085)<=separation<=min(0.58,nominal+0.085):
                continue
            qmid=(a[0]+b[0])/2
            tmid=(a[1]+b[1])/2
            xmid=qmid*c-tmid*si
            ymid=qmid*si+tmid*c
            bearing_err=abs(_angle_diff(math.atan2(ymid,xmid),bearing))
            if bearing_err>math.radians(14):
                continue
            # Pair-local normal points away from HOME/viewer. The transverse
            # unit vector joins the two supports, even at oblique angles.
            tq,tt=(a[0]-b[0])/separation,(a[1]-b[1])/separation
            nq,nt=tt,-tq
            local = [((q-qmid)*nq+(t-tmid)*nt,
                      (q-qmid)*tq+(t-tmid)*tt, stamp)
                     for q,t,stamp,_,_ in pts]
            center_half=min(0.090, 0.23*separation)
            center_near={stamp for axial,lat,stamp in local
                         if abs(lat)<center_half and abs(axial)<0.075}
            if len(center_near)>=2:
                continue
            bg_points=[(axial,stamp) for axial,lat,stamp in local
                       if abs(lat)<center_half and 0.18 < axial < 1.30]
            middle_bg={stamp for _,stamp in bg_points}
            foot_scans=a[2] | b[2]
            if len(foot_scans)<4:
                continue
            # Keep the nearest plausible physical pair, prefer nominal width
            # and independent support. Background is evidence, not a gate.
            score=(qmid, bearing_err, abs(separation-nominal),
                   -min(len(middle_bg),2), -len(a[2])-len(b[2]))
            if best is None or score<best[0]:
                best=(score,xmid,ymid,len(foot_scans),len(middle_bg),separation,
                      len(a[2]),len(b[2]),qmid,
                      qmid+median(v for v,_ in bg_points) if bg_points else None)
    if best is None:
        return None
    _,xh,yh,n_scans,n_gap,sep,n_left,n_right,qnear,qbackground=best
    return {'x_home_m':xh,'y_home_m':yh,'samples':n_scans,
            'gap_scans':n_gap,'leg_separation_m':sep,
            'left_scan_hits':n_left,'right_scan_hits':n_right,
            'feet_axial_home_m':qnear, 'background_axial_home_m':qbackground}


def _home_pair_consensus(rows, minimum=3):
    """Consensus using distinct scan stamps and fixed-frame XY, not base depth."""
    samples = list({r['scan_stamp_ns']: r for r in rows
                    if isinstance(r.get('scan_stamp_ns'), int)
                    and r['scan_stamp_ns'] > 0}.values())
    best = []
    for seed in samples:
        x,y=seed['x_home_m'],seed['y_home_m']
        xt=max(0.08,0.07*max(0.5,abs(x)))
        yt=max(0.10,0.05*max(1.0,abs(y)))
        inliers=[r for r in samples if abs(r['x_home_m']-x)<=xt
                 and abs(r['y_home_m']-y)<=yt]
        if len(inliers)>len(best):
            best=inliers
    if len(best)<minimum:
        return []
    x=median(r['x_home_m'] for r in best)
    y=median(r['y_home_m'] for r in best)
    xt=max(0.08,0.07*max(0.5,abs(x)))
    yt=max(0.10,0.05*max(1.0,abs(y)))
    best=[r for r in best if abs(r['x_home_m']-x)<=xt
          and abs(r['y_home_m']-y)<=yt]
    return best if len(best)>=minimum else []

class SurveyAccumulator:
    def __init__(self, fx=764.583, cx=292.832, pallet_width=0.46,
                 pallet_inner_width=0.36, required_hits=3):
        self.fx = float(fx)
        self.cx = float(cx)
        self.width = float(pallet_width)
        self.inner_width = float(pallet_inner_width)
        self.required_hits = int(required_hits)
        self.tracks = []
        self.frames = 0
        self.last_image_width = 640
        self.frozen_track_ids = None
        self.last_detections = []
        self.vision_gate_counts = {
            'READY': 0, 'MISSING_OR_AMBIGUOUS_GOODS': 0,
            'PALLET_CLIPPED_IN_IMAGE': 0,
        }

    def freeze_initial_count(self):
        if self.frozen_track_ids is None:
            self.frozen_track_ids = {
                id(t) for t in self.tracks if t.get('labels') and t['hits'] >= 1
            }

    def update(self, detections, *, image_width=640, pose_home=None,
               lidar_points_base=None, lidar_pose_home=None,
               road_yaw_home=None, lidar_scan_stamp_ns=None):
        self.frames += 1
        self.last_image_width = int(image_width)
        self.last_detections = detections if isinstance(detections, list) else []
        if pose_home is None:
            pose_home = {'x': 0.0, 'y': 0.0, 'yaw': -math.pi / 2}
        yaw = float(pose_home['yaw'])
        # Road axis relative to the robot when the LiDAR scan was captured.
        # During the right-90 survey, the true aisle is near +/-90deg in base,
        # so the old line-fit fallback-to-zero would mislabel x_aisle as base X.
        if road_yaw_home is not None and lidar_pose_home is not None:
            road_yaw = _angle_diff(float(road_yaw_home),
                                   float(lidar_pose_home['yaw']))
        else:
            road_yaw = estimate_road_axis_relative(lidar_points_base) or 0.0
        obs_list = pallet_observations(detections, image_width=image_width)
        # During LEFT 90deg inventory sweep, process image candidates in stable order
        # when two complete candidates appear in the same image.
        obs_list.sort(key=lambda o: float(o['cx']))
        used = set()

        for obs in obs_list:
            reason = obs['vision_reject_reason']
            self.vision_gate_counts[reason] += 1
            if not obs['confirmed_target']:
                continue
            global_bearing = yaw + math.atan2(self.cx - obs['cx'], self.fx)
            options = []
            for i, t in enumerate(self.tracks):
                if i in used or self.frames - t['last_frame'] > 12:
                    continue
                angle_error = abs(_angle_diff(global_bearing, median(t['bearings'])))
                uncertain = not t['coordinates']
                limit = .20 if uncertain else .095
                label_ok = not t['labels'] or obs['label'] in t['labels']
                if angle_error < limit and label_ok:
                    options.append((angle_error, i))

            if options:
                i = min(options)[1]
                t = self.tracks[i]
            else:
                if self.frozen_track_ids is not None:
                    continue
                i = len(self.tracks)
                t = {
                    'bearings': [], 'cx': [], 'width': [], 'labels': [],
                    'coordinates': [], 'sparse_scans': [],
                    'sparse_width':self.width,'sparse_inner_width':self.inner_width,
                    'last_frame': self.frames, 'hits': 0,
                }
                self.tracks.append(t)

            used.add(i)
            t['bearings'].append(global_bearing)
            t['cx'].append(obs['cx'])
            t['width'].append(obs['width'])
            for key in ('bearings', 'cx', 'width'):
                if len(t[key]) > 15:
                    t[key].pop(0)
            t['labels'].append(obs['label'])

            # Collect sparse foot returns across DISTINCT LaserScans. A wall
            # returns many rays in one scan but cannot itself form two feet.
            if (lidar_pose_home is not None and lidar_points_base is not None
                    and lidar_scan_stamp_ns is not None):
                sparse = _collect_sparse_roi_scan(
                    obs, fx=self.fx, cx=self.cx, pose_home=lidar_pose_home,
                    points_base=lidar_points_base, scan_ns=lidar_scan_stamp_ns)
                if (sparse is not None and not any(
                        row['stamp']==sparse['stamp'] for row in t['sparse_scans'])):
                    t['sparse_scans'].append(sparse)
                    t['sparse_scans'] = t['sparse_scans'][-30:]

            # No camera-width distance in production survey. Camera identifies
            # an object and its rough bearing; LiDAR supplies all metric XY.
            fused = lidar_fused_projection(
                obs, fx=self.fx, cx=self.cx,
                pose_home=lidar_pose_home if lidar_pose_home is not None else
                          (pose_home if lidar_points_base is None else None),
                lidar_points_base=lidar_points_base, coarse=None,
                road_yaw=road_yaw, pallet_width=self.width,
                pallet_inner_width=self.inner_width,
            )
            coord = fused
            if coord is not None:
                coord = dict(coord)
                if lidar_scan_stamp_ns is not None:
                    # Unique physical LaserScan samples, not YOLO frame count.
                    # One scan can match many camera frames during a slow turn.
                    try:
                        scan_stamp = int(lidar_scan_stamp_ns)
                    except (TypeError, ValueError, OverflowError):
                        scan_stamp = 0
                    if scan_stamp > 0:
                        coord['scan_stamp_ns'] = scan_stamp
                        if any(c.get('scan_stamp_ns') == scan_stamp
                               for c in t['coordinates']):
                            coord = None
            if coord is not None:
                t['coordinates'].append(coord)
                # Keep 20 samples PER geometry method; coarse frames
                # cannot evict two-sided paired LiDAR evidence.
                same = [j for j, c in enumerate(t['coordinates'])
                        if c.get('method') == coord.get('method')]
                if len(same) > 20:
                    t['coordinates'].pop(same[0])

            t['hits'] += 1
            t['last_frame'] = self.frames

    # SURVEY_TRACK_DEDUP_V1: physical identities are not YOLO track IDs.
    @staticmethod
    def _survey_track_anchor(track):
        """Prefer 2D LiDAR HOME/ROAD coordinates; use coarse coordinates only as a gate."""
        coords = track.get('coordinates', ())
        confirmed = [c for c in coords if c.get('method')=='LIDAR_OPENING_FUSED'
                     and c.get('opening_verified') is True]
        if len(confirmed)>=3:
            return (median(c['x_home_m'] for c in confirmed),
                    median(c['y_home_m'] for c in confirmed),3)
        sparse = _multiview_sparse_two_legs(
            track.get('sparse_scans', ()),median(track['bearings']),
            width=track.get('sparse_width',0.46),
            inner_width=track.get('sparse_inner_width',0.36)) if track.get('bearings') else None
        if sparse is not None:
            return (sparse['x_home_m'],sparse['y_home_m'],2)
        for method, rank in (('LIDAR_OPENING_FUSED', 3),
                              ('LIDAR_SURVEY_FACE', 2),
                              ('PALLET_WIDTH_COARSE', 0)):
            sample = [c for c in coords if c.get('method') == method
                      and math.isfinite(float(c.get('x_home_m', float('nan'))))
                      and math.isfinite(float(c.get('y_home_m', float('nan'))))]
            if sample:
                return (median(float(c['x_home_m']) for c in sample),
                        median(float(c['y_home_m']) for c in sample), rank)
        return None

    @staticmethod
    def _survey_track_label(track):
        labels = track.get('labels', ())
        return max(LABELS, key=labels.count) if labels else None

    @classmethod
    def _survey_same_pallet(cls, left, right):
        """Merge only supported 2D coincidences; do not merge on bearing alone.

        Two separated pallets can be collinear from HOME. A bearing-only merge
        would silently discard a real source pallet, so coordinates are required.
        """
        a, b = cls._survey_track_anchor(left), cls._survey_track_anchor(right)
        if a is None or b is None:
            return False
        distance = math.hypot(a[0] - b[0], a[1] - b[1])
        angle_a = median(left['bearings'])
        angle_b = median(right['bearings'])
        angle = abs(_angle_diff(angle_a, angle_b))
        label_conflict = cls._survey_track_label(left) != cls._survey_track_label(right)
        if label_conflict:
            # If two independently metric-located items overlap nearly exactly,
            # it is a class-label conflict, not two separate pallets.
            return a[2] >= 2 and b[2] >= 2 and distance <= 0.12 and angle <= 0.09
        if a[2] >= 2 and b[2] >= 2:
            return distance <= 0.22 and angle <= 0.12
        # At least one estimate is monocular: tighter bearing + bbox size gate.
        sizes_a, sizes_b = left.get('width', ()), right.get('width', ())
        if not sizes_a or not sizes_b:
            return False
        wa, wb = median(sizes_a), median(sizes_b)
        if min(wa, wb) <= 1.0 or max(wa, wb) / min(wa, wb) > 1.27:
            return False
        return distance <= 0.25 and angle <= 0.055

    def _survey_unique_tracks(self):
        """Create per-inventory snapshots. Keep original tracking state unchanged."""
        eligible = [t for t in self.tracks
                    if t.get('labels') and
                    (self.frozen_track_ids is None or id(t) in self.frozen_track_ids)]
        groups = []
        for track in eligible:
            assigned = False
            for group in groups:
                # Compare with EVERY original member to prevent transitive
                # merging (A close to B, B close to C, A far from C).
                if all(self._survey_same_pallet(track, member) for member in group):
                    group.append(track)
                    assigned = True
                    break
            if not assigned:
                groups.append([track])
        consolidated = []
        for group in groups:
            tracks = {
                'bearings': [], 'cx': [], 'width': [], 'labels': [],
                'coordinates': [], 'sparse_scans': [], 'hits': 0,
                'sparse_width':self.width,'sparse_inner_width':self.inner_width,
                'track_fragments': len(group), 'last_frame': 0,
            }
            for track in group:
                for key in ('bearings', 'cx', 'width', 'labels', 'coordinates', 'sparse_scans'):
                    tracks[key].extend(track.get(key, []))
                tracks['hits'] += int(track.get('hits', 0))
                tracks['last_frame'] = max(tracks['last_frame'], track['last_frame'])
            # Neither misspelled observations nor a label conflict can silently
            # give a pallet a warehouse destination without a review.
            counts = [tracks['labels'].count(label) for label in LABELS]
            tracks['label_conflict'] = min(counts) > 0 and (
                max(counts) < 3 * min(counts))
            if tracks['hits'] >= self.required_hits:
                consolidated.append(tracks)
        return consolidated

    def inventory_track_stats(self):
        raw = sum(1 for t in self.tracks if t.get('labels')
                  and t.get('hits', 0) >= self.required_hits
                  and (self.frozen_track_ids is None or id(t) in self.frozen_track_ids))
        groups = self._survey_unique_tracks()
        return {'raw_confirmed': raw, 'raw_all': len(self.tracks),
                'unique_confirmed': len(groups),
                'merged_fragments': sum(max(0, t['track_fragments'] - 1)
                                        for t in groups)}

    def inventory(self):
        result = []
        source_id = -1
        for t in self._survey_unique_tracks():

            source_id += 1
            label = max(LABELS, key=t['labels'].count)
            allc = t['coordinates']
            paired = [c for c in allc if c['method'] in (
                'LIDAR_OPENING_FUSED','LIDAR_SURVEY_FACE')]
            fused = [c for c in allc if c['method'] == 'CAMERA_LIDAR_FUSED']
            pallet = [c for c in allc if c['method'] == 'PALLET_WIDTH_COARSE']
            sparse = _multiview_sparse_two_legs(
                t.get('sparse_scans', ()), median(t['bearings']),
                width=self.width,inner_width=self.inner_width)
            verified_paired = [c for c in paired
                if c['method']=='LIDAR_OPENING_FUSED' and
                c.get('opening_verified') is True and
                isinstance(c.get('scan_stamp_ns'),int)]

            # Physical XY must agree in HOME, even if base_link depth changes
            # with the sweep. A coarse pair can authorize observation ONLY.
            verified_paired = _home_pair_consensus(verified_paired)
            paired_view = _home_pair_consensus(paired)
            if verified_paired:
                selected = verified_paired
                method = 'LIDAR_OPENING_FUSED'
                movement_authorized = True
                face_geometry_verified = True
            elif sparse is not None:
                # Independent foot supports authorize an external view only.
                # A deeper middle return is useful, but not required here.
                latest = t.get('sparse_scans', ())[-1]
                xh,yh=float(sparse['x_home_m']),float(sparse['y_home_m'])
                # The per-scan base projection is diagnostic only; HOME/map
                # XY is authoritative for the initial camera viewpoint.
                rp=latest.get('pose',(0.0,0.0,0.0))
                dc,ds=math.cos(rp[2]),math.sin(rp[2])
                base_x=dc*(xh-rp[0])+ds*(yh-rp[1])
                base_y=-ds*(xh-rp[0])+dc*(yh-rp[1])
                row={'x_home_m':xh,'y_home_m':yh,
                    'depth_approx_m':base_x,
                    'slant_range_approx_m':math.hypot(base_x,base_y),
                    'x_forward_m':base_x,'y_lateral_m':base_y,
                    'x_aisle_m':base_x}
                selected = [row]*3
                method = 'LIDAR_ROI_VIEW_ONLY'
                movement_authorized = True
                face_geometry_verified = False
            elif paired_view:
                selected = paired_view
                method = 'LIDAR_ROI_VIEW_ONLY'
                movement_authorized = True
                face_geometry_verified = False
            elif len(fused) >= 3:
                selected = fused
                method = 'CAMERA_LIDAR_FUSED_UNCONFIRMED'
                movement_authorized = False
                face_geometry_verified = False
            else:
                selected = pallet
                method = 'PALLET_WIDTH_COARSE'
                movement_authorized = False
                face_geometry_verified = False

            projection = None
            if len(selected) >= 3:
                xs0 = [c['x_home_m'] for c in selected]
                ys0 = [c['y_home_m'] for c in selected]
                ds0 = [c['depth_approx_m'] for c in selected]
                mx0 = median(xs0)
                my0 = median(ys0)
                md0 = median(ds0)

                if movement_authorized:
                    x_limit = max(0.08, 0.07 * max(0.5, abs(mx0)))
                    y_limit = max(0.10, 0.05 * max(1.0, abs(my0)))
                    d_limit = max(0.12, 0.07 * abs(md0))
                else:
                    x_limit = max(.13, .18 * abs(mx0))
                    y_limit = max(.18, .12 * max(1.0, abs(my0)))
                    d_limit = .22 * abs(md0)

                inliers = [
                    c for c in selected
                    if abs(c['x_home_m'] - mx0) <= x_limit
                    and abs(c['y_home_m'] - my0) <= y_limit
                    and (movement_authorized or abs(c['depth_approx_m'] - md0) <= d_limit)
                ]

                if len(inliers) >= 3:
                    mx = median(c['x_home_m'] for c in inliers)
                    my = median(c['y_home_m'] for c in inliers)
                    md = median(c['depth_approx_m'] for c in inliers)
                    ms = median(c['slant_range_approx_m'] for c in inliers)
                    xf = median(c.get('x_forward_m', c['depth_approx_m']) for c in inliers)
                    yl = median(c.get('y_lateral_m', 0.0) for c in inliers)
                    xa = median(c.get('x_aisle_m', xf) for c in inliers)

                    projection = {
                        'x_home_m': round(mx, 3),
                        'y_home_m': round(my, 3),
                        'x_forward_m': round(xf, 3),   # Khoang cach X tien (x1, x2, x3)
                        'y_lateral_m': round(yl, 3),   # Do lech ngang Y (trai +, phai -)
                        'x_aisle_m': round(xa, 3),     # Khoang cach tien doc truc hanh lang
                        'depth_approx_m': round(md, 3),
                        'slant_range_approx_m': round(ms, 3),
                        'method': method,
                        'samples': len(inliers),
                        'samples_total': len(selected),
                        'movement_authorized': movement_authorized,
                        'face_geometry_verified': face_geometry_verified,
                        'view_only': method == 'LIDAR_ROI_VIEW_ONLY',
                        'opening_verified': face_geometry_verified and all(
                            c.get('opening_verified',False) for c in inliers),
                    }
                    if method == 'LIDAR_ROI_VIEW_ONLY' and sparse is not None:
                        projection['samples'] = int(sparse['samples'])
                        projection['samples_total'] = len(t.get('sparse_scans', ()))
                        projection['gap_scans'] = int(sparse['gap_scans'])
                        projection['left_scan_hits'] = int(sparse['left_scan_hits'])
                        projection['right_scan_hits'] = int(sparse['right_scan_hits'])
                        projection['side_separation_m'] = round(sparse['leg_separation_m'],3)
                        projection['feet_axial_home_m'] = round(sparse['feet_axial_home_m'],3)
                        projection['background_axial_home_m'] = (round(sparse['background_axial_home_m'],3)
                            if sparse['background_axial_home_m'] is not None else None)
                    if face_geometry_verified:
                        projection['entry_yaw_home_rad'] = round(median(
                            c['entry_yaw_home_rad'] for c in inliers), 6)
                        projection['side_x_delta_m'] = round(median(
                            c['side_x_delta_m'] for c in inliers), 4)
                        projection['side_separation_m'] = round(median(
                            c['side_separation_m'] for c in inliers), 4)
                        projection['lidar_points_median'] = int(
                            median(c.get('lidar_points', 0) for c in inliers)
                        )
                        projection['lidar_line_rms_m'] = round(
                            median(c.get('lidar_line_rms_m', 0.0) for c in inliers), 4
                        )

            result.append({
                'source_id': source_id,
                'cx': median(t['cx']),
                'width': median(t['width']),
                'label': label,
                'hits': t['hits'],
                'track_fragments': t['track_fragments'],
                'label_conflict': t['label_conflict'],
                'bearing_home_rad': round(median(t['bearings']), 4),
                'projection': projection,
            })

        # Inventory is in first-seen track order, NOT sorted by HOME X.
        return result

    def get_forward_targets_x(self, only_authorized=True):
        """Return targets sorted from nearest to farthest forward distance: [x1, x2, x3]."""
        valid = []
        for item in self.inventory():
            proj = item.get('projection')
            if not proj:
                continue
            if only_authorized and not proj.get('movement_authorized', False):
                continue
            valid.append({
                'source_id': item['source_id'],
                'label': item['label'],
                'x_forward_m': proj['x_forward_m'],
                'x_aisle_m': proj['x_aisle_m'],
                'y_lateral_m': proj['y_lateral_m'],
                'slant_range_m': proj['slant_range_approx_m'],
                'x_home_m': proj['x_home_m'],
                'y_home_m': proj['y_home_m'],
            })
        valid.sort(key=lambda t: t['x_forward_m'])
        for idx, t in enumerate(valid, start=1):
            t['target_order'] = f'x{idx}'
        return valid

    def filter_obstacles(self, lidar_points_base):
        """Return lidar_points_base with all tracked/detected pallets removed."""
        return filter_lidar_obstacles(
            lidar_points_base,
            detections=self.last_detections,
            inventory_items=self.inventory(),
            fx=self.fx,
            cx=self.cx,
            image_width=self.last_image_width,
        )

    def projection_diagnostics(self):
        details = [
            'VISION_TARGET_GATE: complete=%d missing_goods=%d pallet_clipped=%d' % (
                self.vision_gate_counts['READY'],
                self.vision_gate_counts['MISSING_OR_AMBIGUOUS_GOODS'],
                self.vision_gate_counts['PALLET_CLIPPED_IN_IMAGE'])
        ]
        visible_index = 0
        for t in self._survey_unique_tracks():
            visible_index += 1
            label = max(LABELS, key=t['labels'].count)
            paired = [c for c in t['coordinates'] if c['method'] in (
                'LIDAR_OPENING_FUSED','LIDAR_SURVEY_FACE')]
            fused = [c for c in t['coordinates'] if c['method'] == 'CAMERA_LIDAR_FUSED']
            pallet = [c for c in t['coordinates'] if c['method'] == 'PALLET_WIDTH_COARSE']

            fused_inliers = 0
            if len(fused) >= 3:
                mx = median(c['x_home_m'] for c in fused)
                my = median(c['y_home_m'] for c in fused)
                x_limit = max(0.08, 0.07 * max(0.5, abs(mx)))
                y_limit = max(0.10, 0.05 * max(1.0, abs(my)))
                fused_inliers = sum(
                    1 for c in fused
                    if abs(c['x_home_m'] - mx) <= x_limit
                    and abs(c['y_home_m'] - my) <= y_limit
                )

            sparse = _multiview_sparse_two_legs(
                t.get('sparse_scans', ()),median(t['bearings']),
                width=self.width,inner_width=self.inner_width)
            if _home_pair_consensus([c for c in paired if c.get('opening_verified')]):
                reason = 'OK_LIDAR_FACE_CONFIRMED'
            elif sparse is not None:
                reason = ('OK_CAMERA_GUIDED_TWO_FEET_VIEW_ONLY: '
                          'feet_x=%+.2f feet_y=%+.2f sep=%.2f '
                          'near_axial=%.2f background_axial=%s '
                          'left_scans=%d right_scans=%d gap_scans=%d' % (
                          sparse['x_home_m'],sparse['y_home_m'],
                          sparse['leg_separation_m'],sparse['feet_axial_home_m'],
                          ('%.2f' % sparse['background_axial_home_m']
                           if sparse['background_axial_home_m'] is not None else 'UNOBSERVED'),
                          sparse['left_scan_hits'],sparse['right_scan_hits'],
                          sparse['gap_scans']))
            elif _home_pair_consensus(paired):
                reason = 'OK_HOME_PAIRED_XY_VIEW_ONLY'
            elif fused_inliers >= 5:
                reason = 'WALL_OR_SINGLE_CLUSTER_NOT_AUTHORIZED_NEED_TWO_LEGS'
            elif fused_inliers >= 3:
                reason = 'FUSED_XY_CONSISTENT_BUT_NEED_TWO_LEGS'
            elif len(fused) >= 3:
                reason = 'FUSED_COUNT_OK_BUT_CONSENSUS_FAIL'
            else:
                reason = 'NEED_3_CAMERA_LIDAR_FUSED_SAMPLES'

            details.append('item=%d lidar_opening_samples=%d; Nav2 requires >=3 consistent samples' % (visible_index,len(paired)))
            details.append(
                'item=%d label=%s hits=%d fused=%d fused_inliers=%d '
                'pallet_coarse=%d reason=%s' % (
                    visible_index, label, t['hits'], len(fused), fused_inliers,
                    len(pallet), reason,
                )
            )
        if not details:
            details.append('no frozen loaded-pallet track eligible for metric diagnostics')
        return details
