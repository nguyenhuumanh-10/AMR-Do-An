"""LiDAR geometry of a physical pallet opening, without marker dependencies.

Dimensions describe DIFFERENT boundaries (all in metres):
- outside width: outside edges of both legs (nominal 0.46)
- inside width: usable empty slot between the inside edges (nominal 0.36)
- depth: inside penetration from front face (nominal 0.30)

For pickup, require observed LiDAR returns on BOTH legs that resolve their
inside and outside lateral edges. Do not promote a 0.46m outside-to-outside
span to a 0.46m *opening*. A back wall visible through the aperture is not a
third pallet leg; its separate depth is estimated if sufficiently observed.

The caller confirms >=3 distinct scans in the odom frame. A missing result
means geometry was not resolved, never a license to drive blind.
"""
import math
from statistics import median


def _xy(raw):
    try:
        if isinstance(raw, dict):
            x, y = raw.get('x', raw.get('x_m')), raw.get('y', raw.get('y_m'))
        elif len(raw) >= 4:
            x, y = raw[2], raw[3]
        else:
            x, y = raw[0], raw[1]
        x, y = float(x), float(y)
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None
    except (TypeError, ValueError, KeyError, IndexError, AttributeError, OverflowError):
        return None


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))



def select_frozen_source_front_points(points_base, *, robot_pose_map_at_scan,
                                      source_map_xy, pallet_width_m,
                                      pallet_inner_width_m, pallet_depth_m,
                                      face_yaw_map=None,
                                      excluded_source_map_xy=(),
                                      reacquire=False):
    """Select ONLY the survey-frozen ACTIVE Pn's front-row spatial region.

    The map XY was obtained at survey, not from a new LiDAR opening. Every
    scan point is transformed into map at its own timestamp; no nearest-gap
    selection among all pallets is permitted here.

    For survey-verified faces use their saved normal and the pre-existing
    5.5cm association tolerance. For coarse source XY, use the camera/scan
    projection uncertainty already used in initial_survey (0.10m lateral,
    0.12m axial). Source XY represents the front row, not the pallet centre.
    The rear row at nominal 0.30m is outside either front-row slab.
    This is spatial association, not semantic per-point recognition.
    """
    try:
        rx, ry, ra = (float(v) for v in robot_pose_map_at_scan)
        sx, sy = (float(v) for v in source_map_xy)
        outside, inside, depth = (float(pallet_width_m),
                                  float(pallet_inner_width_m),
                                  float(pallet_depth_m))
        face_yaw = None if face_yaw_map is None else float(face_yaw_map)
    except (ValueError, TypeError, IndexError, OverflowError):
        return []
    if (not all(math.isfinite(v) for v in (rx, ry, ra, sx, sy,
                                          outside, inside, depth))
            or (face_yaw is not None and not math.isfinite(face_yaw))
            or not (0.0 < inside < outside) or depth <= 0.0):
        return []
    if face_yaw is None:
        face_yaw = math.atan2(sy-ry, sx-rx)
        # Use the existing Pn face-association tolerance (5.5cm):
        # a wider 10cm gate would admit the near-side leg of adjacent P2.
        lateral_extent = outside/2.0 + 0.055
        depth_extent = (outside-inside)/2.0 + 0.12
    else:
        lateral_extent = outside/2.0 + 0.055
        depth_extent = (outside-inside)/2.0 + 0.055
    if reacquire:
        # Existing coarse survey uncertainty. Nearest-source partition below
        # still excludes neighbours. Do not admit the rear row.
        lateral_extent = outside/2.0 + 0.10
        depth_extent = min(depth/2.0, (outside-inside)/2.0 + 0.12)
    cr, sr = math.cos(ra), math.sin(ra)
    cf, sf = math.cos(face_yaw), math.sin(face_yaw)
    result=[]
    for point in points_base or ():
        xy = _xy(point)
        if xy is None:
            continue
        bx, by=xy
        wx = rx + cr*bx - sr*by
        wy = ry + sr*bx + cr*by
        dx,dy = wx-sx,wy-sy
        axial = cf*dx+sf*dy
        lateral = -sf*dx+cf*dy
        if abs(axial) <= depth_extent and abs(lateral) <= lateral_extent:
            # Frozen source centres partition the scan spatially: if a point
            # belongs more closely to P2/P3 than to Pn, it is not usable.
            target_d2 = dx*dx + dy*dy
            if any((wx-float(other[0]))**2 + (wy-float(other[1]))**2
                   <= target_d2 for other in excluded_source_map_xy):
                continue
            result.append((bx,by))
    return result


def select_locked_pallet_front_points(points_base, *, odom_pose_at_scan,
                                      locked_face_odom, pallet_width_m,
                                      pallet_inner_width_m,
                                      association_tolerance_m=0.055,
                                      excluded_source_odom_xy=(),
                                      locked_front_legs_odom_xy=None):
    """Use the two physical FRONT legs frozen from verified LiDAR scans.

    During DockRobot, ``locked_front_legs_odom_xy`` contains the exact left
    and right front-leg centres, each frozen alongside its map-frame position.
    LiDAR returns are associated with either centre in the stationary odom
    frame, NOT with an ROI that rotates as the AMR approaches the pallet.
    A rear leg (0.30 m farther into the pallet) or a neighboring P2 foot can
    never become a replacement front-leg pair merely by forming a valid gap.

    The existing 0.055 m identity tolerance is reused for each leg; no new
    threshold or motion blocking state is introduced. The old face-slab
    selection is retained for standalone callers that do not supply anchors.
    Full /scan for collision monitoring is never cropped.
    """
    try:
        rx,ry,ra = (float(v) for v in odom_pose_at_scan)
        fx,fy,fa = (float(v) for v in locked_face_odom)
        outside=float(pallet_width_m)
        inside=float(pallet_inner_width_m)
        tolerance=float(association_tolerance_m)
        legs = None
        if locked_front_legs_odom_xy is not None:
            if len(locked_front_legs_odom_xy) != 2:
                return []
            legs = tuple((float(leg[0]),float(leg[1]))
                         for leg in locked_front_legs_odom_xy)
    except (ValueError, TypeError, IndexError, OverflowError):
        return []
    valid = (rx,ry,ra,fx,fy,fa,outside,inside,tolerance)
    if legs is not None:
        valid += tuple(v for leg in legs for v in leg)
    if (not all(math.isfinite(v) for v in valid)
            or not (0.0 < inside < outside) or tolerance < 0.0):
        return []
    lateral_extent = outside/2.0  # physical width of Pn only
    axial_extent = (outside-inside)/2.0 + tolerance
    cr,sr = math.cos(ra),math.sin(ra)
    cf,sf = math.cos(fa),math.sin(fa)
    points=[]
    for raw in points_base or ():
        xy=_xy(raw)
        if xy is None:
            continue
        bx,by=xy
        wx=rx+cr*bx-sr*by
        wy=ry+sr*bx+cr*by
        dx,dy=wx-fx,wy-fy
        if legs is not None:
            # Per-leg footprint in a fixed global frame, independent of the
            # robot's changing approach bearing or which gap looks closest.
            eligible = any(math.hypot(wx-lx,wy-ly)<=tolerance
                           for lx,ly in legs)
        else:
            axial=cf*dx+sf*dy
            lat=-sf*dx+cf*dy
            eligible = abs(axial)<=axial_extent and abs(lat)<lateral_extent
        if eligible:
            target_d2=min((wx-lx)**2+(wy-ly)**2 for lx,ly in legs) \
                if legs is not None else dx*dx+dy*dy
            if any((wx-float(other[0]))**2 + (wy-float(other[1]))**2
                   <= target_d2 for other in excluded_source_odom_xy):
                continue
            points.append((bx,by))
    return points


def _rear_obstacle(rows, face_x, face_y, yaw, inner_width, depth):
    """Look for an observed rear wall/obstacle through the CENTRAL aperture.

    Three central returns with a coherent depth and lateral extent are needed;
    a single infinite or missing LiDAR ray is not interpreted as free space.
    Returns distance from the entrance plane; None means NOT MEASURED.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    corridor = min(0.12, inner_width * 0.34)
    data = []
    for _, x, y in rows:
        fwd = c*(x-face_x) + s*(y-face_y)
        lat = -s*(x-face_x) + c*(y-face_y)
        if 0.075 < fwd < max(depth + 0.45, 0.65) and abs(lat) < corridor:
            data.append((fwd, lat))
    data.sort()
    groups = []
    current = []
    for point in data:
        if current and point[0]-current[-1][0] > 0.045:
            groups.append(current)
            current = []
        current.append(point)
    if current:
        groups.append(current)
    for group in groups:
        if (len(group) >= 3 and
                max(p[1] for p in group)-min(p[1] for p in group) >= 0.045 and
                max(p[0] for p in group)-min(p[0] for p in group) <= 0.065):
            return float(median(p[0] for p in group))
    return None


def _shared_front_plane(left_pts, right_pts, leg_thickness):
    """Fit the visible common front surface, not two cluster medians.

    Cross-leg point pairs hypothesize a normal. A valid plane must have
    transverse support on BOTH legs, near their visible leading surfaces.
    Points farther down a side face are not used to fit the normal.
    The 10 mm residual band is a fit tolerance, not a robot motion tolerance.
    """
    band = 0.010
    min_span = 0.45 * leg_thickness  # existing observed leg-width criterion
    left = [(p[1], p[2]) for p in left_pts]
    right = [(p[1], p[2]) for p in right_pts]

    def evaluate(yaw, forward):
        if abs(yaw) > math.radians(30.0):
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        groups, spans, ahead, residual = [], [], 0, 0.0
        for side in (left, right):
            values = [(c*x+s*y-forward, -s*x+c*y, x, y) for x,y in side]
            inliers = [p for p in values if abs(p[0]) <= band]
            if len(inliers) < 2:
                return None
            span = max(p[1] for p in inliers)-min(p[1] for p in inliers)
            if span + 1e-9 < min_span:
                return None
            # A competing rear/side plane cannot have substantial observed
            # material in FRONT of it. Permit one isolated noisy return.
            n_ahead = sum(p[0] < -band for p in values)
            if n_ahead > max(1, len(values)//5):
                return None
            ahead += n_ahead
            spans.append(span)
            residual += sum(abs(p[0]) for p in inliers)/len(inliers)
            groups.append([(p[2],p[3]) for p in inliers])
        # Prefer leading surfaces with broad support on both physical legs.
        score = (ahead, -min(spans), -sum(spans), residual)
        return score, groups

    def hypotheses(points):
        # Bound the work for a close, densely sampled post; evaluate every
        # observed point even when using fewer hypothesis seeds.
        if len(points) <= 16:
            return points
        return [points[round(i*(len(points)-1)/15)] for i in range(16)]

    best = None
    for lx,ly in hypotheses(left):
        for rx,ry in hypotheses(right):
            if ly <= ry:
                continue
            yaw = math.atan2(rx-lx, ly-ry)
            if abs(yaw) > math.radians(30.0):
                continue
            forward = math.cos(yaw)*lx+math.sin(yaw)*ly
            candidate = evaluate(yaw, forward)
            if candidate is not None and (best is None or candidate[0] < best[0]):
                best = candidate[0], candidate[1], yaw, forward
    if best is None:
        return None
    # Orthogonal least-squares (TLS) fit to the common-plane inliers.
    # The cross-leg baseline gives much more angular leverage than one foot.
    points = best[1][0]+best[1][1]
    mx = sum(x for x,y in points)/len(points)
    my = sum(y for x,y in points)/len(points)
    xx = sum((x-mx)**2 for x,y in points)
    yy = sum((y-my)**2 for x,y in points)
    xy = sum((x-mx)*(y-my) for x,y in points)
    tangent = 0.5*math.atan2(2*xy,xx-yy)
    yaw = _wrap(tangent-math.pi/2)
    if math.cos(yaw) < 0:
        yaw = _wrap(yaw+math.pi)
    forward = math.cos(yaw)*mx+math.sin(yaw)*my
    fitted = evaluate(yaw,forward)
    if fitted is None:
        return None
    return yaw, forward


def detect_pallet_opening(points_base, *, expected_bearing_rad,
                          pallet_width_m=0.46, pallet_inner_width_m=0.36,
                          pallet_depth_m=0.30, robot_width_m=0.278,
                          coarse_range_m=None, max_distance_m=3.0,
                          require_inner_edges=True,
                          rear_obstacle_points_base=None,
                          coarse_min_points=3,
                          refine_front_plane=False,
                          front_pair_locked=False):
    """Return measured inside-edge center/clearance and optional back wall.

    For pickup (default), both legs must show OUTER and INNER edges.
    Survey-only mode permits two coarse side clusters for Nav2 to approach an
    observation viewpoint; it NEVER reports a verified inner clearance.
    The camera bearing is a coarse identity gate, not a distance measurement.
    """
    try:
        bearing = float(expected_bearing_rad)
        outside = float(pallet_width_m)
        inside = float(pallet_inner_width_m)
        depth = float(pallet_depth_m)
        robot_width = float(robot_width_m)
        max_distance = float(max_distance_m)
        coarse = None if coarse_range_m is None else float(coarse_range_m)
    except (TypeError, ValueError, OverflowError):
        return None
    if (not all(map(math.isfinite, (bearing, outside, inside, depth,
                                    robot_width, max_distance)))
            or not 0.32 <= outside <= 0.90
            or not 0.25 <= inside <= outside-0.045
            or not robot_width+0.04 <= inside
            or not 0.20 <= depth <= 0.45
            or not 0.55 <= max_distance <= 4.0):
        return None
    if coarse is not None and (not math.isfinite(coarse) or coarse < 0.1):
        return None
    rows = []
    for raw in points_base or ():
        xy = _xy(raw)
        if xy is None:
            continue
        x, y = xy
        rng = math.hypot(x, y)
        if not (0.11 <= rng <= max_distance and x > 0.06):
            continue
        a = math.atan2(y, x)
        # Locked physical leg identities provide the coarse bearing gate up close.
        if not front_pair_locked and abs(_wrap(a-bearing)) > 0.72:
            continue
        # A wall behind the entrance must NOT be filtered out by a narrow
        # camera-coarse depth gate; separate wall returns from leg candidates.
        if coarse is not None and abs(rng-coarse) > max(0.60, 0.35*coarse):
            continue
        rows.append((a, x, y))
    min_cluster = 3 if require_inner_edges else max(2, min(3, int(coarse_min_points)))
    if len(rows) < 2*min_cluster:
        return None
    rows.sort()
    clusters = []
    current = []
    for row in rows:
        if current and (row[0]-current[-1][0] > math.radians(3.0)
                        or math.hypot(row[1]-current[-1][1],
                                      row[2]-current[-1][2]) > 0.13):
            if len(current) >= min_cluster:
                clusters.append(current)
            current = []
        current.append(row)
    if len(current) >= min_cluster:
        clusters.append(current)

    sides = []
    for cl in clusters:
        x = median(p[1] for p in cl)
        y = median(p[2] for p in cl)
        if max(math.hypot(p[1]-x,p[2]-y) for p in cl) > 0.18:
            continue
        sides.append((x, y, len(cl), cl))
    obstacle_rows = rows
    if rear_obstacle_points_base is not None:
        obstacle_rows = []
        for raw in rear_obstacle_points_base:
            xy_obstacle = _xy(raw)
            if xy_obstacle is not None:
                ox, oy = xy_obstacle
                obstacle_rows.append((math.atan2(oy, ox), ox, oy))
    matches = []
    for left in sides:
        for right in sides:
            lx, ly, ln, left_pts = left
            rx, ry, rn, right_pts = right
            if ly <= ry:
                continue
            dx, dy = lx-rx, ly-ry
            center_span = math.hypot(dx, dy)
            # Median-to-median span is NEVER the usable empty aperture.
            # Keep a broad gate; outside/inside boundaries below are strict.
            if (center_span < inside-0.045 or center_span > outside+0.035
                    or abs(dx) > 0.25):
                continue
            median_yaw = math.atan2(-dx, dy)
            fitted = (_shared_front_plane(left_pts, right_pts, (outside-inside)*0.5)
                      if refine_front_plane else None)
            yaw = fitted[0] if fitted is not None else median_yaw
            if abs(yaw) > math.radians(30.0):
                continue
            c, s = math.cos(yaw), math.sin(yaw)
            transverse = lambda p: -s*p[1]+c*p[2]
            ll = [transverse(p) for p in left_pts]
            rr = [transverse(p) for p in right_pts]
            l_outer, l_inner = max(ll), min(ll)
            r_outer, r_inner = min(rr), max(rr)
            measured_outer = l_outer-r_outer
            measured_inner = l_inner-r_inner
            leg_thickness = (outside-inside)*0.5
            verified = (
                ln >= 3 and rn >= 3 and
                (not refine_front_plane or fitted is not None) and
                abs(measured_outer-outside) <= max(0.035,0.075*outside)
                and abs(measured_inner-inside) <= max(0.025,0.075*inside)
                and measured_inner >= robot_width+0.040
                and l_outer-l_inner >= leg_thickness*0.45
                and r_inner-r_outer >= leg_thickness*0.45
            )
            if require_inner_edges and not verified:
                continue
            if not verified:
                # SURVEY ONLY: two side clusters can localize a region to
                # look at while still too far to resolve each 5cm-wide leg.
                # Never use this coarse measurement for physical insertion.
                coarse_span = 0.5*(outside+inside) if min_cluster == 2 else outside
                if (abs(center_span-coarse_span)>0.08 or
                        dy<=robot_width+0.025):
                    continue
                face_x,face_y=(lx+rx)*0.5,(ly+ry)*0.5
            else:
                inside_center=(l_inner+r_inner)*0.5
                forward=(fitted[1] if fitted is not None else
                         0.5*(c*(lx+rx)+s*(ly+ry)))
                face_x=c*forward-s*inside_center
                face_y=s*forward+c*inside_center
            center_err=abs(_wrap(math.atan2(face_y,face_x)-bearing))
            if center_err>math.radians(13):
                continue
            # A face/wall flush with the pallet entrance is not an open hole.
            blocked = sum(
                1 for _,x,y in obstacle_rows
                if abs(c*(x-face_x)+s*(y-face_y)) < 0.11
                and abs(-s*(x-face_x)+c*(y-face_y)) < min(0.10,inside*0.28)
            )
            if blocked >= 2:
                continue
            # Front-leg candidates are Pn-only. Rear obstacle returns are
            # used ONLY to measure clearance down the same central Pn lane;
            # they can never become alternative pallet opening candidates.
            obstacle=(_rear_obstacle(obstacle_rows,face_x,face_y,yaw,inside,depth)
                      if verified else None)
            score=(center_err*2.0 + abs(center_span-0.5*(outside+inside))*0.5
                   + abs(dx)*0.2
                   + (0.10*abs(face_x-coarse) if coarse is not None else 0.0)
                   + (0.02 if not verified else 0.0)
                   - 0.001*min(ln+rn,15))
            matches.append((score,face_x,face_y,yaw,center_span,
                            measured_outer if verified else None,
                            measured_inner if verified else None,
                            obstacle,left,right,verified,median_yaw,fitted is not None))
    if not matches:
        return None
    matches.sort(key=lambda row: row[0])
    first = matches[0]
    if len(matches) > 1:
        second = matches[1]
        if (second[0]-first[0] < 0.04 and
                math.hypot(first[1]-second[1],first[2]-second[2]) > 0.16):
            return None
    _,fx,fy,yaw,span,outer,inner,obstacle,left,right,verified,median_yaw,plane_fit = first
    # Reconstruct the two observed transverse inner edges on the measured
    # entrance plane. For coarse geometry these values are NOT observable.
    c, ss = math.cos(yaw), math.sin(yaw)
    if verified:
        lf = min(-ss*p[1]+c*p[2] for p in left[3])
        rf = max(-ss*p[1]+c*p[2] for p in right[3])
        forward = c*fx+ss*fy
        left_inner = (c*forward-ss*lf, ss*forward+c*lf)
        right_inner = (c*forward-ss*rf, ss*forward+c*rf)
        if refine_front_plane and plane_fit:
            # Anchor each physical front leg at its observed transverse
            # midpoint ON the fitted front plane, not at its sampling median.
            lo = max(-ss*p[1]+c*p[2] for p in left[3])
            ro = min(-ss*p[1]+c*p[2] for p in right[3])
            lc, rc = (lo+lf)*0.5, (ro+rf)*0.5
            left_anchor = (c*forward-ss*lc, ss*forward+c*lc)
            right_anchor = (c*forward-ss*rc, ss*forward+c*rc)
        else:
            left_anchor, right_anchor = left[:2], right[:2]
    else:
        left_inner = right_inner = None
        left_anchor, right_anchor = left[:2], right[:2]
    return {
        'left_inner_xy_base':left_inner, 'right_inner_xy_base':right_inner,
        'face_x_m':float(fx),'face_y_lidar_m':float(fy),
        'entry_yaw_base_rad':float(yaw),
        'front_plane_fitted':bool(verified and plane_fit),
        'median_pair_yaw_base_rad':float(median_yaw),
        'side_separation_m':float(span),  # cluster-center span, diagnostic only
        'outer_width_m':float(outer) if verified else None,
        'opening_clear_m':float(inner) if verified else None,
        'opening_verified':bool(verified),  # survey-only means NO insertion permission
        'rear_obstacle_distance_m':obstacle, # None = not observable, NOT free
        'left_x_m':float(left_anchor[0]),'left_y_m':float(left_anchor[1]),
        'right_x_m':float(right_anchor[0]),'right_y_m':float(right_anchor[1]),
        'left_points':int(left[2]),'right_points':int(right[2]),
        'side_x_delta_m':float(abs(left[0]-right[0])),
    }


def wall_limited_center_depth(*, pallet_depth_m, front_edge_x_m,
                              rear_obstacle_distance_m, margin_m=0.02,
                              center_tolerance_m=0.03):
    """Depth of base_link inside opening, or None if wall prevents pickup.

    Intended center is half the 0.30 m pallet depth. For a wall only 0.30 m
    behind the entrance the robot front (+0.15 m) would touch it at nominal
    center (+0.15 m), so reduce center insertion by the explicit wall margin.
    Never return a point too shallow to be treated as the pallet center.
    If wall is unobserved, do not invent it; downstream Nav2 behavior and
    odometry remain responsible for motion completion/collision handling.
    """
    try:
        depth = float(pallet_depth_m)
        front = float(front_edge_x_m)
        margin = float(margin_m)
        tolerance = float(center_tolerance_m)
        wall = (None if rear_obstacle_distance_m is None
                else float(rear_obstacle_distance_m))
    except (TypeError, ValueError, OverflowError):
        return None
    if (not all(math.isfinite(v) for v in (depth,front,margin,tolerance))
            or depth <= 0 or front <= 0 or margin < 0 or tolerance < 0
            or tolerance >= depth*0.5):
        return None
    ideal = depth/2.0
    if wall is None:
        return ideal
    if not math.isfinite(wall) or wall < 0:
        return None
    limited = min(ideal,wall-front-margin)
    return limited if limited >= ideal-tolerance-1e-8 else None
