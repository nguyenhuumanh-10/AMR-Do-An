"""Fail-closed diagnostic geometry and short-window LiDAR assessment.

Original /scan is unchanged. TF is supplied by the caller, so the 180-degree
laser orientation is NEVER applied a second time. No motor commands here.
Finite returns within the configured physical body rectangle are excluded from
external obstacle checks. Blind NaN rays remain UNKNOWN, never free space.
Coverage is evidence of returns in 2D, not proof that the 3D volume is free.
"""
import math
from collections import deque


def inspect_forward_scan(scan, tx, ty, yaw, *, front_edge_m=0.15,
                         rear_edge_m=-0.15, corridor_half_width_m=0.14,
                         frame_half_width_m=0.10, body_half_width_m=0.139,
                         max_base_x_m=2.0,
                         coverage_half_angle_deg=15.0, coverage_bins=5,
                         coverage_min_hits_per_bin=2):
    args=(tx,ty,yaw,front_edge_m,rear_edge_m,corridor_half_width_m,
          frame_half_width_m,body_half_width_m,max_base_x_m,coverage_half_angle_deg)
    if not all(math.isfinite(float(v)) for v in args):
        raise ValueError('nonfinite transform/configuration')
    if not (rear_edge_m < 0 < front_edge_m < max_base_x_m):
        raise ValueError('invalid vehicle longitudinal extents')
    if not (0 < frame_half_width_m <= body_half_width_m
            <= corridor_half_width_m < 2):
        raise ValueError('invalid corridor widths')
    if not (0 < coverage_half_angle_deg <= 60):
        raise ValueError('invalid coverage angular sector')
    if (isinstance(coverage_bins, bool) or isinstance(coverage_min_hits_per_bin, bool)
            or not isinstance(coverage_bins, int)
            or not isinstance(coverage_min_hits_per_bin, int)
            or not (1 <= coverage_bins <= 31)
            or not (1 <= coverage_min_hits_per_bin <= 20)):
        raise ValueError('invalid coverage bin configuration')
    if (not math.isfinite(scan.angle_min) or
            not math.isfinite(scan.angle_increment) or
            scan.angle_increment == 0 or
            not (math.isfinite(scan.range_min) and math.isfinite(scan.range_max)
                 and 0 < scan.range_min < scan.range_max)):
        raise ValueError('invalid scan metadata')

    nearest_external_x = None
    inside_unknown = inside_frame = seen_outside = valid_beams = 0
    body_hits_ignored = 0
    bins = [0] * coverage_bins
    expected = [0] * coverage_bins
    half_rad = math.radians(coverage_half_angle_deg)
    for i, raw in enumerate(scan.ranges):
        a = scan.angle_min + i * scan.angle_increment + yaw
        if not math.isfinite(a):
            raise ValueError('invalid beam angle')
        # Polar angle in base_link: zero points toward robot +X. Determine
        # whether each angular bin is represented even if its return is invalid.
        bearing = math.atan2(math.sin(a), math.cos(a))
        sector = abs(bearing) <= half_rad
        bin_id = None
        if sector:
            bin_id = min(coverage_bins-1, max(0,
                         int((bearing + half_rad) / (2*half_rad) * coverage_bins)))
            expected[bin_id] += 1
        try:
            r = float(raw)
        except (ValueError, TypeError, OverflowError):
            continue
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        valid_beams += 1
        x = float(tx) + r*math.cos(a)
        y = float(ty) + r*math.sin(a)
        if not math.isfinite(x) or not math.isfinite(y):
            continue
        # Robot body itself is NOT an external obstacle, and its reflections
        # must not be counted as evidence of clear forward-sector coverage.
        if rear_edge_m <= x <= front_edge_m and abs(y) <= body_half_width_m:
            body_hits_ignored += 1
            if abs(y) <= frame_half_width_m:
                inside_frame += 1
            continue
        if bin_id is not None:
            bins[bin_id] += 1
        if abs(y) > corridor_half_width_m:
            continue
        if rear_edge_m <= x <= front_edge_m:
            inside_unknown += 1
        elif front_edge_m < x < max_base_x_m:
            seen_outside += 1
            if nearest_external_x is None or x < nearest_external_x:
                nearest_external_x = x

    gap = None if nearest_external_x is None else max(0.0, nearest_external_x-front_edge_m)
    covered = sum(e > 0 and hits >= coverage_min_hits_per_bin
                  for e, hits in zip(expected, bins))
    spatial_valid = valid_beams > 0 and seen_outside > 0 and inside_unknown == 0
    return {
        # Backward-compatible single-frame fields; DO NOT use for motion
        # without the temporal gate and explicit operational review.
        'clearance_m': round(gap, 3) if spatial_valid else None,
        'external_observed_clearance_m': None if gap is None else round(gap, 3),
        'clearance_valid': bool(spatial_valid),
        'near_body_unclassified_count': inside_unknown,
        'body_hits_ignored_count': body_hits_ignored,
        'inside_frame_candidate_count': inside_frame,
        'outside_forward_count': seen_outside,
        'valid_beam_count': valid_beams,
        'coverage_bins_total': coverage_bins,
        'coverage_bins_covered': covered,
        'coverage_ratio': round(covered/coverage_bins, 3),
        'coverage_ok': covered == coverage_bins,
        'coverage_hits_per_bin': bins,
        'coverage_expected_beams_per_bin': expected,
    }


class ForwardScanWindow:
    """Require a continuous, well-covered sequence before any valid clearance.

    The minimum observed across the current window reports nearby obstacles
    immediately. A single far/missing frame cannot authorize clear space.
    The temporal metric is still diagnostic until higher-level safety review.
    """
    def __init__(self, *, required_scans=4, max_gap_s=0.45,
                 max_window_s=0.9, max_spread_m=0.35):
        if (not isinstance(required_scans, int) or isinstance(required_scans, bool)
                or not 2 <= required_scans <= 15):
            raise ValueError('invalid required_scans')
        if not all(math.isfinite(float(v)) and v > 0 for v in
                   (max_gap_s, max_window_s, max_spread_m)):
            raise ValueError('invalid temporal thresholds')
        self.required_scans = required_scans
        self.max_gap_s = max_gap_s
        self.max_window_s = max_window_s
        self.max_spread_m = max_spread_m
        self.history = deque(maxlen=required_scans)

    def reset(self):
        self.history.clear()

    def add(self, measurement, now_s):
        if not math.isfinite(now_s):
            self.reset()
            raise ValueError('invalid monotonic time')
        if self.history and (now_s <= self.history[-1][0] or
                             now_s - self.history[-1][0] > self.max_gap_s):
            self.reset()
        self.history.append((now_s, measurement))
        while self.history and now_s - self.history[0][0] > self.max_window_s:
            self.history.popleft()

        vals = [r['external_observed_clearance_m'] for _, r in self.history
                if r.get('external_observed_clearance_m') is not None]
        min_seen = min(vals) if vals else None
        # A current near obstacle must be reflected immediately, irrespective
        # of earlier clear estimates. Never average away a near hit.
        spread = max(vals)-min(vals) if len(vals)>1 else None
        good = (len(self.history) >= self.required_scans and
                all(r.get('clearance_valid',False) and r.get('coverage_ok',False)
                    for _,r in self.history) and
                len(vals) == len(self.history) and
                spread is not None and spread <= self.max_spread_m)
        return {
            'temporal_valid': bool(good),
            'temporal_clearance_m': round(min_seen,3) if good else None,
            'recent_min_external_m': None if min_seen is None else round(min_seen,3),
            'temporal_spread_m': None if spread is None else round(spread,3),
            'temporal_scans_seen': len(self.history),
            'temporal_scans_required': self.required_scans,
        }
