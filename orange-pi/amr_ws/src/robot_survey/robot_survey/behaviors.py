"""robot_survey behavior implementation (one canonical source).

Mixed into the existing RobotTaskManager node during the structural phase.
No additional node or independent /cmd_vel publisher is created.
"""

from robot_core.geometry import wrap
from robot_core.parsing import safe_json
from robot_pallet.pallet_nav2_pose import lidar_roi_observation_goal
from robot_pallet.pallet_nav2_pose import observation_view_goal
from robot_pallet.pallet_nav2_pose import source_home_bearing
from robot_pallet.pallet_nav2_pose import source_left_to_right_key
from robot_survey.home_final_sweep import heading_matches
from robot_survey.home_final_sweep import home_sweep_plan
from robot_survey.initial_survey import SurveyAccumulator
from robot_survey.initial_survey import estimate_road_axis_relative
from robot_survey.survey_frames import frame_to_map
from robot_survey.survey_frames import home_to_road_xy
from robot_survey.survey_scan_geometry import reproject_scan_to_image_base
from robot_warehouse.slots import choose_slot
from robot_warehouse.virtual_warehouse import map_to_home
from std_msgs.msg import String
import math
import time

class SurveyBehaviorMixin:

    def survey_capture_road_axis(self):
        """Freeze the aisle axis from several fresh LiDAR line estimates at HOME."""
        if getattr(self, 'survey_road_axis_ready', False):
            return True
        if self.home_map is None:
            self.reason = 'WAIT_HOME_FOR_ROAD_AXIS'
            return False
        now = time.monotonic()
        if now - float(getattr(self, 'survey_lidar_received_at', 0.0)) > 0.35:
            self.reason = 'WAIT_FRESH_LIDAR_FOR_ROAD_AXIS'
            return False
        stamp = int(getattr(self, 'survey_lidar_stamp_ns', 0))
        if stamp <= 0:
            self.reason = 'WAIT_LIDAR_STAMP_FOR_ROAD_AXIS'
            return False
        last = int(getattr(self, 'survey_road_last_scan_ns', 0))
        if stamp == last:
            return False
        self.survey_road_last_scan_ns = stamp

        rel = estimate_road_axis_relative(
            getattr(self, 'survey_lidar_points_base', None)
        )
        if rel is None:
            self.reason = 'WAIT_STRUCTURAL_LIDAR_LINE_FOR_ROAD_AXIS'
            return False

        samples = list(getattr(self, 'survey_road_axis_samples', []))
        if samples:
            ref = sorted(samples)[len(samples)//2]
            if abs(wrap(rel-ref)) > math.radians(5.0):
                self.reason = 'ROAD_AXIS_SAMPLE_OUTLIER'
                return False
        samples.append(float(rel))
        samples = samples[-7:]
        self.survey_road_axis_samples = samples
        if len(samples) < 5:
            self.reason = 'ROAD_AXIS_SAMPLES_%d/5' % len(samples)
            return False

        rel_med = sorted(samples)[len(samples)//2]
        map_pose = self.current_map_pose()
        odom_pose = self.current_fresh_docking_odom_pose()
        if map_pose is None or odom_pose is None:
            self.reason = 'WAIT_POSE_FOR_ROAD_AXIS'
            return False

        self.survey_road_yaw_map = wrap(map_pose[2] + rel_med)
        self.survey_road_yaw_odom = wrap(odom_pose[2] + rel_med)
        self.survey_road_axis_ready = True
        self.emit(
            'ROAD_AXIS_LOCKED: lidar_rel=%+.2fdeg map_yaw=%+.2fdeg odom_yaw=%+.2fdeg'
            % (
                math.degrees(rel_med),
                math.degrees(self.survey_road_yaw_map),
                math.degrees(self.survey_road_yaw_odom),
            )
        )
        return True


    def on_survey_detections(self, msg):
        # Store raw YOLO pallet+goods boxes even outside a survey. Lock #2
        # This branch uses fresh YOLO boxes, not marker/docking-pose gates.
        payload = safe_json(msg.data)
        if isinstance(payload, dict) and isinstance(payload.get('detections'), list):
            stamp = payload.get('image_stamp')
            if isinstance(stamp, dict) and 'sec' in stamp and 'nanosec' in stamp:
                self.raw_pallet_detections = payload
                self.raw_pallet_stamp = stamp
                self.raw_pallet_received_at = time.monotonic()
                # Image-time TF is preferred downstream. When it is delayed,
                # this reception-time odom pose permits bounded camera ROI
                # assistance without moving the locked P1 map/odom legs.
                self.raw_pallet_received_odom = (
                    self.current_fresh_docking_odom_pose()
                    if self.state in ('PICK_LIDAR_ACQUIRE',
                                      'PICK_LIDAR_DOCK_INSIDE')
                    else None)
        # One inventory sweep: capture on BOTH legs, HOME -> -45 -> 0.
        # Freeze each source only after the full sweep; do not change its identity.
        if (self.state not in (
                'SPIN_SURVEY_RIGHT', 'AFTER_SURVEY_RIGHT_POSITION',
                'SPIN_SURVEY_LEFT', 'AFTER_SURVEY_LEFT_FULL',
                'SEARCH_LEFT_BOUNDARY_OBSERVE')
                or self.survey_acc is None):
            return
        payload = safe_json(msg.data)
        if not payload:
            return
        stamp = payload.get('image_stamp')
        if not isinstance(stamp, dict) or stamp == self.survey_frame_stamp:
            return
        detections = payload.get('detections')
        if not isinstance(detections, list):
            return
        self.survey_frame_stamp = stamp
        # Use TF at the actual IMAGE stamp for tracking (not TF "now").
        try:
            image_ns = (int(stamp['sec']) * 1000000000 +
                        int(stamp['nanosec']))
        except (KeyError, TypeError, ValueError, OverflowError):
            return
        if image_ns <= 0 or self.home_map is None:
            return
        image_map_pose = self.current_map_pose_at(image_ns)
        if image_map_pose is None:
            stats = getattr(self, 'survey_pairing_stats', None)
            if isinstance(stats, dict):
                stats['image_tf_unavailable'] = stats.get('image_tf_unavailable', 0) + 1
            return
        # Canonical x_home_m/y_home_m MUST use the frozen HOME heading.
        pose_home = map_to_home(self.home_map, image_map_pose)

        # LiDAR-first map survey: camera supplies class/bearing only. Cached
        # LaserScans are timestamped in base_link, and historical TF transforms
        # their metric measurements to the camera instant for association.
        # We never use camera bounding-box width as a range measurement.
        stats = getattr(self, 'survey_pairing_stats', None)
        if isinstance(stats, dict):
            stats['image_frames'] = stats.get('image_frames', 0) + 1
        lidar_points = None
        lidar_pose_home = None
        paired_scan_ns = None
        scans = getattr(self, 'survey_lidar_cache', ())
        if not scans:
            reason = 'scan_cache_empty'
        else:
            nearest = min(scans, key=lambda row: abs(row[0] - image_ns))
            lidar_ns, received_at, points = nearest
            skew_ns = abs(int(lidar_ns) - image_ns)
            age = time.monotonic() - received_at
            # Allow moderate camera/LD14 scheduling jitter while turning;
            # motion is compensated using TF at BOTH original timestamps.
            if skew_ns > 250000000 or not 0.0 <= age <= 0.8 or len(points) < 6:
                reason = 'scan_time_or_points'
            else:
                lidar_map_pose = self.current_map_pose_at(lidar_ns)
                if lidar_map_pose is None:
                    reason = 'scan_tf_unavailable'
                else:
                    drift = math.hypot(image_map_pose[0]-lidar_map_pose[0],
                                       image_map_pose[1]-lidar_map_pose[1])
                    yaw_drift = abs(wrap(image_map_pose[2]-lidar_map_pose[2]))
                    if drift > 0.08 or yaw_drift > math.radians(16.0):
                        reason = 'sensor_motion_too_large'
                    else:
                        lidar_points = reproject_scan_to_image_base(
                            points, lidar_map_pose, image_map_pose)
                        lidar_pose_home = pose_home
                        paired_scan_ns = int(lidar_ns)
                        reason = 'paired'
        if isinstance(stats, dict):
            stats[reason] = stats.get(reason, 0) + 1

        self.survey_acc.update(
            detections,
            image_width=int(payload.get('image_width', 640)),
            pose_home=pose_home,
            lidar_points_base=lidar_points,
            lidar_pose_home=lidar_pose_home,
            road_yaw_home=wrap(self.survey_road_yaw_map - self.home_map[2]),
            lidar_scan_stamp_ns=paired_scan_ns,
        )


    def survey_direct_spin_ready(self):
        now=time.monotonic()
        if not self.params('motion_enabled'): return 'MOTION_DISABLED'
        if not self.bridge_connected or not self.nav_ready: return 'NAV_NOT_READY'
        if self.bridge_error not in ('NONE',''): return 'BRIDGE_ERROR'
        if now-self.status_time>2 or self.bridge_base_age_ms>1500: return 'STATUS_STALE'
        if self.carrying or self.bridge_cargo!='EMPTY': return 'CARGO_INVALID'
        if self.bridge_lift_pos!='BOTTOM_CONFIRMED': return 'LIFT_INVALID'
        if (hasattr(self,'wheel_odom_seen_at') and
                now-self.wheel_odom_seen_at>0.9): return 'WHEEL_ODOM_STALE'
        if self.current_fresh_docking_odom_pose() is None: return 'ODOM_TF_STALE'
        return None


    def search_reset_accumulator(self):
        """Create one source accumulator BEFORE the first survey leg."""
        self.survey_acc = SurveyAccumulator(
            fx=float(self.params('initial_survey_camera_fx_px')),
            cx=float(self.params('initial_survey_camera_cx_px')),
            pallet_width=float(self.virtual_settings['pallet_width_m']),
            pallet_inner_width=float(self.virtual_settings.get(
                'pallet_inner_width_m',
                float(self.virtual_settings['pallet_width_m'])-0.10)),
            required_hits=3)
        self.survey_frame_stamp = None
        self.survey_pairing_stats = {}
        # Each trip must use new camera frames; never reuse the last pallet's
        # YOLO payload when the next survey or Lock2 begins.
        self.raw_pallet_detections = None
        self.raw_pallet_stamp = None
        self.raw_pallet_received_at = 0.0


    def search_heading(self, offset_deg, next_state, label):
        """Camera-survey turn uses actual IEKF yaw and captured HOME heading.

        The return uses the original IEKF heading rather than a fixed relative
        motion; LiDAR+SLAM continue to update during both turns.
        """
        if label in ('SURVEY_RIGHT', 'SURVEY_LEFT'):
            pose = self.current_fresh_docking_odom_pose()
            if pose is None:
                return
            if label == 'SURVEY_RIGHT':
                angle = math.radians(offset_deg)
            else:
                angle = wrap(self.survey_direct_home_yaw - pose[2])
            self.begin_direct_survey_turn(angle, next_state, label)
            return
        if label == 'SURVEY_RETURN':
            self.transition(next_state, 'SURVEY_RETURN_NO_EXTRA_CORRECTION')
            return
        if self.home_map is None:
            self.fail('SEARCH_HOME_UNAVAILABLE')
            return
        pose = self.current_map_pose()
        if pose is None:
            self.reason = 'WAIT_SEARCH_MAP_POSE'
            return
        desired = wrap(float(self.home_map[2]) + math.radians(offset_deg))
        relative = wrap(desired - pose[2])
        if abs(relative) <= math.radians(7.0):
            self.transition(next_state, 'SEARCH_HEADING_ALREADY_REACHED_7DEG')
            return
        self.start_initial_spin(relative, next_state, label)


    def search_valid_candidates(self):
        """LiDAR-metric authorized, not-yet-delivered, storable source targets."""
        if self.survey_acc is None:
            return []
        result = []
        for item in self.survey_acc.inventory():
            projection = item.get('projection')
            if not isinstance(projection, dict) or not projection.get('movement_authorized', False):
                continue
            if item.get('label_conflict', False):
                continue
            if item.get('label') not in ('hang_a', 'hang_b'):
                continue
            if choose_slot(item['label'], self.occupied) is None:
                continue
            try:
                x = float(projection['x_home_m'])
                y = float(projection['y_home_m'])
                # Side-view LiDAR ROIs have metric XY but NO verified
                # pallet face yaw. They can reach a camera viewpoint only.
                if projection.get('method') == 'LIDAR_ROI_VIEW_ONLY':
                    if (not projection.get('view_only') or
                            projection.get('face_geometry_verified') is not False):
                        continue
                else:
                    yaw = float(projection['entry_yaw_home_rad'])
                    if not math.isfinite(yaw):
                        continue
            except (TypeError, ValueError, KeyError, OverflowError):
                continue
            if not all(math.isfinite(v) for v in (x, y)):
                continue
            # Same physical pallet cannot be scheduled twice across HOME sweeps.
            duplicate = False
            for previous in self.survey_items:
                old = previous.get('projection')
                if old is None:
                    continue
                try:
                    # A neighboring pallet may be only ~0.46m away (one
                    # pallet width).  The previous 0.46m dedup radius could
                    # incorrectly remove that NEXT pallet after P1 delivery.
                    if math.hypot(x-float(old['x_home_m']),
                                  y-float(old['y_home_m'])) < 0.25:
                        duplicate = True
                        break
                except (KeyError, ValueError, TypeError):
                    continue
            if duplicate:
                continue
            # The warehouse is never a source zone, even when occupancy RAM
            # is empty after a restart (source identity != stock truth).
            if self.source_is_in_warehouse_zone(x, y):
                continue
            result.append(item)
        # Never use YOLO first-seen/track index as pallet order. Survey travels
        # right -> left, so first seen can be the RIGHTMOST physical source.
        # Rank by HOME-frame azimuth (+Y left by REP-103); x ranges may differ.
        result.sort(key=source_left_to_right_key)
        return result


    def search_full_sweep_block_reason(self):
        """No-source completion cannot hide unverified or unstorable goods.

        Both stored pallets and already delivered sources are excluded in the
        HOME frame using the same checks as search_valid_candidates().
        """
        if self.survey_acc is None:
            return 'SEARCH_NO_SURVEY_DATA'
        for item in self.survey_acc.inventory():
            label = item.get('label')
            if label not in ('hang_a', 'hang_b'):
                continue
            proj = item.get('projection')
            if not isinstance(proj, dict) or item.get('label_conflict') or not proj.get('movement_authorized', False):
                return 'SEARCH_SOURCE_VISIBLE_BUT_GEOMETRY_UNVERIFIED'
            try:
                x, y = float(proj['x_home_m']), float(proj['y_home_m'])
            except (KeyError, ValueError, TypeError, OverflowError):
                return 'SEARCH_SOURCE_POSITION_UNVERIFIED'
            if not math.isfinite(x) or not math.isfinite(y):
                return 'SEARCH_SOURCE_POSITION_UNVERIFIED'
            # Previous delivered source locations, frozen for this session.
            known_source = False
            for previous in self.survey_items:
                old = previous.get('projection')
                if not isinstance(old, dict):
                    continue
                try:
                    if math.hypot(x - float(old['x_home_m']),
                                  y - float(old['y_home_m'])) < 0.25:
                        known_source = True
                        break
                except (KeyError, ValueError, TypeError, OverflowError):
                    continue
            if known_source:
                continue
            # Same reserved-zone rule as search_valid_candidates().
            if self.source_is_in_warehouse_zone(x, y):
                continue
            if choose_slot(label, self.occupied) is None:
                return 'SEARCH_SOURCE_PRESENT_BUT_WAREHOUSE_FULL_FOR_' + label
        return None


    def freeze_source_inventory(self):
        """Commit ALL metric-valid source pallets after the full leftward 90deg sweep.

        An inventory is frozen once per mission. Pallet survey XY is ONLY a
        navigation hint; YOLO lock #2 verifies source identity near the target.
        """
        if self.survey_items:
            self.fail('SOURCE_INVENTORY_ALREADY_FROZEN')
            return
        if self.survey_acc is None or self.survey_acc.frames < 3:
            self.stop_motion()
            self.transition('SURVEY_REVIEW', 'SURVEY_ONCE_INSUFFICIENT_VISION_FRAMES')
            self.request_nav_disable()
            return
        stats = getattr(self, 'survey_pairing_stats', {})
        if isinstance(stats, dict):
            self.emit('SURVEY_LIDAR_MAP_DIAG: ' + ' '.join(
                '%s=%s' % (key, stats.get(key, 0))
                for key in ('image_frames', 'paired', 'scan_cache_empty',
                            'scan_time_or_points', 'scan_tf_unavailable',
                            'sensor_motion_too_large', 'image_tf_unavailable')))
        diagnostics = getattr(self.survey_acc, 'projection_diagnostics', None)
        if callable(diagnostics):
            for detail in diagnostics():
                self.emit('SURVEY_GEOMETRY_DIAG: ' + detail)
        candidates = self.search_valid_candidates()
        candidates.sort(key=source_left_to_right_key)
        all_observed = [p for p in self.survey_acc.inventory()
                        if p.get('label') in ('hang_a', 'hang_b')]
        all_observed.sort(key=source_left_to_right_key)
        for rank, item in enumerate(all_observed, 1):
            proj = item.get('projection') or {}
            self.emit('SURVEY_LEFT_RIGHT_DIAG: observed_rank=%d goods=%s '
                      'bearing_deg=%+.1f HOME_Y=%s authorized=%s method=%s' % (
                          rank, item.get('label'),
                          math.degrees(source_home_bearing(item)),
                          ('%+.3f' % float(proj['y_home_m']))
                          if 'y_home_m' in proj else 'UNVERIFIED',
                          bool(proj.get('movement_authorized', False)),
                          proj.get('method', 'NONE')))
        # A visible pallet LEFT of our first authorized candidate must not be
        # silently discarded; that would make P1 the right-hand pallet.
        if candidates and all_observed:
            first_angle = source_home_bearing(candidates[0])
            if source_home_bearing(all_observed[0]) > first_angle + math.radians(3.0):
                self.stop_motion()
                self.transition('SURVEY_REVIEW',
                                'LEFTMOST_SOURCE_VISIBLE_BUT_GEOMETRY_UNVERIFIED')
                self.request_nav_disable()
                return
        if not candidates:
            blocked = self.search_full_sweep_block_reason()
            if blocked is not None:
                self.stop_motion()
                self.transition('SURVEY_REVIEW', blocked)
                self.request_nav_disable()
                return
            # Empty inventory is valid ONLY after the complete -45..+45 sweep.
            self.mission.freeze(0)
            self.source_search_exhausted = True
            self.emit('SURVEY_ONCE_EMPTY: no authorized source in observed sector')
            self.search_heading(0.0, 'AFTER_SEARCH_FINAL_RETURN', 'SURVEY_RETURN')
            return
        frozen = []
        for item in candidates:
            source = dict(item)
            projection = dict(source['projection'])
            # Freeze the actual TF-projected map coordinates ONCE for Nav2.
            # x_home/y_home were computed from LiDAR + stamped TF, not camera
            # width. HOME is simply a stable frame for left-to-right ranking.
            face_known = bool(projection.get('face_geometry_verified', False))
            source_map = frame_to_map(
                self.home_map, self.home_map[2],
                float(projection['x_home_m']), float(projection['y_home_m']),
                float(projection['entry_yaw_home_rad']) if face_known else 0.0)
            projection['map_x_m'] = source_map[0]
            projection['map_y_m'] = source_map[1]
            # Never claim a pallet face axis from an angled single-cluster ROI.
            if face_known:
                projection['map_entry_yaw_rad'] = source_map[2]
            source['projection'] = projection
            source['source_id'] = len(frozen)
            source['status'] = 'PENDING'
            frozen.append(source)
            self.emit('SURVEY_PALLET_LIDAR_MAP: P%d goods=%s '
                      'map=(%+.3f,%+.3f) yaw=%s method=%s scans=%d' % (
                          int(source['source_id'])+1, source['label'],
                          source_map[0], source_map[1],
                          ('%+.1fdeg' % math.degrees(source_map[2]))
                          if face_known else 'UNVERIFIED',
                          projection['method'], int(projection['samples'])))
        self.survey_items = frozen
        self.mission.freeze(len(frozen))
        self.survey_current = None
        self.search_phase = 'INVENTORY_FROZEN'
        self.emit('SURVEY_ONCE_FROZEN: total=%d frames=%d left_to_right=%s' % (
            len(frozen), self.survey_acc.frames,
            ','.join('P%d:%s@az%+.1f:y%+.3f' % (
                p['source_id'] + 1, p['label'],
                math.degrees(source_home_bearing(p)),
                float(p['projection']['y_home_m'])) for p in frozen)))
        self.select_next_frozen_source()


    def select_next_frozen_source(self):
        """Use saved PENDING sources; NEVER rerun survey after a delivery."""
        if self.mission.complete:
            self.fail('SELECT_SOURCE_AFTER_WAREHOUSE_CAPACITY_REACHED')
            return
        index = self.mission.delivered
        if not 0 <= index < len(self.survey_items):
            self.fail('NO_PENDING_SOURCE_IN_FROZEN_INVENTORY')
            return
        source = self.survey_items[index]
        if source.get('status') != 'PENDING':
            self.fail('FROZEN_SOURCE_NOT_PENDING: index=%d status=%s' % (
                index, source.get('status')))
            return
        if choose_slot(source['label'], self.occupied) is None:
            self.fail('WAREHOUSE_FULL_FOR_NEXT_SOURCE: P%d goods=%s' % (
                index+1, source['label']))
            return
        self.emit('FROZEN_SOURCE_NEXT: P%d/%d goods=%s HOME=(%.3f,%.3f)' % (
            index+1, len(self.survey_items), source['label'],
            float(source['projection']['x_home_m']),
            float(source['projection']['y_home_m'])))
        self.transition('SURVEY_STAGE_NEXT',
                        'NavigateToPose to saved source; no repeated survey')
        self.prepare_next_survey_target()


    def search_verify_home(self):
        """HOME includes position AND original orientation."""
        pose = self.current_map_pose()
        return (pose is not None and self.home_map is not None and
                math.hypot(pose[0]-self.home_map[0],
                           pose[1]-self.home_map[1]) <= 0.10 and
                abs(wrap(pose[2]-self.home_map[2])) <= math.radians(8.0))


    def source_view_axis_hint(self, source):
        """Use own verified normal first; other pallet normals are view hints only."""
        p = source['projection']
        if p.get('face_geometry_verified') and p.get('map_entry_yaw_rad') is not None:
            return float(p['map_entry_yaw_rad'])
        neighbors = []
        for item in self.survey_items:
            if item.get('source_id') == source.get('source_id'):
                continue
            q = item.get('projection') or {}
            yaw = q.get('observed_entry_yaw_map_rad')
            if yaw is None and q.get('face_geometry_verified'):
                yaw = q.get('map_entry_yaw_rad')
            if yaw is not None:
                neighbors.append((math.hypot(float(q['map_x_m'])-float(p['map_x_m']),
                                             float(q['map_y_m'])-float(p['map_y_m'])),
                                  float(yaw)))
        if neighbors:
            return min(neighbors)[1]
        # HOME forward is a provisional source-side orientation, NOT a face
        # measurement. In particular HOME->source LOS is not its normal.
        return float(self.home_map[2])

    def source_view_candidates(self, source, pose):
        from robot_pallet.pallet_nav2_pose import adaptive_observation_goal
        projection = source['projection']
        yaw = self.source_view_axis_hint(source)
        return [adaptive_observation_goal(pose,
            (projection['map_x_m'], projection['map_y_m']), yaw,
            self.params('initial_pick_view_standoff_m'),
            self.params('pick_local_hop_m'))]


    def prepare_next_source_preview(self):
        """Generate the next view set while the current pallet is set down.

        This is an optional preview, not another survey, and not an action.
        If the preview cannot be generated, regular dispatch from the live
        pose is still the sole authoritative path. No motion permission.
        """
        self.next_source_preview = None
        if self.mission.complete:
            return
        index = self.mission.delivered
        if not 0 <= index < len(self.survey_items):
            return
        source = self.survey_items[index]
        if source.get('status') != 'PENDING':
            return
        pose = self.current_map_pose()
        if pose is None:
            return
        try:
            distance = float(self.params('backout_distance_m'))
            predicted = (pose[0]-distance*math.cos(pose[2]),
                         pose[1]-distance*math.sin(pose[2]), pose[2])
            goals = self.source_view_candidates(source, predicted)
        except (TypeError, ValueError, KeyError, OverflowError):
            return
        self.next_source_preview = (index, goals)
        self.emit('NEXT_SOURCE_PREVIEW: P%d views=%d; no Nav2 action until reverse done' % (
            index+1, len(goals)))


    def prepare_next_survey_target(self):
        """Navigate toward LiDAR-measured pallet opening before YOLO Lock2."""
        if self.mission.complete:
            self.fail('SURVEY_PLAN_AFTER_MISSION_COMPLETE')
            return
        index=self.mission.delivered
        if not 0 <= index < len(self.survey_items):
            self.fail('SURVEY_PICK_INDEX_OUT_OF_RANGE')
            return
        delivered=[p for p in self.survey_items if p.get('status')=='DELIVERED']
        if len(delivered) != self.mission.delivered:
            self.fail('SURVEY_SOURCE_PROGRESS_MISMATCH')
            return
        for i,item in enumerate(self.survey_items):
            if i < index and item.get('status') != 'DELIVERED':
                self.fail('SURVEY_SOURCE_ORDER_CORRUPTED')
                return
            if i > index and item.get('status') != 'PENDING':
                self.fail('SURVEY_FUTURE_SOURCE_NOT_PENDING')
                return
        current=self.survey_items[index]
        if current.get('status') not in ('PENDING','ACTIVE'):
            self.fail('SURVEY_CURRENT_SOURCE_NOT_PENDING')
            return
        # Bind the destination to the selected source before Nav2 dispatch.
        # Retry of this preparation (e.g. missing map pose) keeps that slot.
        previous = self.survey_current
        previous_id = previous.get('source_id') if isinstance(previous, dict) else None
        if previous_id != current['source_id'] or self.slot is None:
            selected_slot = choose_slot(current['label'], self.occupied)
            if selected_slot is None:
                self.fail('WAREHOUSE_FULL_FOR_NEXT_SOURCE: P%d goods=%s' % (
                    index+1, current['label']))
                return
            self.slot = selected_slot
            self.emit('PICK_STORAGE_SELECTED: P%d goods=%s slot=%s stage=SURVEY occupied_unchanged=1' % (
                index+1, current['label'], self.slot))
            try:
                drop = self.storage_drop_pose()
                if drop is not None:
                    entry = self.storage_entry_pose(drop)
                    self.emit('PICK_STORAGE_ENTRY_PREVIEW: slot=%s entry=(%.3f,%.3f,%+.1fdeg)' % (
                        self.slot, entry[0], entry[1], math.degrees(entry[2])))
            except (TypeError, ValueError, OverflowError):
                pass  # preview only; live geometry is recomputed for transport
        self.survey_current=dict(current)
        if not self.set_survey_source_status('ACTIVE',('PENDING','ACTIVE')):
            return
        self.survey_pick_goods=self.survey_current['label']
        self.goods=None  # not locked until YOLO confirms ACTIVE source
        self.seen_stamp=None
        self.seen_count=0
        self.seen_pixel=None
        self.pick_view_identity_confirmed = False
        self.pick_lock2_anchor_odom = None
        self.pick_lidar_view_recovery_used = False
        self.search_steps_completed=0
        self.second_lock_backoff_origin = None
        self.second_lock_backoff_distance_m = 0.0
        self.second_lock_backoff_started_at = 0.0
        self.second_lock_backoff_count = 0
        self.second_lock_realign_origin_yaw = None
        self.second_lock_realign_started_at = 0.0
        self.second_lock_realign_done = False
        self.second_lock_realign_nav2_cancel = False
        self.second_lock_realign_count = 0
        self.second_lock_spin_seen_count = 0
        self.second_lock_spin_last_stamp = None
        self.second_lock_spin_seen_pixel = None
        self.second_lock_yolo_diag_at = 0.0
        projection=self.survey_current['projection']
        if not isinstance(projection,dict):
            self.fail('SURVEY_TARGET_WITHOUT_PROJECTION')
            return
        if projection.get('movement_authorized') is not True:
            self.fail(
                'SURVEY_FUSION_NOT_AUTHORIZED: method=%s samples=%s'
                % (str(projection.get('method', 'NONE')),
                   str(projection.get('samples', 0)))
            )
            return
        # Perception stores genuine HOME coordinates; the drive corridor uses ROAD.
        x_home = float(projection['x_home_m'])
        y_home = float(projection['y_home_m'])
        road_x, road_y = home_to_road_xy(
            self.home_map, self.survey_road_yaw_map, x_home, y_home)
        if not (all(math.isfinite(v) for v in
                    (x_home, y_home, road_x, road_y)) and
                -0.35 <= x_home <= 5.0 and -0.35 <= road_x <= 5.0):
            self.fail('SURVEY_PROJECTION_OUT_OF_RANGE')
            return
        current_pose = self.current_map_pose()
        if current_pose is None:
            self.reason = 'WAIT_MAP_POSE_FOR_SOURCE_VIEW'
            return
        preview = getattr(self, 'next_source_preview', None)
        self.next_source_preview = None
        try:
            self.pick_view_goals = self.source_view_candidates(current, current_pose)
            if preview is not None and preview[0] == index:
                self.emit('NEXT_SOURCE_PREVIEW_REFRESHED: P%d; seed recomputed from live pose' % (index+1))
        except (TypeError, ValueError, KeyError, OverflowError) as exc:
            self.fail('SOURCE_VIEW_CONFIGURATION: ' + str(exc))
            return
        self.pick_view_index = -1
        self.pick_view_identity_confirmed = False
        self.retrace_trails['pick'] = []
        self.advance_source_view('NEW_ACTIVE_SOURCE')


    def advance_source_view(self, reason):
        """Dispatch the single observation goal; never tour another view."""
        if self.active_action is not None:
            return
        if self.pick_view_index >= 0 or not self.pick_view_goals:
            self.fail('ACTIVE_SOURCE_VIEW_UNRESOLVED: ' + reason)
            return
        self.pick_view_index = 0
        goal = self.pick_view_goals[0]
        self.pick_lidar_stage_active = False
        self.pick_lidar_predock_face_odom = None
        self.pick_lidar_face_odom = None
        self.pick_lidar_samples = []
        self.emit('SOURCE_VIEW: P%d single frontal goal=(%.3f,%.3f,%+.1fdeg) reason=%s' % (
            int(self.survey_current['source_id'])+1, goal[0], goal[1], math.degrees(goal[2]), reason))
        self.transition('NAV_TO_PICK_STANDOFF', 'Nav2 to ACTIVE source observation')
        self.send_action('nav', self.make_goal(goal), 'WAIT_TARGET')


    def restart_lidar_view_acquisition(self):
        # Identity already confirmed; new viewpoint changes the ray, not ID.
        expected = self.second_lock_expected_source_bearing()
        pose = self.current_fresh_docking_odom_pose()
        if expected is None or pose is None:
            self.transition('WAIT_TARGET', 'Await fresh pose at alternate observation')
            return
        self.pick_lock2_bearing_odom = wrap(pose[2] + expected[0])
        self.pick_lidar_face_odom = None
        self.pick_lidar_rear_depth_m = None
        self.pick_lidar_samples = []
        self.pick_lidar_last_scan_ns = 0
        self.pick_lidar_stage_count = 0
        self.pick_lidar_acquire_started = time.monotonic()
        self.transition('PICK_LIDAR_ACQUIRE', 'Same ACTIVE source; acquire LiDAR from new view')


    def nav2_survey_verify_tick(self):
        """Verify after the robot physically settles, not when action just ends.

        odom yaw is only MPU6050-based if Bridge forwards the ESP32 gyro
        priority yaw; that condition must be validated on the live robot.
        """
        now = time.monotonic()
        if now < self.nav2_verify_at:
            return
        # SURVEY_SPIN_END_TF_RETRY_V2_2:
        # Nav2 has already completed its survey_spin action. If a single
        # tf2 lookup happened to miss that instant, wait for the NEXT fresh
        # odom->base_link TF, without issuing another Spin or accepting yaw
        # without measurement. This path runs ONLY after the initial miss;
        # normal survey spins keep their immediate next-state handoff.
        if self.nav2_verify_kind == 'survey_end_tf':
            if self.survey_spin_goal_yaw_odom is None:
                self.fail('NAV2_SURVEY_SPIN_GOAL_YAW_MISSING')
                return
            pose = self.current_fresh_docking_odom_pose()
            if pose is None:
                if now >= self.nav2_verify_deadline:
                    self.fail('NAV2_SURVEY_SPIN_END_TF_TIMEOUT')
                return
            remaining = wrap(self.survey_spin_goal_yaw_odom - pose[2])
            deg = math.degrees(remaining)
            self.emit('NAV2_SURVEY_SPIN_END: remaining_deg=%+.2f '
                      'omega_rad_s=%+.4f tf_retry=1' % (
                          deg, self.wheel_odom_w
                          if self.wheel_odom_w is not None else 0.0))
            if abs(deg) > 7.0:
                self.fail('NAV2_SPIN_NOT_ACCURATE: %+.2fdeg' % deg)
                return
            next_state = self.nav2_verify_next
            self.nav2_verify_kind = None
            self.survey_spin_trim_attempts = 0
            self.mode_pub.publish(String(data='NAV'))
            self.emit('NAV2_SURVEY_SPIN_ACCEPT: remaining_deg=%+.2f '
                      '(tolerance=7deg, tf retry; no extra Spin)' % deg)
            self.transition(next_state,
                            'Survey Spin verified from next fresh odom TF')
            return
        if (self.wheel_odom_seen_at <= 0.0 or
                now - self.wheel_odom_seen_at > 0.6):
            self.fail('NAV2_POSTSTOP_ODOM_STALE')
            return
        if self.wheel_odom_yaw is None or self.wheel_odom_w is None:
            self.fail('NAV2_POSTSTOP_ODOM_INVALID')
            return
        # Require three DIFFERENT odom updates with small gyro-derived omega
        # and stable yaw, not three repeated 20-Hz Task Manager ticks.
        if self.wheel_odom_seen_at != self.nav2_verify_last_stamp:
            if (abs(self.wheel_odom_w) <= 0.012 and
                    (self.nav2_verify_last_yaw is None or
                     abs(wrap(self.wheel_odom_yaw-
                              self.nav2_verify_last_yaw)) <= math.radians(0.35))):
                self.nav2_verify_stable_samples += 1
            else:
                self.nav2_verify_stable_samples = 0
            self.nav2_verify_last_yaw = self.wheel_odom_yaw
            self.nav2_verify_last_stamp = self.wheel_odom_seen_at
        if self.nav2_verify_stable_samples < 3:
            if now >= self.nav2_verify_deadline:
                self.fail('NAV2_POSTSTOP_NOT_SETTLED: omega=%+.4f' %
                          self.wheel_odom_w)
            return
        pose = self.current_fresh_docking_odom_pose()
        if pose is None:
            self.fail('NAV2_POSTSTOP_TF_STALE')
            return
        # IEKF TF and ESP32 /wheel/odom are independent yaw sources.
        source_delta_deg = math.degrees(wrap(pose[2] - self.wheel_odom_yaw))
        if abs(source_delta_deg) > 2.0:
            if self.nav2_verify_kind == 'spin' and self.nav2_spin_driver == 'survey':
                # Verify survey headings from IEKF TF, using wheel gyro rate only for settling.
                self.emit('NAV2_YAW_SOURCE_DIAG: IEKF_TF=%+.2fdeg ESP32_ODOM=%+.2fdeg '
                          'delta=%+.2fdeg (survey uses IEKF heading)' %
                          (math.degrees(pose[2]), math.degrees(self.wheel_odom_yaw),
                           source_delta_deg))
            else:
                self.fail('NAV2_ODOM_TF_YAW_MISMATCH')
                return
        next_state = self.nav2_verify_next
        if self.nav2_verify_kind == 'spin':
            if self.survey_spin_goal_yaw_odom is None:
                self.fail('NAV2_SPIN_GOAL_MISSING')
                return
            remaining = wrap(self.survey_spin_goal_yaw_odom - pose[2])
            deg = math.degrees(remaining)
            self.emit('NAV2_SPIN_POSTSTOP: remaining_deg=%+.2f omega_rad_s=%+.4f' %
                      (deg, self.wheel_odom_w))
            # Survey spins: ONE continuous turn only.
            # Do not issue a second small SURVEY_TRIM command.
            # +/-7 deg is acceptable for the initial warehouse survey.
            if self.nav2_spin_driver == 'survey':
                if abs(deg) <= 7.0:
                    self.nav2_verify_kind = None
                    self.survey_spin_trim_attempts = 0
                    self.emit(
                        'NAV2_SURVEY_SPIN_ACCEPT: remaining_deg=%+.2f '
                        '(tolerance=7deg, no trim)' % deg
                    )
                    self.transition(
                        next_state,
                        'Survey spin accepted <=7deg; no corrective trim'
                    )
                    return

                self.fail('NAV2_SPIN_NOT_ACCURATE: %+.2fdeg' % deg)
                return

            # Mission turns share a 7-degree acceptance, never a trim Spin.
            if abs(deg) <= 7.0:
                self.nav2_verify_kind = None
                self.survey_spin_trim_attempts = 0
                self.emit('NAV2_MISSION_SPIN_ACCEPT: remaining_deg=%+.2f '
                          '(tolerance=7deg; no trim)' % deg)
                self.transition(next_state, 'IEKF measured angle accepted')
                return
            self.fail('NAV2_SPIN_NOT_ACCURATE: %+.2fdeg' % deg)
            return
        self.fail('NAV2_VERIFY_UNKNOWN_KIND')


    def home_sweep_pose_ok(self, offset_deg):
        """HOME arrival / each Spin success / final centering must match map yaw."""
        pose = self.current_map_pose()
        if pose is None or self.home_map is None:
            return False
        return heading_matches(
            pose[2], self.home_map[2], math.radians(offset_deg),
            self.params('home_final_sweep_yaw_tolerance_deg'))


    def home_sweep_settings(self):
        """Validate visual sweep settings, never authorize physical rotation."""
        angles = home_sweep_plan(self.params('home_final_sweep_angle_deg'))
        dwell = float(self.params('home_final_sweep_observe_s'))
        tolerance = float(self.params('home_final_sweep_yaw_tolerance_deg'))
        if not (math.isfinite(dwell) and 0.8 <= dwell <= 5.0 and
                math.isfinite(tolerance) and 2.0 <= tolerance <= 10.0):
            raise ValueError('HOME sweep observe/tolerance settings invalid')
        return angles, dwell


    def finish_home_sweep(self, now):
        """No mission completion before verified forward orientation and NAV OFF."""
        if not self.home_sweep_pose_ok(0.0):
            self.fail('HOME_SWEEP_CENTER_NOT_VERIFIED')
            return
        self.home_sweep_finished = True
        self.stop_motion()
        self.request_nav_disable()
        self.finish_started_at = now
        self.transition('WAIT_HOME_NAV_OFF',
                        'HOME facing straight; waiting NAV OFF ACK')

