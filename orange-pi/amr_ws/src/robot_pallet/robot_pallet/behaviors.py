"""robot_pallet behavior implementation (one canonical source).

Mixed into the existing RobotTaskManager node during the structural phase.
No additional node or independent /cmd_vel publisher is created.
"""

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp
from nav2_msgs.action import DriveOnHeading
from nav2_msgs.action import Spin
from rclpy.time import Time
from robot_core.geometry import wrap
from robot_core.parsing import finite_pose
from robot_motion_controller.servo import body_goal_to_map
from robot_pallet.geometry import camera_filter_lidar_points
from robot_pallet.geometry import camera_target_pixel_from_odom
from robot_pallet.geometry import lidar_direct_stage_distance
from robot_pallet.geometry import measure_rear_pallet_legs
from robot_pallet.geometry import pallet_lidar_front_gap
from robot_pallet.geometry import pallet_docking_odom_metrics
from robot_pallet.lidar_front_geometry import inspect_forward_scan
from robot_pallet.lidar_opening import detect_pallet_opening
from robot_pallet.lidar_opening import select_frozen_source_front_points
from robot_pallet.lidar_opening import select_locked_pallet_front_points
from robot_pallet.lidar_opening import wall_limited_center_depth
from robot_survey.initial_survey import pallet_observations, _bbox
from robot_survey.search_safety import scan_rotation_clear
from robot_survey.survey_frames import frame_to_map
from robot_survey.survey_scan_geometry import laser_scan_to_base_xy
from std_msgs.msg import String, Float64
from tf2_ros import TransformException
import json
import math
import time
try:
    from opennav_docking_msgs.action import DockRobot
except ImportError:
    DockRobot = None


class PalletBehaviorMixin:

    def second_lock_source_is_active_leftmost(self):
        """Lock #2 identity bookkeeping only; survey XY is not the camera identity."""
        if not isinstance(self.survey_current, dict) or not self.survey_pick_goods:
            return False
        try:
            if self.survey_current.get('status') != 'ACTIVE':
                return False
            if self.survey_current.get('label') != self.survey_pick_goods:
                return False
            remaining = [
                item for item in self.survey_items
                if isinstance(item, dict) and
                item.get('status') in ('PENDING', 'ACTIVE')
            ]
            if not remaining:
                return False
            # Frozen list is already sorted by HOME azimuth from LEFT to RIGHT;
            # do not re-rank by the order YOLO happened to see a pallet.
            return int(remaining[0]['source_id']) == int(self.survey_current['source_id'])
        except (TypeError, ValueError, KeyError, IndexError, OverflowError):
            return False


    def second_lock_expected_source_bearing(self, robot=None):
        """Survey XY guides only the direction to the ACTIVE source; it is not lock identity."""
        if (not self.second_lock_source_is_active_leftmost() or
                self.home_map is None):
            return None
        robot = self.current_map_pose() if robot is None else robot
        projection = self.survey_current.get('projection')
        if robot is None or not isinstance(projection, dict):
            return None
        try:
            xh = float(projection['x_home_m'])
            yh = float(projection['y_home_m'])
            source_map = frame_to_map(self.home_map, self.home_map[2], xh, yh, 0.0)
            dx = float(source_map[0]) - float(robot[0])
            dy = float(source_map[1]) - float(robot[1])
            distance = math.hypot(dx, dy)
            bearing = wrap(math.atan2(dy, dx) - float(robot[2]))
            if not all(math.isfinite(v) for v in (distance, bearing)):
                return None
            return bearing, distance
        except (TypeError, ValueError, KeyError, IndexError, OverflowError):
            return None


    def yolo_loaded_pallet_visible(self):
        payload = self.raw_pallet_detections
        if (not isinstance(payload, dict) or
                time.monotonic()-self.raw_pallet_received_at >
                float(self.params('vision_timeout_s'))):
            return False
        return any(x['confirmed_target'] for x in pallet_observations(
            payload.get('detections', []),
            image_width=int(payload.get('image_width',640))))


    def second_lock_camera_candidate(self, require_complete=False, robot_map=None):
        """YOLO-only lock #2: frozen ACTIVE-leftmost source + goods + bearing.

        This uses YOLO pallet identity only; no metric camera pose is needed.
        Survey X/Y is a navigation/bearing hint, NEVER identity equality.
        """
        if not self.second_lock_source_is_active_leftmost():
            return None
        payload = self.raw_pallet_detections
        if (not isinstance(payload, dict) or
                time.monotonic()-self.raw_pallet_received_at >
                float(self.params('vision_timeout_s'))):
            return None
        robot = self.current_map_pose() if robot_map is None else robot_map
        expected = (self.second_lock_expected_source_bearing() if robot_map is None
                    else self.second_lock_expected_source_bearing(robot))
        if expected is None or robot is None:
            return None
        expected_bearing, expected_distance = expected
        try:
            fx = float(self.params('initial_survey_camera_fx_px'))
            cx = float(self.params('initial_survey_camera_cx_px'))
            image_width = float(payload.get('image_width', 640))
            observed = pallet_observations(
                payload['detections'], image_width=image_width)
        except (TypeError, ValueError, KeyError, OverflowError):
            return None
        candidates = []
        for i, obs in enumerate(observed):
            if obs.get('label') != self.survey_pick_goods:
                continue
            # A clipped pallet with exactly one goods label is permitted for
            # camera steering ONLY. It is NEVER sufficient for 5-frame Lock2.
            if (not obs.get('confirmed_target') and
                    not (obs.get('near_edge') and obs.get('goods_count') == 1)):
                continue
            x1,y1,x2,y2 = obs['bbox']
            u,v = obs['cx'],obs['cy']
            angle = -math.atan2(u-cx,fx)
            error = wrap(angle-expected_bearing)
            if abs(error) > math.radians(24):
                continue
            # Do not choose a delivered warehouse pallet with a better bearing.
            reject = False
            for slot, used in self.occupied.items():
                if not used:
                    continue
                cfg = self.warehouse.get('slots', {}).get(slot, {})
                hp = cfg.get('robot_drop_pose') if isinstance(cfg,dict) else None
                if not finite_pose(hp):
                    continue
                wm = frame_to_map(self.home_map,self.home_map[2],
                                  float(hp['x']),float(hp['y']),float(hp['yaw']))
                bearing = wrap(math.atan2(wm[1]-robot[1],wm[0]-robot[0])-robot[2])
                if (abs(wrap(angle-bearing)) <= math.radians(8) and
                        abs(wrap(angle-bearing))+math.radians(3) < abs(error)):
                    reject=True
                    break
            if not reject:
                candidates.append((abs(error),i,obs,angle))
        if not any(row[2].get('confirmed_target') for row in candidates):
            # A raw GOODS detection has identity information, not pallet geometry.
            # Require unique angular association to ACTIVE instead of requiring
            # the pallet class to be detected in the same image. The LiDAR ROI
            # and verified aperture remain mandatory before any insertion.
            goods_candidates = []
            for det in payload.get('detections', []):
                if det.get('label') != self.survey_pick_goods:
                    continue
                b = _bbox(det)
                if b is None:
                    continue
                u, v = (b[0]+b[2])/2, (b[1]+b[3])/2
                angle = -math.atan2(u-cx, fx)
                err = abs(wrap(angle-expected_bearing))
                if err > math.radians(24):
                    continue
                others = self.other_frozen_pallet_centers_map()
                if any(abs(wrap(angle-wrap(math.atan2(y-robot[1], x-robot[0])-robot[2])))
                       <= err + math.radians(4) for x, y in others):
                    continue
                goods_candidates.append((err, b, u, v, angle))
            if len(goods_candidates) == 1:
                err, b, u, v, angle = goods_candidates[0]
                return {'entry': {'pallet_index': -1, 'goods_label': self.survey_pick_goods},
                        'center_px': (u, v), 'observed_bearing_rad': angle,
                        'source_bearing_error_rad': wrap(angle-expected_bearing),
                        'expected_bearing_rad': expected_bearing,
                        'expected_distance_m': expected_distance,
                        'bbox': b, 'image_width': image_width,
                        'stamp': payload.get('image_stamp'), 'complete': True,
                        'geometry_bbox': False, 'near_edge': False}
        if not candidates:
            return None
        candidates.sort(key=lambda row: row[0])
        if len(candidates)>1 and candidates[1][0]-candidates[0][0]<math.radians(4):
            return None
        _,i,obs,angle=candidates[0]
        x1,y1,x2,y2=obs['bbox']
        complete = bool(obs['confirmed_target'])
        if require_complete and not complete:
            return None
        return {'entry': {'pallet_index': i, 'goods_label':obs['label']},
                'center_px':(obs['cx'],obs['cy']),
                'observed_bearing_rad':float(angle),
                'source_bearing_error_rad':float(wrap(angle-expected_bearing)),
                'expected_bearing_rad':float(expected_bearing),
                'expected_distance_m':float(expected_distance),
                'bbox':(x1,y1,x2,y2), 'image_width':image_width,
                'stamp':payload.get('image_stamp'), 'complete':complete,
                'near_edge': bool(obs.get('near_edge', False))}


    def emit_second_lock_yolo_diag(self, force=False):
        """Diagnose why five YOLO frames cannot be accepted after Nav2 Spin."""
        now = time.monotonic()
        if not force and now - self.second_lock_yolo_diag_at < 1.5:
            return
        self.second_lock_yolo_diag_at = now
        payload = self.raw_pallet_detections
        if not isinstance(payload, dict):
            self.emit('SECOND_LOCK_YOLO_DIAG: NO_RAW_DETECTIONS_MESSAGE'
                      ' topic=/vision/detections')
            return
        age = now - self.raw_pallet_received_at
        raw = payload.get('detections', [])
        if not isinstance(raw, list):
            raw = []
        try:
            obs = pallet_observations(raw, image_width=int(payload.get('image_width', 640)))
            fx = float(self.params('initial_survey_camera_fx_px'))
            cx = float(self.params('initial_survey_camera_cx_px'))
            expected = self.second_lock_expected_source_bearing()
            bearing = expected[0] if expected is not None else None
            visible = []
            for item in obs[:5]:
                angle = -math.atan2(float(item['cx'])-cx, fx)
                err = math.degrees(wrap(angle-bearing)) if bearing is not None else None
                visible.append('%s:%s:angle=%+.1f:source_err=%s' % (
                    item.get('label') or 'NO_GOODS',
                    item.get('vision_reject_reason', 'UNKNOWN'),
                    math.degrees(angle),
                    ('%+.1f' % err) if err is not None else 'UNKNOWN'))
            self.emit('SECOND_LOCK_YOLO_DIAG: age=%.2fs raw=%d pallets=%d '
                      'expected_deg=%s seen=%d/%d turn_count=%d obs=%s' % (
                          age, len(raw), len(obs),
                          ('%+.1f' % math.degrees(bearing)) if bearing is not None else 'UNKNOWN',
                          self.seen_count, int(self.params('pick_identity_confirm_frames')), self.second_lock_realign_count,
                          '|'.join(visible) if visible else 'NONE'))
        except (KeyError, ValueError, TypeError, OverflowError) as exc:
            self.emit('SECOND_LOCK_YOLO_DIAG_ERROR: '+str(exc))


    def second_lock_candidate_too_close(self, candidate):
        """Detect a clipped/oversized same-goods pallet view; no metric camera pose required."""
        if not isinstance(candidate, dict) or candidate.get('complete'):
            return False
        try:
            x1,_,x2,_ = candidate['bbox']
            width = float(candidate['image_width'])
            box_ratio = (float(x2)-float(x1)) / width
            clipped = float(x1) <= 4.0 or float(x2) >= width-4.0
            approx = candidate['entry'].get('approx_distance_m')
            approx_close = (isinstance(approx, (int, float)) and
                            math.isfinite(float(approx)) and float(approx) <= 0.75)
            return bool(box_ratio >= 0.55 or clipped or approx_close)
        except (TypeError, ValueError, KeyError, IndexError, OverflowError):
            return False


    def begin_second_lock_backoff(self, reason='TARGET_TOO_CLOSE'):
        """Recover camera view with Nav2 BackUp; Task Manager does not drive wheels."""
        if int(getattr(self, 'second_lock_backoff_count', 0)) >= 1:
            return False
        if self.active_action is not None:
            return False
        try:
            distance = float(self.params('pick_local_hop_m'))
            speed = min(0.035, float(self.params('backout_speed_mps')))
        except (TypeError, ValueError, OverflowError):
            return False
        if (not math.isfinite(distance) or not math.isfinite(speed) or
                not 0.12 <= distance <= 0.25 or
                not 0.008 <= speed <= 0.035):
            return False

        goal = BackUp.Goal()
        goal.target.x = float(distance)
        goal.target.y = 0.0
        goal.target.z = 0.0
        goal.speed = float(speed)
        if hasattr(goal, 'time_allowance'):
            allowance = int(math.ceil(distance / max(speed, 1e-6) + 5.0))
            goal.time_allowance.sec = max(1, allowance)
            goal.time_allowance.nanosec = 0
        # Controlled student demo: do not invent a rear-LiDAR requirement.
        # Newer Nav2 BackUp messages expose this explicit policy switch.
        if hasattr(goal, 'disable_collision_checks'):
            goal.disable_collision_checks = True

        self.second_lock_backoff_origin = None
        self.second_lock_backoff_distance_m = distance
        self.second_lock_backoff_started_at = time.monotonic()
        self.second_lock_backoff_count = (
            int(getattr(self, 'second_lock_backoff_count', 0)) + 1)
        self.second_lock_realign_done = False
        self.second_lock_realign_nav2_cancel = False

        self.stop_motion()
        self.emit(
            'SECOND_LOCK_BACKOFF_NAV2_BEGIN: P%d step=%d distance=%.2fm '
            'speed=%.3fm/s reason=%s' % (
                int(self.survey_current['source_id']) + 1,
                self.second_lock_backoff_count, distance, speed, reason))
        self.transition(
            'SECOND_LOCK_BACKOFF',
            'Nav2 BackUp short reverse to recover full camera view')
        self.send_action('back', goal, 'WAIT_TARGET')
        return self.state != 'FAULT'


    def recover_second_lock_view(self, candidate, now):
        """Keep Lock2 identity; recover view once, then observe without blind retries."""
        if self.state != 'WAIT_TARGET' or self.active_action is not None:
            return
        # Use the existing source and camera freshness policies. A disconnected
        # camera is not evidence that a reverse move would improve its view.
        fresh = (isinstance(self.raw_pallet_detections, dict) and
                 now-self.raw_pallet_received_at <= float(self.params('vision_timeout_s')))
        if fresh and self.second_lock_source_is_active_leftmost():
            if self.second_lock_candidate_too_close(candidate):
                if self.begin_second_lock_backoff():
                    return
                if self.state != 'WAIT_TARGET':
                    return
            # Preserve the existing directed correction when the target is off-axis.
            # A full valid (but not yet confirmed) view does not require a Spin.
            if not (candidate is not None and candidate.get('complete')):
                if self.begin_second_lock_realign():
                    return
                if self.state != 'WAIT_TARGET':
                    return
            # Missing goods, ambiguous or insufficient frames are also reasons to
            # regain the camera view, even without a clipped same-goods bbox.
            if self.begin_second_lock_backoff(reason='IDENTITY_INSUFFICIENT'):
                return
            if self.state != 'WAIT_TARGET':
                return

        # Existing per-source recovery limits remain unchanged. Do not repeatedly
        # reverse or spin blindly; continue observing the SAME locked source.
        self.search_observe_started = now
        self.reason = 'SECOND_LOCK_OBSERVE_MORE: waiting for ACTIVE identity'
        self.emit('SECOND_LOCK_OBSERVE_MORE: P%d frames=%d/%d backoff=%d fresh_camera=%d' % (
            int(self.survey_current['source_id'])+1, self.seen_count,
            int(self.params('pick_identity_confirm_frames')),
            int(getattr(self, 'second_lock_backoff_count', 0)), int(fresh)))


    def second_lock_backoff_tick(self):
        """Nav2 BackUp owns motion/odometry; only mission health is monitored here."""
        if not self.check_motion_health(docking=False):
            return
        if self.active_action not in (None, 'back'):
            self.fail('SECOND_LOCK_BACKOFF_ACTION_OWNER_MISMATCH')
            return
        # No publish_dock() here. Completion/failure is handled by Nav2 action result.
        return


    def begin_second_lock_realign(self):
        """Aim camera at frozen ACTIVE pallet BEFORE Lock2, using Nav2 Spin.

        Source bearing is the LOS from robot to pallet. LiDAR entrance NORMAL
        is a different angle and MUST be used only AFTER YOLO Lock2. A prior
        bug replaced source bearing with LiDAR normal, under-turning the camera.
        At most one source-directed turn plus one YOLO-visible fine correction.
        """
        if self.active_action is not None:
            return False
        count = int(getattr(self, 'second_lock_realign_count', 0))
        if count >= 2:
            return False

        candidate = self.second_lock_camera_candidate(require_complete=False)
        expected = self.second_lock_expected_source_bearing()
        # Already see the correct ACTIVE source: no point finishing a
        # geometric turn.  WAIT_TARGET will collect the five Lock2 frames.
        if candidate is not None and candidate.get('complete'):
            self.emit('SECOND_LOCK_TARGET_VISIBLE: skip Spin; YOLO source in camera')
            return False
        if candidate is not None:
            error = float(candidate['observed_bearing_rad'])
            source = 'YOLO_BBOX'
        elif count == 0 and expected is not None:
            # One source-directed Nav2 Spin, with early YOLO cancellation.
            # No repeated blind survey when camera cannot find the ACTIVE source.
            error = float(expected[0])
            source = 'ACTIVE_SOURCE_BEARING'
        else:
            return False

        if not math.isfinite(error):
            return False
        if abs(error) <= math.radians(3.0):
            self.emit(
                'SECOND_LOCK_REALIGN_NAV2_SKIP: source=%s error=%+.1fdeg' %
                (source, math.degrees(error)))
            return False

        # Spin toward the actual frozen-source bearing (up to 180deg).
        # Camera detection cancels early: no need to finish this full angle.
        turn = math.atan2(math.sin(error), math.cos(error))
        goal = Spin.Goal()
        goal.target_yaw = float(turn)
        goal.time_allowance.sec = 0
        goal.time_allowance.nanosec = 0

        self.second_lock_realign_origin_yaw = None
        self.second_lock_realign_started_at = time.monotonic()
        self.second_lock_realign_done = True
        self.second_lock_realign_count = count + 1
        self.second_lock_realign_nav2_cancel = False
        self.second_lock_spin_seen_count = 0
        self.second_lock_spin_last_stamp = None
        self.second_lock_spin_seen_pixel = None

        self.stop_motion()
        self.transition(
            'SECOND_LOCK_REALIGN',
            'Nav2 Spin only toward ACTIVE source; camera may cancel early')
        self.emit(
            'SECOND_LOCK_REALIGN_NAV2_BEGIN: P%d source=%s bearing=%+.1fdeg '
            'requested_turn=%+.1fdeg' % (
                int(self.survey_current['source_id']) + 1,
                source, math.degrees(error), math.degrees(turn)))
        self.send_action('spin', goal, 'WAIT_TARGET')
        return self.state != 'FAULT'


    def second_lock_realign_tick(self):
        """Watch camera while Nav2 owns Spin; cancel as soon as view is sufficient."""
        if not self.check_motion_health(docking=False):
            return
        if self.active_action != 'spin':
            return

        candidate = self.second_lock_camera_candidate(require_complete=False)
        if candidate is None:
            self.second_lock_spin_seen_count = 0
            self.second_lock_spin_last_stamp = None
            self.second_lock_spin_seen_pixel = None
            return
        try:
            error = float(candidate['observed_bearing_rad'])
        except (TypeError, ValueError, KeyError, OverflowError):
            return
        if not math.isfinite(error):
            return

        # Stop as soon as TWO distinct, continuous YOLO frames see the
        # correct ACTIVE source fully inside the camera. Do not make the
        # camera wait until the originally requested Spin angle is reached.
        # Final alignment/insertion belongs to LiDAR after Lock2.
        if not candidate.get('complete'):
            self.second_lock_spin_seen_count = 0
            self.second_lock_spin_last_stamp = None
            self.second_lock_spin_seen_pixel = None
            return
        stamp = candidate.get('stamp')
        center = candidate.get('center_px')
        if (not isinstance(stamp, dict) or center is None or
                not all(math.isfinite(float(v)) for v in center)):
            return
        if stamp != self.second_lock_spin_last_stamp:
            stable = (self.second_lock_spin_seen_pixel is not None and
                      math.hypot(center[0]-self.second_lock_spin_seen_pixel[0],
                                 center[1]-self.second_lock_spin_seen_pixel[1]) <=
                      float(self.params('search_track_tolerance_px')))
            self.second_lock_spin_seen_count = (
                self.second_lock_spin_seen_count + 1 if stable else 1)
            self.second_lock_spin_last_stamp = stamp
            self.second_lock_spin_seen_pixel = center
        if (self.second_lock_spin_seen_count >= 2 and
                self.goal_handle is not None and
                not bool(getattr(self, 'second_lock_realign_nav2_cancel', False))):
            self.second_lock_realign_nav2_cancel = True
            self.emit('SECOND_LOCK_TARGET_VISIBLE_EARLY: frames=%d '
                      'bearing=%+.1fdeg; cancel Spin for Lock2' % (
                          self.second_lock_spin_seen_count, math.degrees(error)))
            # Wait for the Spin cancel ACK before starting any new action.
            self.stop_motion()
            self.goal_handle.cancel_goal_async()


    def _survey_item_by_id(self, source_id):
        try:
            sid=int(source_id)
        except (TypeError, ValueError):
            return None
        for item in self.survey_items:
            if int(item.get('source_id', -1)) == sid:
                return item
        return None


    def set_survey_source_status(self, new_status, allowed_from):
        """Update one frozen source pallet; never create/reorder inventory here."""
        if not isinstance(self.survey_current, dict):
            self.fail('SURVEY_SOURCE_STATUS_WITHOUT_CURRENT')
            return False
        item=self._survey_item_by_id(self.survey_current.get('source_id'))
        if item is None:
            self.fail('SURVEY_SOURCE_ID_NOT_FOUND')
            return False
        current=str(item.get('status','PENDING'))
        if current == new_status:
            self.survey_current['status']=new_status
            return True
        if current not in tuple(allowed_from):
            self.fail('SURVEY_SOURCE_BAD_TRANSITION: %s->%s' % (current,new_status))
            return False
        item['status']=new_status
        self.survey_current['status']=new_status
        self.emit('SOURCE_PALLET_STATUS: P%d %s->%s' %
                  (int(item['source_id'])+1,current,new_status))
        return True


    def on_scan(self, msg):
        try:
            stamp_ns = int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)
            if (stamp_ns <= 0 or not (0 <= msg.header.stamp.nanosec < 1000000000)
                    or (self.last_lidar_header_ns is not None
                        and stamp_ns <= self.last_lidar_header_ns)):
                raise ValueError('stale/repeated LiDAR header stamp')
            tf = self.tf_buffer.lookup_transform(
                'base_link',
                msg.header.frame_id,
                Time()
            )

            q = tf.transform.rotation

            yaw = math.atan2(
                2 * (q.w*q.z + q.x*q.y),
                1 - 2 * (q.y*q.y + q.z*q.z)
            )

            tx = tf.transform.translation.x
            ty = tf.transform.translation.y

            # One base_link conversion per LaserScan; no duplicate point lists.
            # Geometry is isolated in survey_scan_geometry.py.
            survey_points = laser_scan_to_base_xy(msg, tx, ty, yaw)

            front = inspect_forward_scan(
                msg, tx, ty, yaw,
                front_edge_m=float(self.params('front_edge_x_m')),
                rear_edge_m=float(self.params('rear_edge_x_m')),
                corridor_half_width_m=float(
                    self.params('front_corridor_half_width_m')),
                frame_half_width_m=float(self.params('frame_half_width_m')),
                body_half_width_m=float(self.params('body_half_width_m')),
            )
            self.rotation_clearance_ok = scan_rotation_clear(
                msg, tx, ty, yaw,
                self.rotation_swept_radius_m()
            )
            temporal = self.front_scan_window.add(front, time.monotonic())
            self.last_lidar_header_ns = stamp_ns
            front.update(temporal)
            front['clearance_valid'] = bool(temporal['temporal_valid'])
            front['clearance_m'] = temporal['temporal_clearance_m']
            self.front_lidar_diagnostic = front
            self.front_clear_verified = bool(
                self.params('front_clearance_operational_enabled')
                and front['clearance_valid']
            )
            self.front_clear = (front['clearance_m']
                                if self.front_clear_verified else None)
            self.scan_tf_ok = True
            self.scan_time = time.monotonic()
            self.survey_lidar_points_base = survey_points
            self.survey_lidar_stamp_ns = stamp_ns
            self.survey_lidar_received_at = self.scan_time
            self.survey_lidar_points_time = self.scan_time
            self.survey_lidar_cache.append(
                (stamp_ns, self.scan_time, tuple(survey_points)))
            # Road axis is sampled only from accepted fresh scans while at HOME.
            if (self.state in ('IDLE', 'WAIT_NAV_SEARCH')
                    and self.home_map is not None
                    and not self.survey_road_axis_ready):
                self.survey_capture_road_axis()

        except (TransformException, ValueError, TypeError, OverflowError):
            self.rotation_clearance_ok = False
            self.front_clear = None
            self.front_clear_verified = False
            self.front_lidar_diagnostic = {}
            self.front_scan_window.reset()
            self.scan_tf_ok = False
            self.scan_time = 0.0


    def other_frozen_pallet_centers_map(self):
        """Map centres of all known NON-TARGET pallet sources/storage slots.

        Spatial ownership is resolved BEFORE LiDAR edge/pair detection.
        Source IDs remain frozen across Lock2 and DockRobot; this function
        never selects a new target or changes the current ACTIVE Pn.
        """
        center_list=[]
        active_id=(self.survey_current.get('source_id') if isinstance(
            self.survey_current,dict) else None)
        for item in self.survey_items:
            if (not isinstance(item,dict) or
                    item.get('source_id') == active_id or item.get('status') == 'DELIVERED'):
                continue
            proj=item.get('projection') or {}
            try:
                x,y=float(proj['map_x_m']),float(proj['map_y_m'])
                if math.isfinite(x) and math.isfinite(y):
                    center_list.append((x,y))
            except (KeyError,TypeError,ValueError,OverflowError):
                pass
        for slot,occupied in self.occupied.items():
            if not occupied:
                continue
            item=self.virtual_slots.get(slot,{})
            try:
                x,y=float(item['map_pose'][0]),float(item['map_pose'][1])
                if math.isfinite(x) and math.isfinite(y):
                    center_list.append((x,y))
            except (KeyError,IndexError,TypeError,ValueError,OverflowError):
                pass
        return center_list


    def pick_camera_image_odom_pose(self, stamp):
        """Image-time odom, falling back to a pose captured on image receipt.

        Never reuse a pose captured for another image; no TF-now extrapolation
        is made in the docking callback. A missing pose merely disables image
        gating for this scan, leaving frozen P1 front legs unchanged.
        """
        try:
            image_ns = int(stamp['sec'])*1000000000+int(stamp['nanosec'])
            stamped = self.dock_trial_odom_at_scan(image_ns)
            if stamped is not None:
                return stamped
            if (stamp == self.raw_pallet_stamp and
                    time.monotonic()-self.raw_pallet_received_at <=
                      float(self.params('vision_timeout_s'))):
                return self.raw_pallet_received_odom
        except (KeyError,TypeError,ValueError,OverflowError):
            return None
        return None


    def pick_camera_anchor_candidate(self):
        """Find YOLO Pn by projection of the TWO fixed front legs, not label alone.

        Two pallets with hang_a are NOT interchangeable. The camera can help
        only if the observed bbox corresponds to the exact front-leg midpoint
        frozen for this source in odom. No red marker / HSV is used.
        """
        if (not self.second_lock_source_is_active_leftmost() or
                self.pick_locked_front_legs_odom is None or
                self.pick_locked_front_leg_source_id !=
                    self.survey_current.get('source_id')):
            return None
        payload = self.raw_pallet_detections
        if (not isinstance(payload,dict) or
                time.monotonic()-self.raw_pallet_received_at >
                    float(self.params('vision_timeout_s'))):
            return None
        stamp = payload.get('image_stamp')
        if not isinstance(stamp,dict):
            return None
        try:
            image_ns = int(stamp['sec'])*1000000000+int(stamp['nanosec'])
            image_pose = self.pick_camera_image_odom_pose(stamp)
            if image_pose is None:
                return None
            fx = float(self.params('initial_survey_camera_fx_px'))
            cx = float(self.params('initial_survey_camera_cx_px'))
            l,r=self.pick_locked_front_legs_odom
            midpoint=((float(l[0])+float(r[0]))*0.5,
                      (float(l[1])+float(r[1]))*0.5)
            u_pred = camera_target_pixel_from_odom(
                midpoint,image_pose,fx=fx,cx=cx)
            if u_pred is None:
                return None
            obs = pallet_observations(payload.get('detections', []),
                                      image_width=int(payload.get('image_width',640)))
            good = [item for item in obs
                    if item.get('label') == self.survey_pick_goods and
                       item.get('confirmed_target')]
            if not good:
                return None
            selected=min(good,key=lambda item:abs(float(item['cx'])-u_pred))
            pixel_error=abs(float(selected['cx'])-u_pred)
            if pixel_error > float(self.params('search_track_tolerance_px')):
                return None
            return {'bbox': selected['bbox'], 'image_pose_odom':image_pose,
                    'image_ns':image_ns, 'observed_u':float(selected['cx']),
                    'expected_u':float(u_pred), 'pixel_error':pixel_error,
                    'bearing_rad':-math.atan2(float(selected['cx'])-cx,fx)}
        except (TypeError,ValueError,KeyError,OverflowError,IndexError):
            return None


    def pick_camera_assisted_lidar_points(self, points, scan_stamp_ns,
                                          scan_odom, *, locked):
        """YOLO+LiDAR on the SAME Pn until close and on-axis.

        Camera determines which rays belong to the frozen Pn. LiDAR alone
        provides the front-leg distance and the DockRobot goal; a YOLO bbox
        never becomes a second odometry/velocity controller. When the camera
        is occluded, the already-frozen leg pair / odom goal remains in use.
        This adds no new tolerance or blocking state.
        """
        if locked:
            candidate=self.pick_camera_anchor_candidate()
            if candidate is None:
                self.pick_camera_last_assist='P1_NOT_VISIBLE_OR_NOT_MATCHED'
                return points
            anchor=self.pick_dock_anchor_odom
            if anchor is not None:
                # Existing standoff and LiDAR angle tolerances: when already
                # close AND aligned, docking is entirely metric/leg-locked.
                dx=anchor[0]-scan_odom[0]
                dy=anchor[1]-scan_odom[1]
                distance=math.hypot(dx,dy)
                yaw_error=abs(wrap(anchor[2]-scan_odom[2]))
                if (distance <= float(self.params('pick_lidar_standoff_m')) and
                        yaw_error <= math.radians(2.5)):
                    self.pick_camera_last_assist='CLOSE_ON_AXIS_LIDAR'
                    return points
            image_pose=candidate['image_pose_odom']
        else:
            candidate=self.second_lock_camera_candidate(require_complete=True)
            if candidate is None or not candidate.get('geometry_bbox', True):
                self.pick_camera_last_assist='LOCK2_CAMERA_NOT_VISIBLE_OR_GOODS_ONLY'
                return points
            stamp=candidate.get('stamp')
            if not isinstance(stamp,dict):
                return points
            try:
                image_ns=int(stamp['sec'])*1000000000+int(stamp['nanosec'])
            except (KeyError,TypeError,ValueError,OverflowError):
                return points
            image_pose=self.pick_camera_image_odom_pose(stamp)
            if image_pose is None:
                self.pick_camera_last_assist='WAIT_CAMERA_TIME_TF'
                return points
        filtered=camera_filter_lidar_points(
            points,scan_odom,image_pose,candidate['bbox'],
            fx=float(self.params('initial_survey_camera_fx_px')),
            cx=float(self.params('initial_survey_camera_cx_px')),
            pixel_margin=float(self.params('search_track_tolerance_px')))
        self.pick_camera_last_assist=(
            'P1_YOLO_LIDAR_ROI:%d/%d' % (len(filtered),len(points)))
        return filtered


    def pick_lidar_stationary_scan_poses(self, stamp_ns, received_at, now):
        """Recover one fresh acquisition scan ONLY during measured rest.

        Historical TF always wins. The stop interval covers the scan and
        latest odom pose, not just a zero command at the acquisition tick.
        Pair map/odom using one robot pose and the latest SLAM map<-odom.
        Never used by the moving OpenNav heartbeat or during a Nav2 action.
        """
        since = getattr(self, 'wheel_odom_stopped_since', None)
        seen = getattr(self, 'wheel_odom_seen_at', 0.0)
        if (self.state != 'PICK_LIDAR_ACQUIRE' or self.active_action is not None or
                since is None or not 0.0 <= now-seen <= .35 or
                not 0.0 <= now-received_at <= .35):
            return None
        try:
            ros_now = self.get_clock().now().nanoseconds
            scan_age = (ros_now-int(stamp_ns))*1e-9
            # Reuse the existing scan freshness window as a conservative
            # stationary interval preceding receipt/header time; don't use
            # delayed pre-stop scans or invent a current scan timestamp.
            if (not -.10 <= scan_age <= .35 or
                    min(received_at, now-max(0.0, scan_age))-since < .35):
                return None
            odom_tf = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
            ts = odom_tf.header.stamp
            odom_age = (ros_now-(int(ts.sec)*1000000000+int(ts.nanosec)))*1e-9
            if (not -.10 <= odom_age <= .65 or
                    now-max(0.0, odom_age) < since):
                return None
            def pose_of(tf):
                p, q = tf.transform.translation, tf.transform.rotation
                return (float(p.x), float(p.y), math.atan2(
                    2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            scan_odom = pose_of(odom_tf)
            map_tf = self.tf_buffer.lookup_transform(
                str(self.params('fixed_map_frame')), 'odom', Time())
            map_odom = pose_of(map_tf)
            map_at_scan = body_goal_to_map(*map_odom, *scan_odom)
            if not all(math.isfinite(v) for v in (*scan_odom, *map_odom, *map_at_scan)):
                return None
            return scan_odom, map_at_scan
        except (TransformException, ValueError, TypeError, OverflowError):
            return None


    def resume_locked_lidar_view(self):
        """Terminate Nav2 ownership before refreshing same-Pn scan consensus."""
        self.pick_lidar_face_odom = None
        self.pick_lidar_samples = []
        self.pick_lidar_last_scan_ns = int(getattr(self, 'survey_lidar_stamp_ns', 0))
        self.pick_lidar_acquire_started = time.monotonic()
        candidate = self.second_lock_camera_candidate(require_complete=False)
        pose = self.current_fresh_docking_odom_pose()
        if pose is not None and candidate is not None:
            yaw = wrap(pose[2]+float(candidate['observed_bearing_rad']))
            distance = float(candidate['expected_distance_m'])
            self.pick_lock2_anchor_odom = (pose[0]+distance*math.cos(yaw), pose[1]+distance*math.sin(yaw))
            self.pick_lock2_bearing_odom = yaw
        elif pose is not None and getattr(self, 'pick_lock2_anchor_odom', None) is not None:
            a = self.pick_lock2_anchor_odom
            self.pick_lock2_bearing_odom = math.atan2(a[1]-pose[1],a[0]-pose[0])
        self.transition('PICK_LIDAR_ACQUIRE', 'Nav2 released; fresh same-Pn LiDAR consensus')

    def recover_locked_lidar_view(self, reason, face_map=None):
        """One non-closing view correction, then reuse bounded Lock2 backoff.

        Coarse returns do not authorize insertion or a forward standoff.
        If recovery is exhausted, observe the same ACTIVE source rather than
        looping blind motion or declaring it completed.
        """
        if self.active_action is not None:
            return
        self.pick_lidar_samples = []
        self.pick_lidar_acquire_started = time.monotonic()
        if not getattr(self, 'pick_lidar_view_recovery_used', False):
            pose = self.current_map_pose()
            if pose is not None:
                try:
                    from robot_pallet.pallet_nav2_pose import adaptive_observation_goal
                    p = self.survey_current['projection']
                    hint = self.source_view_axis_hint(self.survey_current)
                    # The current pair may indicate a better view even when
                    # the survey axis was verified. Never commit a coarse axis.
                    if face_map is not None:
                        xy = face_map[:2]
                        hint = face_map[2]
                    else:
                        xy = (p['map_x_m'],p['map_y_m'])
                    step = float(self.params('pick_local_hop_m'))
                    goal = adaptive_observation_goal(pose,xy,hint,
                        self.params('initial_pick_view_standoff_m'),step,recovery=True)
                    self.pick_lidar_view_recovery_used = True
                    # Use the existing view-adjustment step to avoid tiny Nav2 hops.
                    if math.hypot(goal[0]-pose[0],goal[1]-pose[1]) >= step:
                        self.pick_lidar_stage_count = max(1,self.pick_lidar_stage_count)
                        self.pick_lidar_stage_active = True
                        self.stop_motion()
                        self.emit('PICK_LIDAR_ADAPTIVE_VIEW: P%d goal=(%.3f,%.3f,%+.1fdeg) reason=%s; no forward standoff' % (
                            int(self.survey_current['source_id'])+1,goal[0],goal[1],math.degrees(goal[2]),reason))
                        self.transition('NAV_TO_PICK_STANDOFF','Same Pn; improve viewing geometry')
                        self.send_action('nav', self.make_goal(goal), 'PICK_LIDAR_ACQUIRE')
                        return
                except (TypeError, ValueError, KeyError, OverflowError):
                    pass
        if self.begin_second_lock_backoff(reason='LIDAR_'+reason):
            return
        self.reason = 'PICK_LIDAR_OBSERVE_MORE: '+reason
        self.emit('PICK_LIDAR_OBSERVE_MORE: P%d reason=%s; same ACTIVE source' % (
            int(self.survey_current['source_id'])+1,reason))


    def pick_lidar_acquire_tick(self, observe_only=False):
        """Lock #2 is permanent; YOLO guides P1 ROI and LiDAR measures entry.

        When camera-visible, use the same locked source's rays and map ROI.
        Missing geometry may trigger bounded outside-view recovery, never
        a different source or insertion based only on a coarse pair.
        """
        # During Nav2, observe_only never sends motion or commits a docking anchor.
        # After release, the existing stopped acquisition authorizes docking.
        if not self.check_motion_health(docking=False):
            return
        now = time.monotonic()
        # The timeout measures valid geometry acquisition, not TF delays.
        # Missing transforms/scans never request another navigation waypoint.
        if not self.scan_tf_ok or now-self.scan_time > 0.35:
            self.reason = 'PICK_LIDAR_WAIT_FRESH_SCAN'
            self.pick_lidar_acquire_started = now
            return
        odom = self.current_fresh_docking_odom_pose()
        if odom is None:
            self.reason = 'PICK_LIDAR_WAIT_ODOM'
            self.pick_lidar_acquire_started = now
            return
        # Prefer *any* fresh exact-time scan before the stationary fallback.
        # A newest-scan TF miss must not discard an older synchronized scan.
        stamp, scan_points, scan_odom, map_at_scan = 0, None, None, None
        latest = int(getattr(self, 'survey_lidar_stamp_ns', 0))
        if latest <= self.pick_lidar_last_scan_ns:
            return
        candidates = []
        odom_misses = map_misses = 0
        for cached_stamp, received_at, cached_points in reversed(self.survey_lidar_cache):
            if cached_stamp <= self.pick_lidar_last_scan_ns or now-received_at > .35:
                break
            candidates.append((cached_stamp, received_at, cached_points))
            cached_odom = self.dock_trial_odom_at_scan(cached_stamp)
            if cached_odom is None:
                odom_misses += 1
                continue
            cached_map = self.current_locked_source_map_pose_at(cached_stamp)
            if cached_map is None:
                map_misses += 1
                continue
            stamp, scan_points, scan_odom, map_at_scan = cached_stamp, cached_points, cached_odom, cached_map
            break
        if scan_odom is None and not observe_only:
            for cached_stamp, received_at, cached_points in candidates:
                poses = self.pick_lidar_stationary_scan_poses(cached_stamp, received_at, now)
                if poses is None:
                    continue
                stamp, scan_points = cached_stamp, cached_points
                scan_odom, map_at_scan = poses
                if now-getattr(self, 'pick_lidar_stationary_diag_at', 0.) >= 1.0:
                    self.pick_lidar_stationary_diag_at = now
                    self.emit('PICK_LIDAR_SYNC_STATIONARY: P%d scan=%d '
                              'fresh odom + map->odom; same locked source' % (
                                  int(self.survey_current['source_id'])+1, stamp))
                break
        if scan_odom is None:
            self.reason = 'PICK_LIDAR_WAIT_SCAN_TIME_MAP_ODOM_TF'
            self.pick_lidar_acquire_started = now
            if now-getattr(self, 'pick_lidar_sync_diag_at', 0.) >= 1.0:
                self.pick_lidar_sync_diag_at = now
                since = getattr(self, 'wheel_odom_stopped_since', None)
                self.emit('PICK_LIDAR_SYNC_WAIT: P%d latest=%d odom_miss=%d map_miss=%d '
                          'stop_s=%.2f; no waypoint change' % (
                    int(self.survey_current['source_id'])+1, latest,
                    odom_misses, map_misses, 0.0 if since is None else now-since))
            return
        if observe_only or getattr(self, 'pick_lidar_view_recovery_used', False):
            # While translating, a frozen world bearing is NOT constant. Use
            # the same Pn anchor as a ray origin, updating from the current
            # scan pose; never change inventory ownership.
            anchor = getattr(self, 'pick_lock2_anchor_odom', None)
            if anchor is not None:
                expected = wrap(math.atan2(anchor[1]-scan_odom[1],anchor[0]-scan_odom[0])-scan_odom[2])
            elif self.pick_lock2_bearing_odom is not None:
                expected = wrap(self.pick_lock2_bearing_odom-scan_odom[2])
            else:
                return
        elif self.pick_lidar_face_odom is not None:
            fx, fy = self.pick_lidar_face_odom[:2]
            expected = wrap(math.atan2(fy-scan_odom[1],fx-scan_odom[0])-scan_odom[2])
        elif self.pick_lock2_bearing_odom is not None:
            expected = wrap(self.pick_lock2_bearing_odom-scan_odom[2])
        else:
            self.fail('PICK_LIDAR_NO_FROZEN_BEARING')
            return
        opening_args = dict(
            expected_bearing_rad=expected,
            pallet_width_m=float(self.virtual_settings['pallet_width_m']),
            pallet_inner_width_m=float(self.virtual_settings.get(
                'pallet_inner_width_m',
                float(self.virtual_settings['pallet_width_m'])-0.10)),
            pallet_depth_m=float(self.virtual_settings['pallet_depth_m']),
            robot_width_m=2.0*float(self.params('body_half_width_m')),
            max_distance_m=2.2)
        # Only the selected Pn source's front-row map ROI contributes data.
        # This prevents P2 / already stored pallets / rear legs from being
        # alternate opening candidates in the present pickup mission.
        projection = self.survey_current.get('projection', {}) if isinstance(
            self.survey_current, dict) else {}
        source_map_x = projection.get('map_x_m')
        source_map_y = projection.get('map_y_m')
        if source_map_x is None or source_map_y is None:
            self.reason = 'PICK_LIDAR_FROZEN_SOURCE_MAP_XY_MISSING'
            return
        self.pick_lidar_last_scan_ns = stamp
        ownership = dict(
            robot_pose_map_at_scan=map_at_scan,
            source_map_xy=(source_map_x, source_map_y),
            pallet_width_m=float(self.virtual_settings['pallet_width_m']),
            pallet_inner_width_m=float(self.virtual_settings.get(
                'pallet_inner_width_m', float(self.virtual_settings['pallet_width_m'])-0.10)),
            pallet_depth_m=float(self.virtual_settings['pallet_depth_m']),
            face_yaw_map=(projection.get('map_entry_yaw_rad')
                          if projection.get('face_geometry_verified', False) else None),
            excluded_source_map_xy=self.other_frozen_pallet_centers_map())
        face = None
        # The survey is an ownership/rough-range prior, not the live camera
        # identity. Recenter the fallback slab on the locked sightline.
        source_range = math.hypot(float(source_map_x)-map_at_scan[0],
                                  float(source_map_y)-map_at_scan[1])
        ray_yaw = map_at_scan[2]+expected
        live_ownership = dict(ownership, source_map_xy=(
            map_at_scan[0]+source_range*math.cos(ray_yaw),
            map_at_scan[1]+source_range*math.sin(ray_yaw)), face_yaw_map=None)
        self.pick_camera_last_assist = 'LOCK2_BEARING_LIDAR_REACQUIRE'
        # Verified edges take precedence. Coarse two-cluster geometry can
        # authorize one external staging approach, never physical insertion.
        refine_axis = bool(self.params('nav2_pick_docking_trial_enabled'))
        for require_edges in (True, False):
            best_axis_score = None
            if not require_edges and (observe_only or self.pick_lidar_stage_count != 0):
                break
            for association, reacquire in ((ownership, False), (live_ownership, True)):
                source_points = select_frozen_source_front_points(
                    scan_points, reacquire=reacquire, **association)
                found = detect_pallet_opening(
                    source_points, require_inner_edges=require_edges,
                    rear_obstacle_points_base=scan_points,
                    coarse_min_points=2,
                    refine_front_plane=bool(self.params('nav2_pick_docking_trial_enabled')),
                    **opening_args)
                if found is None:
                    continue
                center = body_goal_to_map(*map_at_scan, found['face_x_m'],
                                          found['face_y_lidar_m'], found['entry_yaw_base_rad'])
                # Reject an adjacent/final-storage pallet even if its opening
                # looks identical. No hard centimetre comparison to survey XY.
                active_distance = math.dist(center[:2], (float(source_map_x), float(source_map_y)))
                if any(math.dist(center[:2], other) <= active_distance
                       for other in ownership['excluded_source_map_xy']):
                    continue
                hx,hy,ha = self.home_map
                dx,dy = center[0]-hx,center[1]-hy
                if self.source_is_in_warehouse_zone(math.cos(ha)*dx+math.sin(ha)*dy,
                                                    -math.sin(ha)*dx+math.cos(ha)*dy):
                    continue
                if refine_axis and require_edges and found.get('front_plane_fitted', False):
                    # The survey slab can clip a real leg on either side.
                    # Compare both EXISTING same-source ROIs rather than
                    # accepting the first feasible pair. Use the most complete
                    # observed widths, not proximity to the survey centre.
                    outside = opening_args['pallet_width_m']
                    inside = opening_args['pallet_inner_width_m']
                    outer_err = abs(float(found['outer_width_m'])-outside)
                    inner_err = abs(float(found['opening_clear_m'])-inside)
                    score = (outer_err+inner_err, outer_err, inner_err)
                    if best_axis_score is None or score < best_axis_score:
                        best_axis_score, face = score, found
                    continue
                face = found
                break
            if face is not None:
                break
        if face is None:
            if observe_only:
                self.pick_lidar_samples = []
                return False
            self.reason = 'PICK_LIDAR_WAIT_INNER_EDGES'
            if not observe_only and now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.emit('PICK_LIDAR_UNRESOLVED: P%d scan=%d owned_points=%d; recover same-source view' % (
                    int(self.survey_current['source_id'])+1, stamp, len(source_points)))
                self.recover_locked_lidar_view('OPENING_UNRESOLVED')
            return
        # Frozen-frame fusion: compare measurements in odom, not moving base_link.
        measurement_odom = scan_odom
        measured = body_goal_to_map(
            *measurement_odom, float(face['face_x_m']),float(face['face_y_lidar_m']),
            float(face['entry_yaw_base_rad']))
        # Keep the associated pose pair with each original scan. Exact-time
        # TF or the measured-stationary fallback above; never a moving pose
        # from a later scan.
        self.pick_lidar_samples.append((measured,face,map_at_scan,measurement_odom,stamp,received_at))
        self.pick_lidar_samples=self.pick_lidar_samples[-5:]
        if observe_only:
            self.pick_lidar_samples=[sample for sample in self.pick_lidar_samples if now-sample[5]<=.9]
        samples=[m for m in self.pick_lidar_samples
                 if bool(m[1].get('opening_verified',False)) == bool(face.get('opening_verified',False))]
        if len(samples) < 3:
            self.reason='PICK_LIDAR_CONSENSUS: %d/3 scans' % len(samples)
            if not observe_only and now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.recover_locked_lidar_view('CONSENSUS_UNRESOLVED')
            return
        xmid=sorted(m[0][0] for m in samples)[len(samples)//2]
        ymid=sorted(m[0][1] for m in samples)[len(samples)//2]
        good=[m for m in samples if
              math.hypot(m[0][0]-xmid,m[0][1]-ymid)<=0.055 and
              abs(wrap(m[0][2]-samples[-1][0][2]))<=math.radians(6)]
        if len(good)<3:
            self.reason='PICK_LIDAR_CONSENSUS_OUTLIER'
            if not observe_only and now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.recover_locked_lidar_view('CONSENSUS_UNRESOLVED')
            return
        # A rear wall seen in only one scan is not grounds to treat the
        # aperture as free. Wait for a repeat. No camera relock/backoff here.
        wall_samples=[float(f['rear_obstacle_distance_m']) for _,f,_,_,_,_ in good
                      if f.get('rear_obstacle_distance_m') is not None]
        if wall_samples and len(wall_samples) < 2:
            self.reason='PICK_LIDAR_REAR_DEPTH_INCONSISTENT'
            if not observe_only and now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.recover_locked_lidar_view('REAR_DEPTH_UNRESOLVED')
            return
        if (len(wall_samples)>=2 and
                max(wall_samples)-min(wall_samples)>0.055):
            self.reason='PICK_LIDAR_REAR_DEPTH_SPREAD_TOO_LARGE'
            if not observe_only and now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.recover_locked_lidar_view('REAR_DEPTH_UNRESOLVED')
            return
        wall_depth=(sorted(wall_samples)[len(wall_samples)//2]
                    if wall_samples else None)
        selected=good[-1]
        measured,face,selected_map_pose,selected_odom_pose,selected_stamp,selected_at=selected
        if observe_only:
            # No lock anchors, no DockRobot, no stage action while Nav2 owns motion.
            from robot_pallet.pallet_nav2_pose import clear_observed_approach
            return bool(face.get('opening_verified', False)) and clear_observed_approach(
                scan_points, float(face['face_x_m']), float(face['face_y_lidar_m']),
                float(self.params('body_half_width_m')),float(self.params('front_edge_x_m')),
                float(self.params('rear_edge_x_m')))
        # For the enabled OpenNav workflow coarse returns are only VIEW hints.
        # Never drive closer just to achieve an arbitrary 0.60m offset.
        if bool(self.params('nav2_pick_docking_trial_enabled')) and not face.get('opening_verified', False):
            face_map = body_goal_to_map(*selected_map_pose, float(face['face_x_m']),
                float(face['face_y_lidar_m']), float(face['entry_yaw_base_rad']))
            self.reason = 'PICK_LIDAR_COARSE_VIEW_ONLY: wait verified inner edges'
            if now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.recover_locked_lidar_view('COARSE_VIEW_ONLY', face_map)
            return
        if bool(self.params('nav2_pick_docking_trial_enabled')) and face.get('opening_verified', False):
            # Fuse the distinct, already accepted common-FRONT measurements
            # in odom. Keep the latest real observation stamp; do not fuse
            # coordinates in a moving base frame or re-use the survey yaw.
            from statistics import median
            reference_yaw = measured[2]
            fused_yaw = wrap(reference_yaw+median(wrap(m[0][2]-reference_yaw) for m in good))
            # Estimate BOTH inner boundaries in the same odom transverse
            # coordinate. Never centre the axis on a cluster centroid or
            # on the survey XY. The reported width is the observed gap.
            c, sn = math.cos(fused_yaw), math.sin(fused_yaw)
            edges = {'left': [], 'right': []}
            forwards = []
            for _, sample_face, _, sample_odom, _, _ in good:
                for side in edges:
                    bx, by = sample_face[side+'_inner_xy_base']
                    ex, ey = body_goal_to_map(*sample_odom, bx, by, 0.0)[:2]
                    edges[side].append(-sn*ex+c*ey)
                    forwards.append(c*ex+sn*ey)
            left_edge, right_edge = median(edges['left']), median(edges['right'])
            transverse = (left_edge+right_edge)*0.5
            forward = median(forwards)
            measured = (c*forward-sn*transverse, sn*forward+c*transverse, fused_yaw)
            fused_width = left_edge-right_edge
            # Use the fused face for the docking anchor.
            # Latest observation provides physical width and original leg points.
            ox,oy,oh = selected_odom_pose
            dx,dy = measured[0]-ox,measured[1]-oy
            co,so = math.cos(oh),math.sin(oh)
            face = dict(face, face_x_m=co*dx+so*dy,
                        face_y_lidar_m=-so*dx+co*dy,
                        entry_yaw_base_rad=wrap(measured[2]-oh),
                        opening_clear_m=fused_width)
            self.emit('PICK_DOCK_AXIS_REMEASURED: P%d scans=%d axis_odom=(%.3f,%.3f,%+.2fdeg) '
                      'latest_median_pair=%+.2fdeg latest_plane=%+.2fdeg inner_width=%.3fm survey_axis_not_used=1' % (
                          int(self.survey_current['source_id'])+1, len(good),
                          *measured[:2], math.degrees(measured[2]),
                          math.degrees(selected[1]['median_pair_yaw_base_rad']),
                          math.degrees(selected[1]['entry_yaw_base_rad']), fused_width))
        self.pick_lidar_face_odom=measured
        self.pick_lidar_rear_depth_m=wall_depth
        verified=bool(face.get('opening_verified',False))
        if verified:
            # Lock the TWO actual FRONT-leg centres in the session map once
            # the existing 3-scan face consensus has accepted this Pn. Use
            # verified samples only (coarse legs never authorize entry).
            # Median coordinates use the existing consensus scans, so a
            # passing occlusion/noisy return cannot move either leg anchor.
            verified_front=[]
            for _, sample_face, sample_map, sample_odom, _, _ in good:
                if not bool(sample_face.get('opening_verified',False)):
                    continue
                leg_map=[]
                leg_odom=[]
                for side in ('left','right'):
                    px=float(sample_face[side+'_x_m'])
                    py=float(sample_face[side+'_y_m'])
                    leg_map.append(body_goal_to_map(*sample_map,px,py,0.0)[:2])
                    leg_odom.append(body_goal_to_map(*sample_odom,px,py,0.0)[:2])
                verified_front.append((leg_map,leg_odom))
            def median_front_pair(index):
                pairs=[item[index] for item in verified_front]
                return tuple(tuple(sorted(pair[side][axis] for pair in pairs)[len(pairs)//2]
                                   for axis in (0,1)) for side in (0,1))
            self.pick_locked_front_legs_map=median_front_pair(0)
            self.pick_locked_front_legs_odom=median_front_pair(1)
            self.pick_locked_front_leg_source_id=self.survey_current['source_id']
            # Retain the map-coordinates in this frozen inventory item for the
            # current mission. We do NOT modify the SLAM occupancy grid or
            # persist map coordinates across fresh-map robot boots.
            projection['front_leg_pair_map_xy']=[list(p) for p in self.pick_locked_front_legs_map]
            projection['observed_entry_yaw_map_rad'] = wrap(selected_map_pose[2]+float(face['entry_yaw_base_rad']))
            self.emit('PICK_FRONT_LEGS_MAP_LOCKED: P%d '
                      'left=(%.3f,%.3f) right=(%.3f,%.3f) frame=map' % (
                          int(self.pick_locked_front_leg_source_id)+1,
                          *self.pick_locked_front_legs_map[0],
                          *self.pick_locked_front_legs_map[1]))
            self.emit('PICK_LIDAR_OPENING_CONFIRMED: face=%.3f,%.3f yaw=%+.1fdeg '
                      'outer=%.3f inner_clear=%.3f side_centers=%.3f '
                      'rear_obstacle=%s scans=%d' % (
                      float(face['face_x_m']), float(face['face_y_lidar_m']),
                      math.degrees(float(face['entry_yaw_base_rad'])),
                      float(face['outer_width_m']), float(face['opening_clear_m']),
                      float(face['side_separation_m']),
                      ('%.3fm' % wall_depth) if wall_depth is not None else 'UNOBSERVED',
                      len(good)))
        else:
            self.emit('PICK_LIDAR_COARSE_FACE: only Nav2 outside staging '
                      'allowed; side_centers=%.3f inner=UNVERIFIED' % (
                          float(face['side_separation_m'])))
        self.pick_lidar_samples=[]
        face_x=float(face['face_x_m'])
        face_y=float(face['face_y_lidar_m'])
        face_yaw=float(face['entry_yaw_base_rad'])
        # Dimensions / acceptance limits are the SAME as existing insert.
        robot_width=2.0*float(self.params('body_half_width_m'))
        lateral_tol=(min(0.020,0.25*max(0.0,float(face['opening_clear_m'])-robot_width))
                     if verified else 0.020)
        yaw_tol=math.radians(2.5)
        if bool(self.params('nav2_pick_docking_trial_enabled')) and verified:
            self.pick_dock_corridor_odom = {
                'source_id': self.survey_current['source_id'],
                'face_odom': tuple(float(v) for v in measured),
                'inner_width_m': float(face['opening_clear_m']),
                'measured_at': selected_at,
            }
            # A verified same-Pn opening goes directly to OpenNav. Coarse
            # geometry below may still use one Nav2 observation approach.
            self.pick_dock_front_face_odom = measured
            self.pick_dock_front_scan_ns = int(selected_stamp)
            self.pick_dock_front_observed_at = selected_at
            self.emit('PICK_LIDAR_DIRECT_OPENNAV: P%d verified inner edges; no extra pre-dock Nav2' % (
                int(self.survey_current['source_id'])+1))
            self.dock_trial_start(measured)
            return
        stand=float(self.params('pick_lidar_standoff_m'))
        if not 0.42<=stand<=0.75:
            self.fail('PICK_LIDAR_STANDOFF_INVALID')
            return
        # A 0.36m hole with a 0.278m robot only leaves 0.041m each
        # side when perfectly centered. The old 0.045m lateral tolerance
        # exceeded that physical gap; require tighter alignment before insert.
        # Coarse face is a valid VIEW target only. Close to it or after
        # the one coarse Nav2 stage, do not spin/insert without inner edges.
        if not verified and face_x<=stand+0.11 and abs(face_y)<=lateral_tol:
            self.reason='PICK_LIDAR_WAIT_INNER_EDGES_AT_STANDOFF'
            if now-self.pick_lidar_acquire_started > float(self.params('pick_lidar_acquire_timeout_s')):
                self.fail('PICK_LIDAR_INNER_EDGES_UNRESOLVED_AT_STANDOFF')
            return
        # When the verified entrance is ALREADY centered and straight, use
        # Nav2 DriveOnHeading for the outside approach.  NavigateToPose would
        # otherwise plan/replan around the pallet although the target is
        # straight ahead in the currently observed free corridor.
        # This branch is never used with coarse geometry, lateral offset, or
        # significant yaw.  The robot STOPS OUTSIDE at the 0.55m standoff and
        # all inner-edge checks are repeated there before entering the pallet.
        straight_distance = lidar_direct_stage_distance(
            face_x, face_y, face_yaw, stand, verified,
            lateral_tol, self.pick_lidar_stage_count)
        if straight_distance is not None:
            odom_target = body_goal_to_map(*odom, straight_distance, 0.0, 0.0)
            speed = float(self.params('nav_speed_pick_approach_mps'))
            if not (math.isfinite(speed) and 0.025 <= speed <= 0.16):
                self.fail('PICK_DIRECT_STAGE_INVALID_SPEED')
                return
            goal = DriveOnHeading.Goal()
            goal.target.x = straight_distance
            goal.target.y = 0.0
            goal.target.z = 0.0
            goal.speed = speed
            goal.time_allowance.sec = int(math.ceil(straight_distance / speed + 12.0))
            goal.time_allowance.nanosec = 0
            # No disabling of collision checks: the Nav2 behavior server
            # must still accept the corridor as traversable.
            self.pick_lidar_stage_count += 1
            self.pick_lidar_stage_active = True
            self.pick_lidar_direct_stage_target_odom = odom_target
            self.emit('PICK_LIDAR_DIRECT_STAGE_BEGIN: forward=%.3fm '
                      'lateral=%.3fm yaw=%+.2fdeg speed=%.3fm/s '
                      'gap=%.2fm nav2=DriveOnHeading' % (
                          straight_distance, face_y, math.degrees(face_yaw),
                          speed, stand))
            self.transition('PICK_LIDAR_DIRECT_STAGE',
                            'LiDAR axis centered; DriveOnHeading outside only')
            self.send_action('drive', goal, 'PICK_LIDAR_ACQUIRE')
            return
        # Off-axis or coarse measurements still require NavigateToPose.
        if face_x>stand+0.11 or abs(face_y)>lateral_tol:
            if self.pick_lidar_stage_count>=2:
                self.fail('PICK_LIDAR_STAGE_NOT_ALIGNED_AFTER_TWO_GOALS')
                return
            if face_x<=stand-0.02:
                self.fail('PICK_LIDAR_TOO_CLOSE_FOR_LATERAL_CORRECTION')
                return
            map_pose=selected_map_pose
            bx=face_x-stand*math.cos(face_yaw)
            by=face_y-stand*math.sin(face_yaw)
            goal=body_goal_to_map(*map_pose,bx,by,face_yaw)
            self.pick_lidar_stage_count+=1
            self.pick_lidar_stage_active=True
            self.emit('PICK_LIDAR_NAV2_STAGE: goal=(%.3f,%.3f) yaw=%.1fdeg gap=%.2f' %
                      (goal[0],goal[1],math.degrees(goal[2]),stand))
            self.transition('NAV_TO_PICK_STANDOFF',
                            'Coarse LiDAR legs only; Nav2 outside until inner edges verified')
            self.send_action('nav',self.make_goal(goal),'PICK_LIDAR_ACQUIRE')
            return
        if not verified:
            self.reason='PICK_LIDAR_WAIT_INNER_EDGES_BEFORE_INSERT'
            return
        # Legacy non-DockRobot insertion path (only when explicitly disabled).
        # DockRobot mode exits above as soon as the LiDAR opening is verified;
        # coarse mode can never pass the verified gate below.
        # Nav2 Spin aligns normal to entrance, no camera recheck.
        if abs(face_yaw)>yaw_tol:
            if self.pick_lidar_align_count >= 2:
                self.fail('PICK_LIDAR_ALIGN_NOT_CONVERGING')
                return
            self.pick_lidar_align_count += 1
            goal=Spin.Goal()
            goal.target_yaw=float(max(-math.radians(18),
                                      min(math.radians(18),face_yaw)))
            goal.time_allowance.sec=0
            self.pick_lidar_acquire_started=now
            self.transition('PICK_LIDAR_ALIGN',
                            'Nav2 Spin toward LiDAR entrance normal, no camera')
            self.send_action('spin',goal,'PICK_LIDAR_ACQUIRE')
            return
        if abs(face_y)>lateral_tol or abs(face_yaw)>yaw_tol:
            self.fail('PICK_LIDAR_INSERT_NOT_ON_AXIS')
            return
        depth=float(self.virtual_settings['pallet_depth_m'])
        if not 0.28<=depth<=0.35:
            self.fail('PICK_LIDAR_PALLET_DEPTH_NOT_30CM')
            return
        # Base link is at the lifting platform center (existing project
        # geometry). A wall behind the open slot limits *depth*, not width.
        # A wall at +0.30m behind the entry allows +0.13m for the center
        # with +0.15m front overhang and 0.02m reserve (not +0.15m).
        wall_depth=getattr(self,'pick_lidar_rear_depth_m',None)
        center_depth=wall_limited_center_depth(
            pallet_depth_m=depth,
            front_edge_x_m=float(self.params('front_edge_x_m')),
            rear_obstacle_distance_m=wall_depth,
            margin_m=float(self.params('pick_lidar_wall_margin_m')),
            center_tolerance_m=0.03)
        if center_depth is None:
            self.fail('PICK_INSERT_DEPTH_BLOCKED: rear wall insufficient for lift center')
            return
        center_depth = self.pick_rear_gap_center_depth(depth, center_depth)
        if center_depth is None:
            self.fail('PICK_INSERT_DEPTH_BLOCKED: measured rear wall prevents requested lidar gap; no lift')
            return
        if wall_depth is not None and center_depth < 0.5*depth - 1e-4:
            self.emit('PICK_LIDAR_WALL_LIMIT: wall_from_face=%.3fm '
                      'center_inset=%.3fm front_edge=%.3fm margin=%.3fm' % (
                          wall_depth, center_depth,
                          float(self.params('front_edge_x_m')),
                          float(self.params('pick_lidar_wall_margin_m'))))
        distance=face_x+center_depth*math.cos(face_yaw)
        if not 0.15<=distance<=1.00:
            self.fail('PICK_LIDAR_INSERT_DISTANCE_INVALID')
            return
        speed=float(self.params('pick_lidar_insert_speed_mps'))
        if not 0.025<=speed<=0.08:
            self.fail('PICK_LIDAR_INSERT_SPEED_INVALID')
            return
        goal=DriveOnHeading.Goal()
        goal.target.x=float(distance)
        goal.target.y=0.0
        goal.target.z=0.0
        goal.speed=float(speed)
        goal.time_allowance.sec=int(math.ceil(distance/speed+12.0))
        self.pick_lidar_insert_distance_m=distance
        self.pick_lidar_insert_center_depth_m=center_depth
        self.pick_lidar_insert_started_odom=odom
        self.pick_lidar_insert_target_odom=body_goal_to_map(*odom,distance,0.0,0.0)
        self.emit('PICK_NAV2_INSERT_BEGIN: forward=%.3fm pallet_depth=%.3fm '
                  'center_inset=%.3fm rear_obstacle=%s speed=%.3fm/s '
                  'LiDAR_FROZEN no_camera' % (
                      distance,depth,center_depth,
                      ('%.3fm' % wall_depth) if wall_depth is not None else 'UNOBSERVED',
                      speed))
        self.transition('PICK_NAV2_INSERT',
                        'Nav2 DriveOnHeading; odom verifies 30cm pallet center')
        self.send_action('drive',goal,'WAIT_LIFT_UP_ARM')


    def current_fresh_docking_odom_pose(self):
        """Require genuinely recent odom TF, not a stale cached last transform.

        This controls the marker-occluded segment; SLAM map corrections must
        not move the stored pallet-center goal.
        """
        try:
            tf = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
            stamp = tf.header.stamp
            stamp_s = float(stamp.sec) + 1e-9 * float(stamp.nanosec)
            ros_now = self.get_clock().now().nanoseconds * 1e-9
            age = ros_now - stamp_s
            if not math.isfinite(age) or age < -0.10 or age > 0.65:
                return None
            q = tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                             1 - 2*(q.y*q.y + q.z*q.z))
            p = (float(tf.transform.translation.x),
                 float(tf.transform.translation.y), yaw)
            return p if all(math.isfinite(v) for v in p) else None
        except (TransformException, ValueError, TypeError, OverflowError):
            return None


    def dock_trial_pose_msg(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(pose[0])
        msg.pose.position.y = float(pose[1])
        msg.pose.orientation.z = math.sin(float(pose[2]) / 2.0)
        msg.pose.orientation.w = math.cos(float(pose[2]) / 2.0)
        return msg


    def pick_rear_gap_center_depth(self, depth_m, wall_limited_inset_m):
        """Center inset corresponding to LiDAR axial gap at rear pallet posts.

        Pallet front/rear plane separation = 0.30m. Requested LiDAR axial
        gap is 0.000m: with LiDAR at base_link +0.105m, the base_link must
        enter 0.195m. The robot front extends 0.045m past the rear-post
        plane; this is only an axis setpoint, NOT a direct zero-range scan.
        A measured rear obstruction must leave room for the requested depth.
        Return None if it does not: a shallower position is not REAR success.
        """
        depth = float(depth_m)
        lidar_forward = float(self.params('pick_lidar_forward_from_base_m'))
        target_gap = float(self.params('pick_rear_post_target_lidar_gap_m'))
        nominal = depth - lidar_forward - target_gap
        # The legacy wall helper is capped at half pallet depth. That cap
        # must not shorten a 0 mm REAR setpoint merely because a distant
        # wall is observable. Check the actual available length instead.
        wall = self.pick_lidar_rear_depth_m
        if wall is not None:
            available = (float(wall) - float(self.params('front_edge_x_m')) -
                         float(self.params('pick_lidar_wall_margin_m')))
            if available < nominal - 1e-8:
                return None
        return nominal


    def dock_rear_gap_at_pose(self, robot_odom):
        """Current LiDAR distance to rear plane projected on Pn entry axis.

        Use detected Pn rear posts in frozen odom if available; otherwise
        geometrically extend the locked Pn face by the 0.30m pallet depth.
        This is a signed axis projection, not a slanted LaserScan range.
        """
        if robot_odom is None or self.pick_dock_anchor_odom is None:
            return None
        rx,ry,ryaw = (float(v) for v in robot_odom)
        fx,fy,pallet_yaw = (float(v) for v in self.pick_dock_anchor_odom)
        c,s = math.cos(pallet_yaw),math.sin(pallet_yaw)
        depth = float(self.virtual_settings['pallet_depth_m'])
        rear = self.pick_dock_rear_mid_odom
        if rear is not None and self.pick_dock_rear_yaw_odom is not None:
            pallet_yaw = self.pick_dock_rear_yaw_odom
            c,s = math.cos(pallet_yaw),math.sin(pallet_yaw)
        source = 'REAR_LEGS_LIDAR_ODOM' if rear is not None else 'FRONT_LOCKED_DEPTH_ODOM'
        if rear is None:
            rear = (fx + depth*c, fy + depth*s)
            if self.pick_dock_goal_odom is not None:
                gx, gy = float(self.pick_dock_goal_odom[0]), float(self.pick_dock_goal_odom[1])
                inset = float(self.pick_lidar_insert_center_depth_m)
                rear = (gx + (depth-inset)*c, gy + (depth-inset)*s)
        lidar_forward = float(self.params('pick_lidar_forward_from_base_m'))
        lidar_x = rx + lidar_forward * math.cos(ryaw)
        lidar_y = ry + lidar_forward * math.sin(ryaw)
        remaining = c*(rear[0]-lidar_x) + s*(rear[1]-lidar_y)
        front_edge = float(self.params('front_edge_x_m'))
        front_x = rx + front_edge * math.cos(ryaw)
        front_y = ry + front_edge * math.sin(ryaw)
        edge_gap = c*(rear[0]-front_x) + s*(rear[1]-front_y)
        age = (time.monotonic() - self.pick_dock_rear_observed_at
               if self.pick_dock_rear_mid_odom is not None else None)
        return {'lidar_gap_m': remaining, 'front_gap_m': edge_gap,
                'source': source, 'rear_scan_age_s': age}


    def dock_trial_goal_from_face(self, face_odom):
        """Pose of robot lift-center when it is inside the selected pallet.

        Pn face is already verified by YOLO Lock2 + three LiDAR frames.
        The existing 30 cm pallet depth and rear-wall depth calculation supply
        the center inset; no outside standoff or invented waypoint is used.
        """
        x, y, yaw = (float(v) for v in face_odom)
        inset = float(self.pick_lidar_insert_center_depth_m)
        return (x + inset * math.cos(yaw),
                y + inset * math.sin(yaw), yaw)


    def dock_trial_active_source_valid(self):
        # A frozen left-to-right ACTIVE source only; never a stored pallet.
        item = self.survey_current
        if not isinstance(item, dict) or item.get('status') != 'ACTIVE':
            return False
        if item.get('label') != self.goods or self.pick_lock2_bearing_odom is None:
            return False
        proj = item.get('projection')
        if not isinstance(proj, dict):
            return False
        try:
            x, y = float(proj['x_home_m']), float(proj['y_home_m'])
            return (math.isfinite(x) and math.isfinite(y)
                    and not self.source_is_in_warehouse_zone(x, y))
        except (KeyError, TypeError, ValueError, OverflowError):
            return False


    def dock_trial_odom_at_scan(self, stamp_ns):
        # Associate each verified LiDAR geometry with its actual scan time.
        try:
            tf = self.tf_buffer.lookup_transform(
                'odom', 'base_link', Time(nanoseconds=int(stamp_ns)))
            p = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),
                             1-2*(q.y*q.y+q.z*q.z))
            pose = (float(p.x), float(p.y), float(yaw))
            return pose if all(math.isfinite(x) for x in pose) else None
        except (TransformException, TypeError, ValueError, OverflowError):
            return None


    def dock_trial_reference_stamp_ns(self, now):
        """Use the actual scan-time reference for OpenNav's existing timeout.

        The initial verified face is available before the first tracking tick.
        Once a scan has been synchronized, use that scan's ROS timestamp.
        Do not renew an old reference just because the 10 Hz timer fired.
        """
        stamp = int(self.pick_dock_last_scan_ns)
        if stamp > 0:
            return stamp
        age = max(0.0, now-self.pick_dock_last_measurement_at)
        return max(1, self.get_clock().now().nanoseconds-int(age*1e9))


    def dock_trial_next_synced_scan(self, now):
        """Return a recent original scan + exact-time odom, or pending status."""
        pending = False
        for stamp, received_at, points in reversed(self.survey_lidar_cache):
            if stamp <= self.pick_dock_last_scan_ns or now-received_at > 0.35:
                break
            pending = True
            odom = self.dock_trial_odom_at_scan(stamp)
            if odom is not None:
                return stamp, received_at, points, odom, pending
        return 0, None, None, None, pending


    def dock_trial_pose_heartbeat(self):
        """10 Hz: verified LiDAR goal and FRONT face for one OpenNav action.

        OpenNav handles ALIGN -> INSERT internally using IEKF/TF and the face
        axis. Task Manager has no velocity publisher in either docking phase.
        When the locked front legs are occluded, both odom poses are held.
        A live synchronized scan renews the validity of the odom reference;
        the heartbeat does not manufacture a fresh measurement timestamp.
        """
        if (self.state != 'PICK_LIDAR_DOCK_INSIDE' or
                self.active_action != 'dock_trial' or
                self.pick_dock_goal_odom is None):
            return
        if (not self.dock_trial_active_source_valid() or
                not isinstance(self.survey_current, dict) or
                self.pick_dock_source_id != self.survey_current.get('source_id')):
            self.fail('PICK_DOCK_SOURCE_CHANGED_OR_IN_WAREHOUSE')
            return
        now = time.monotonic()
        goal = self.dock_trial_pose_msg(self.pick_dock_goal_odom)
        reference_stamp = self.dock_trial_reference_stamp_ns(now)
        goal.header.stamp = Time(nanoseconds=reference_stamp).to_msg()
        self.pick_dock_pose_pub.publish(goal)
        self.pick_dock_target_gap_pub.publish(Float64(data=max(0.0,
            float(self.virtual_settings['pallet_depth_m']) -
            float(self.pick_lidar_insert_center_depth_m) -
            float(self.params('pick_lidar_forward_from_base_m')))))
        self.pick_dock_last_pose_at = now
        corridor = self.pick_dock_corridor_odom
        # The FRONT controller measurement has its own timestamp. Never
        # publish the frozen gate/corridor as if it were a new sensor sample.
        front_measurement = self.pick_dock_front_face_odom
        if front_measurement is not None and self.pick_dock_front_scan_ns > 0:
            msg = self.dock_trial_pose_msg(front_measurement)
            msg.header.stamp = Time(nanoseconds=self.pick_dock_front_scan_ns).to_msg()
            self.pick_dock_face_pub.publish(msg)
        # A stored pair is never published outside the frozen FRONT plane.
        # The scan-time gate below also excludes queued pre-entry measurements.
        rear_gap_to_front = self.dock_trial_front_gap(
            self.current_fresh_docking_odom_pose())
        if rear_gap_to_front is not None and rear_gap_to_front >= 0.0:
            self.clear_dock_rear_measurement()
        if (rear_gap_to_front is not None and rear_gap_to_front < 0.0 and
                self.pick_dock_rear_mid_odom is not None and
                self.pick_dock_rear_seen_count > 0 and
                getattr(self, 'pick_dock_rear_scan_ns', 0) > 0):
            rear_x, rear_y = self.pick_dock_rear_mid_odom
            rear_yaw = self.pick_dock_rear_yaw_odom
            if rear_yaw is None:
                rear_yaw = self.pick_dock_anchor_odom[2]
            rear_msg = self.dock_trial_pose_msg((rear_x, rear_y, rear_yaw))
            rear_msg.header.stamp = Time(
                nanoseconds=self.pick_dock_rear_scan_ns).to_msg()
            self.pick_dock_rear_pub.publish(rear_msg)
            if self.pick_dock_rear_inner_axis_odom is not None:
                axis = self.dock_trial_pose_msg(self.pick_dock_rear_inner_axis_odom)
                axis.header.stamp = rear_msg.header.stamp
                self.pick_dock_rear_axis_pub.publish(axis)
        if now - self.pick_dock_feedback_diag_at >= 2.0:
            self.pick_dock_feedback_diag_at = now
            gx, gy, gyaw = self.pick_dock_goal_odom
            robot = self.current_fresh_docking_odom_pose()
            lidar_age = now - self.pick_dock_last_measurement_at
            sync_age = max(0.0, (self.get_clock().now().nanoseconds-reference_stamp)*1e-9)
            if sync_age > 0.35:
                self.emit('PICK_DOCK_SYNC_AGE: P%d synchronized_scan_age=%.3fs '
                          'measurement_age=%.3fs track=%s' % (
                              int(self.pick_dock_source_id)+1, sync_age, lidar_age,
                              self.pick_dock_track_reason))
            if robot is None:
                self.emit('PICK_DOCK_FEEDBACK: phase=OPENNAV_AXIS robot_odom=UNAVAILABLE '
                          'goal_yaw=%+.2fdeg lidar_age=%.2fs track=%s' % (
                              math.degrees(gyaw), lidar_age, self.pick_dock_track_reason))
            else:
                rx, ry, ryaw = robot
                dx, dy = rx-gx, ry-gy
                lateral = -math.sin(gyaw)*dx + math.cos(gyaw)*dy
                metrics = pallet_docking_odom_metrics(
                    self.pick_dock_begin_odom, robot, self.pick_dock_goal_odom)
                self.emit('PICK_DOCK_FEEDBACK: phase=OPENNAV_AXIS robot_yaw=%+.2fdeg '
                          'goal_yaw=%+.2fdeg yaw_err=%+.2fdeg '
                          'lateral_to_goal_axis=%+.3fm '
                          'odom_moved=%s planned_along=%s remaining_along=%+.3fm '
                          'center_err=%.3fm lidar_age=%.2fs track=%s' % (
                              math.degrees(ryaw), math.degrees(gyaw),
                              math.degrees(metrics['yaw_error_rad']), lateral,
                              ('%.3fm' % metrics['moved_along_m'])
                              if metrics['moved_along_m'] is not None else 'UNAVAILABLE',
                              ('%.3fm' % metrics['required_along_m'])
                              if metrics['required_along_m'] is not None else 'UNAVAILABLE',
                              metrics['remain_along_m'], metrics['error_xy_m'],
                              lidar_age, self.pick_dock_track_reason))
        if (corridor is not None and
                corridor['source_id'] == self.pick_dock_source_id):
            self.pick_dock_corridor_pub.publish(String(data=json.dumps({
                'source_id': int(corridor['source_id'])+1,
                'frame_id': 'odom',
                'face_odom': list(corridor['face_odom']),
                'inner_width_m': corridor['inner_width_m'],
                'lidar_measurement_age_s': round(now-corridor['measured_at'], 3),
                'source': 'VERIFIED_PN_LIDAR_INNER_EDGES',
            })))


    def clear_dock_rear_measurement(self):
        """Discard rear data on exit/recovery, including its original stamp."""
        self.pick_dock_rear_seen_count = 0
        self.pick_dock_rear_mid_odom = None
        self.pick_dock_rear_yaw_odom = None
        self.pick_dock_rear_observed_at = 0.0
        self.pick_dock_rear_scan_ns = 0
        self.pick_dock_rear_inner_axis_odom = None


    def on_pallet_rear_gate(self, msg):
        """Receive the exact FRONT axis and opening time from OpenNav."""
        if (self.state != 'PICK_LIDAR_DOCK_INSIDE' or
                self.active_action != 'dock_trial'):
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (stamp < self.pick_dock_gate_action_start_ns or
                stamp <= self.pick_dock_rear_gate_ns):
            return
        self.pick_dock_rear_gate_ns = stamp
        self.pick_dock_rear_gate_pose = None
        self.clear_dock_rear_measurement()
        if not msg.header.frame_id:
            self.emit('PICK_DOCK_REAR_GATE_CLOSED: discard rear scan')
            return
        # Both sides of this installation use the same odom frame.
        # Never interpret a pose in an unrelated frame as an odom plane.
        if msg.header.frame_id != 'odom':
            self.emit('PICK_DOCK_REAR_GATE_FRAME_INVALID: ' + msg.header.frame_id)
            return
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        pose = (float(p.x), float(p.y), float(yaw))
        if not all(math.isfinite(v) for v in pose):
            return
        self.pick_dock_rear_gate_pose = pose
        # REAR updates never change this geometry. Synchronize the external
        # corridor/goal once to the exact FRONT line already locked in C++.
        corridor = self.pick_dock_corridor_odom
        if corridor is not None and corridor.get('source_id') == self.pick_dock_source_id:
            corridor['face_odom'] = pose
        self.pick_dock_goal_odom = self.dock_trial_goal_from_face(pose)
        self.pick_lidar_insert_target_odom = self.pick_dock_goal_odom
        self.emit('PICK_DOCK_REAR_GATE_OPEN: P%d locked_front=(%.3f,%.3f,%+.2fdeg)' % (
            int(self.pick_dock_source_id)+1, pose[0], pose[1], math.degrees(pose[2])))


    def dock_trial_front_gap(self, odom):
        return pallet_lidar_front_gap(
            odom, self.pick_dock_rear_gate_pose,
            float(self.params('pick_lidar_forward_from_base_m')))


    def update_dock_rear_measurement(self, rear, now, stamp_ns):
        """Keep only an actual scan-time rear pair, never renew its stamp."""
        self.pick_dock_rear_seen_count += 1
        self.pick_dock_rear_mid_odom = tuple(rear['rear_mid_odom'])
        self.pick_dock_rear_yaw_odom = float(rear['rear_yaw_odom'])
        self.pick_dock_rear_observed_at = now
        self.pick_dock_rear_scan_ns = int(stamp_ns)
        self.pick_dock_rear_inner_axis_odom = rear.get('rear_inner_axis_odom')


    def dock_trial_publish_tracked_pose(self):
        """Update Pn FRONT outside, and REAR depth/steering after LiDAR enters.

        The frozen Pn face is the spatial association anchor; it is NEVER
        moved to the next similar opening. When occluded/scan TF unavailable,
        only the target update pauses; the 10 Hz heartbeat continues to issue
        the last verified odom goal until DockRobot finishes.
        """
        if (not self.dock_trial_active_source_valid() or
                self.pick_dock_source_id != self.survey_current.get('source_id')):
            self.fail('PICK_DOCK_SOURCE_CHANGED_OR_IN_WAREHOUSE')
            return False
        now = time.monotonic()
        reason = None
        odom = None
        scan_points = None
        received_at = None
        if self.pick_dock_anchor_odom is None:
            reason = 'WAIT_FRESH_LIDAR'
        else:
            # Reuse a recent original scan that has its own exact-time TF.
            # A newer scan without TF must not invalidate an older usable one.
            stamp, received_at, scan_points, odom, pending = self.dock_trial_next_synced_scan(now)
            if odom is None:
                # Transient gap between scan arrival and TF availability is
                # normal; keep the verified odom goal and retry next tick.
                if now - self.pick_dock_last_measurement_at <= 0.35:
                    return False
                reason = 'WAIT_SCAN_TIME_TF' if pending else 'WAIT_FRESH_LIDAR'
            else:
                self.pick_dock_last_scan_ns = stamp
                fx, fy, fyaw = self.pick_dock_anchor_odom
                # Switch by physical LiDAR position at THIS scan's timestamp,
                # never by front occlusion or the mission state's name.
                front_gap = self.dock_trial_front_gap(odom)
                if self.pick_dock_rear_gate_pose is not None:
                    if (stamp < self.pick_dock_rear_gate_ns or
                            front_gap is None or front_gap >= 0.0):
                        # A scan acquired before the shared gate, or a scan
                        # still outside it, is not a REAR observation.
                        if front_gap is not None and front_gap >= 0.0:
                            self.clear_dock_rear_measurement()
                        return False
                    # Inside: find only the two predicted rear sites of Pn.
                    # Rear depth stays independent. Verified inner edges also
                    # supply steering, without rewriting the frozen FRONT gate.
                    rear = measure_rear_pallet_legs(
                        scan_points, odom, self.pick_locked_front_legs_odom,
                        self.pick_dock_rear_gate_pose[2],
                        float(self.virtual_settings['pallet_depth_m']),
                        lidar_forward_m=float(self.params('pick_lidar_forward_from_base_m')),
                        pallet_inner_width_m=float(self.virtual_settings.get(
                            'pallet_inner_width_m', float(self.virtual_settings['pallet_width_m'])-0.10)))
                    if rear is not None:
                        self.update_dock_rear_measurement(rear, received_at, stamp)
                        self.pick_dock_last_measurement_at = received_at
                        self.pick_dock_track_reason = 'LIDAR_REAR_LEGS_FRESH_MATCH'
                        corridor = self.pick_dock_corridor_odom
                        if (corridor is not None and
                                corridor.get('source_id') == self.pick_dock_source_id):
                            # Same-pallet rear match renews identity evidence,
                            # not the spatial FRONT corridor itself.
                            corridor['measured_at'] = received_at
                        if now-self.pick_dock_rear_last_diag_at >= 0.8:
                            self.pick_dock_rear_last_diag_at = now
                            target = max(0.0, float(self.virtual_settings['pallet_depth_m']) -
                                float(self.pick_lidar_insert_center_depth_m) -
                                float(self.params('pick_lidar_forward_from_base_m')))
                            self.emit('PICK_DOCK_REAR_LEGS: P%d lidar_to_rear_axis=%+.3fm '
                                      'target_gap=%.3fm remaining_along=%+.3fm '
                                      'front_lidar_gap=%+.3fm count=%d front_axis_unchanged=1' % (
                                          int(self.pick_dock_source_id)+1,
                                          rear['rear_from_lidar_axis_m'], target,
                                          rear['rear_from_lidar_axis_m']-target,
                                          front_gap, self.pick_dock_rear_seen_count))
                            if rear.get('rear_inner_axis_odom') is not None:
                                ax, ay, ah = rear['rear_inner_axis_odom']
                                lateral = -math.sin(ah)*(odom[0]-ax) + math.cos(ah)*(odom[1]-ay)
                                heading = wrap(ah-odom[2])
                                width = rear['rear_inner_width_m']
                                envelope = (float(self.params('body_half_width_m'))*abs(math.cos(heading)) +
                                            float(self.params('front_edge_x_m'))*abs(math.sin(heading)))
                                self.emit('PICK_DOCK_REAR_INNER_EDGES: width=%.3fm left_gap=%+.3fm right_gap=%+.3fm lateral=%+.3fm '
                                          'heading_ref_err=%+.2fdeg raw_pair_delta=%+.2fdeg' % (
                                              width, width*0.5-envelope-lateral,
                                              width*0.5-envelope+lateral, lateral,
                                              math.degrees(heading),
                                              math.degrees(wrap(rear['rear_raw_pair_yaw_odom']-ah))))
                        return True
                    # Normal rear occlusion: hold the same verified geometry.
                    reason = 'REAR_PAIR_OCCLUDED_INSIDE'
                else:
                    self.clear_dock_rear_measurement()
                    # Only front recognition is permitted outside, even if
                    # both rear posts happen to be visible in the scan.
                    expected = wrap(math.atan2(fy-odom[1], fx-odom[0])-odom[2])
                    # Map frozen P2/P3 and delivered slot centres to this SAME
                    # scan-time odom frame; do not admit their LiDAR points as Pn.
                    excluded_odom=[]
                    map_pose=self.current_locked_source_map_pose_at(stamp)
                    if map_pose is not None:
                        cm,sm=math.cos(map_pose[2]),math.sin(map_pose[2])
                        co,so=math.cos(odom[2]),math.sin(odom[2])
                        for other_x,other_y in self.other_frozen_pallet_centers_map():
                            dx,dy=other_x-map_pose[0],other_y-map_pose[1]
                            bx,by=cm*dx+sm*dy,-sm*dx+cm*dy
                            excluded_odom.append((odom[0]+co*bx-so*by,
                                                  odom[1]+so*bx+co*by))
                    # ONLY points around the exact two front-leg centres locked
                    # in map at initial verification are used for re-measurement.
                    # Use the odom companion of that map anchor so missing/slower
                    # map TF does not change identity or rotate the footprint.
                    locked_front_points = select_locked_pallet_front_points(
                        scan_points,
                        odom_pose_at_scan=odom,
                        locked_face_odom=self.pick_dock_anchor_odom,
                        pallet_width_m=float(self.virtual_settings['pallet_width_m']),
                        pallet_inner_width_m=float(self.virtual_settings.get(
                            'pallet_inner_width_m',
                            float(self.virtual_settings['pallet_width_m'])-0.10)),
                        excluded_source_odom_xy=excluded_odom,
                        # If a pair is unexpectedly unavailable, filter to zero
                        # candidates; NEVER revert to nearest-gap association.
                        locked_front_legs_odom_xy=(
                            self.pick_locked_front_legs_odom or ()),
                    )
                    # The physical pair is already locked in odom. Camera loss
                    # or clipping must not remove its LiDAR leg measurements.
                    self.pick_camera_last_assist = 'LOCKED_LIDAR_LEGS'
                    face = detect_pallet_opening(
                        locked_front_points,
                        rear_obstacle_points_base=scan_points,
                        expected_bearing_rad=expected,
                        pallet_width_m=float(self.virtual_settings['pallet_width_m']),
                        pallet_inner_width_m=float(self.virtual_settings.get(
                            'pallet_inner_width_m',
                            float(self.virtual_settings['pallet_width_m'])-0.10)),
                        pallet_depth_m=float(self.virtual_settings['pallet_depth_m']),
                        robot_width_m=2.0*float(self.params('body_half_width_m')),
                        max_distance_m=2.2,
                        refine_front_plane=True,
                        front_pair_locked=True)
                    if face is None or not bool(face.get('opening_verified', False)):
                        reason = ('LOCKED_ACTIVE_FRONT_OCCLUDED' if not locked_front_points
                                  else 'OPENING_OCCLUDED_OR_INCOMPLETE')
                    else:
                        measured = body_goal_to_map(
                            *odom, float(face['face_x_m']),
                            float(face['face_y_lidar_m']),
                            float(face['entry_yaw_base_rad']))
                        # Existing 5.5cm / 6deg correspondence is an IDENTITY
                        # gate, not a publishing limit or a new stop condition.
                        # Keeping the frozen anchor prevents latching to P2.
                        if (math.hypot(measured[0]-fx, measured[1]-fy) > 0.055
                                or abs(wrap(measured[2]-fyaw)) > math.radians(6.0)):
                            reason = 'NOT_FROZEN_PALLET_P%d' % (
                                int(self.pick_dock_source_id)+1)
                        else:
                            self.pick_dock_front_face_odom = measured
                            self.pick_dock_front_scan_ns = int(stamp)
                            self.pick_dock_front_observed_at = received_at
                            self.pick_dock_goal_odom = self.dock_trial_goal_from_face(measured)
                            self.pick_lidar_insert_target_odom = self.pick_dock_goal_odom
                            self.pick_dock_corridor_odom = {
                                'source_id': self.pick_dock_source_id,
                                'face_odom': tuple(float(v) for v in measured),
                                'inner_width_m': float(face['opening_clear_m']),
                                'measured_at': received_at,
                            }
                            self.pick_dock_last_measurement_at = received_at
                            self.pick_dock_track_reason = 'LIDAR_FRESH_MATCH'
                            if now-self.pick_dock_last_diag_at >= 2.0:
                                c, ss = math.cos(float(face['entry_yaw_base_rad'])), math.sin(float(face['entry_yaw_base_rad']))
                                ey = ss*float(face['face_x_m'])-c*float(face['face_y_lidar_m'])
                                half = float(face['opening_clear_m'])*0.5
                                width = float(self.params('body_half_width_m'))
                                # Half-envelope includes yaw: conservative side clearances.
                                yaw = float(face['entry_yaw_base_rad'])
                                envelope = width*abs(c)+float(self.params('front_edge_x_m'))*abs(ss)
                                self.emit('PICK_DOCK_FRONT_INNER_EDGES: width=%.3fm left_gap=%+.3fm right_gap=%+.3fm lateral=%+.3fm heading=%+.2fdeg' % (
                                    2*half, half-envelope-ey, half-envelope+ey, ey, math.degrees(yaw)))
                                self.pick_dock_last_diag_at = now
                                self.emit('PICK_DOCK_TRACK: P%d face_base=(%.3f,%.3f) '
                                          'yaw=%+.2fdeg center_odom=(%.3f,%.3f) '
                                          'matched_anchor=1 phase=%s camera=%s front_plane=1 raw_pair_yaw=%+.2fdeg' % (
                                              int(self.pick_dock_source_id)+1,
                                              float(face['face_x_m']),
                                              float(face['face_y_lidar_m']),
                                              math.degrees(float(face['entry_yaw_base_rad'])),
                                              self.pick_dock_goal_odom[0],
                                              self.pick_dock_goal_odom[1],
                                              self.pick_dock_phase,
                                              self.pick_camera_last_assist,
                                              math.degrees(face['median_pair_yaw_base_rad'])))
                            return True
        if reason:
            self.pick_dock_track_reason = reason
            if now-self.pick_dock_last_diag_at >= 2.0:
                self.pick_dock_last_diag_at = now
                self.emit('PICK_DOCK_TRACK_HOLD: P%d reason=%s '
                          'holding_same_verified_odom_goal=1' % (
                              int(self.pick_dock_source_id)+1, reason))
        return False


    def begin_pick_predock(self, face_odom, face_map):
        """Reach the measured entrance axis before slow pallet insertion."""
        stand = float(self.params('pick_lidar_standoff_m'))
        goal_map = (
            face_map[0] - stand * math.cos(face_map[2]),
            face_map[1] - stand * math.sin(face_map[2]),
            face_map[2],
        )
        goal_odom = (face_odom[0] - stand*math.cos(face_odom[2]),
                     face_odom[1] - stand*math.sin(face_odom[2]), face_odom[2])
        goal = self.pick_predock_nav_goal(goal_odom)
        goal.pose.header.frame_id = 'odom'
        self.pick_predock_goal_odom = goal_odom
        self.pick_lidar_predock_face_odom = tuple(float(v) for v in face_odom)
        self.pick_predock_goal_map = goal_map
        self.pick_predock_retry_scan_ns = None
        self.pick_lidar_stage_count += 1
        self.pick_lidar_stage_active = True
        self.emit('PICK_PRE_DOCK_NAV_BEGIN: P%d goal_map=(%.3f,%.3f,%+.2fdeg) '
                  'center_to_face=%.3fm; Nav2 aligns before OpenNav' % (
                      int(self.survey_current['source_id']) + 1,
                      goal_map[0], goal_map[1], math.degrees(goal_map[2]), stand))
        self.transition('NAV_TO_PICK_STANDOFF',
                        'Nav2 precise approach on verified pallet axis')
        self.send_action('nav', goal, 'PICK_LIDAR_ACQUIRE')


    def retry_pick_predock_nav(self):
        """Retry precisely the same measured Pn axis after Nav2 releases it.

        A fresh scan is used to avoid immediately retrying identical occupied
        map data. No new validity gate is imposed on an active controller.
        No second lock, survey reset, target substitution or action timeout.
        """
        pose = self.pick_predock_goal_odom
        if pose is None or not self.nav_client.server_is_ready():
            return
        retry_stamp = self.pick_predock_retry_scan_ns
        if retry_stamp is not None and int(getattr(self, 'survey_lidar_stamp_ns', 0)) == retry_stamp:
            return
        self.pick_predock_retry_scan_ns = None
        self.emit('PICK_PRE_DOCK_REPLAN: reuse verified Pn goal')
        goal = self.pick_predock_nav_goal(pose)
        goal.pose.header.frame_id = 'odom'
        self.send_action('nav', goal, 'PICK_LIDAR_ACQUIRE')


    def dock_trial_send_goal(self):
        """One DockRobot action owns both outside ALIGN and pallet INSERT.

        Task Manager only publishes measured poses; DOCK_NAV2 is the sole
        velocity source throughout the action.
        """
        if self.pick_dock_phase != 'AXIS':
            self.fail('DOCK_PHASE_NOT_AXIS')
            return
        if self.active_action is not None:
            self.fail('DOCK_PHASE_ACTION_OVERLAP')
            return
        if self.pick_dock_goal_odom is None:
            self.fail('DOCK_PHASE_GOAL_MISSING')
            return
        request = DockRobot.Goal()
        request.use_dock_id = False
        request.dock_type = 'pallet_dock'
        request.navigate_to_staging_pose = False
        request.max_staging_time = 0.0
        request.dock_pose = self.dock_trial_pose_msg(self.pick_dock_goal_odom)
        self.active_action = 'dock_trial'
        self.goal_handle = None
        self.action_started = time.monotonic()
        self.transition('PICK_LIDAR_DOCK_INSIDE',
                        'DockRobot FRONT opening -> REAR posts, frozen ACTIVE Pn')
        self.mode_pub.publish(String(data='DOCK_NAV2'))
        self.pick_dock_pose_pub.publish(
            self.dock_trial_pose_msg(self.pick_dock_goal_odom))
        self.pick_dock_target_gap_pub.publish(Float64(data=max(0.0,
            float(self.virtual_settings['pallet_depth_m']) -
            float(self.pick_lidar_insert_center_depth_m) -
            float(self.params('pick_lidar_forward_from_base_m')))))
        self.pick_dock_last_pose_at = time.monotonic()
        self.emit('PICK_LIDAR_DOCK_CONTINUOUS_BEGIN: P%d '
                  'center_odom=(%.3f,%.3f,%+.1fdeg) '
                  'face_anchor=(%.3f,%.3f) inset=%.3fm '
                  'controller=DockRobot phase=FRONT_THEN_REAR' % (
                      int(self.pick_dock_source_id)+1,
                      self.pick_dock_goal_odom[0], self.pick_dock_goal_odom[1],
                      math.degrees(self.pick_dock_goal_odom[2]),
                      self.pick_dock_anchor_odom[0], self.pick_dock_anchor_odom[1],
                      self.pick_lidar_insert_center_depth_m))
        self.emit('PICK_DOCK_AXIS_BEGIN: P%d goal_odom=(%.3f,%.3f,%+.2fdeg) '
                  'same_Pn_front_legs=1' % (
                      int(self.pick_dock_source_id)+1,
                      self.pick_dock_goal_odom[0], self.pick_dock_goal_odom[1],
                      math.degrees(self.pick_dock_goal_odom[2])))
        try:
            future = self.pick_dock_client.send_goal_async(request)
            future.add_done_callback(self.dock_trial_on_goal)
        except Exception as exc:
            self.fail('DOCK_SEND_EXCEPTION: ' + str(exc))


    def dock_trial_start(self, face_odom):
        """Start exactly one OpenNav DockRobot action for ALIGN -> INSERT.

        Before this call, the existing three-scan consensus locked the two
        FRONT legs of the frozen ACTIVE source. All lidar association and
        rear-wall depth logic remain unchanged.
        """
        if not self.dock_trial_active_source_valid():
            self.fail('PICK_DOCK_NO_ACTIVE_SOURCE_OR_IN_WAREHOUSE')
            return
        if DockRobot is None or self.pick_dock_client is None:
            self.fail('DOCK_ACTION_TYPE_MISSING')
            return
        if self.active_action is not None:
            self.fail('DOCK_ACTION_OVERLAP')
            return
        if not self.pick_dock_client.wait_for_server(timeout_sec=0.0):
            self.fail('DOCK_SERVER_UNAVAILABLE')
            return
        depth = float(self.virtual_settings['pallet_depth_m'])
        wall_depth = self.pick_lidar_rear_depth_m
        center_depth = wall_limited_center_depth(
            pallet_depth_m=depth,
            front_edge_x_m=float(self.params('front_edge_x_m')),
            rear_obstacle_distance_m=wall_depth,
            margin_m=float(self.params('pick_lidar_wall_margin_m')),
            center_tolerance_m=0.03)
        if center_depth is None:
            self.fail('PICK_INSERT_DEPTH_BLOCKED: existing rear-wall geometry')
            return
        center_depth = self.pick_rear_gap_center_depth(depth, center_depth)
        if center_depth is None:
            self.fail('PICK_INSERT_DEPTH_BLOCKED: measured rear wall prevents requested lidar gap; no lift')
            return
        self.pick_lidar_insert_center_depth_m = center_depth
        self.emit('PICK_DOCK_REAR_TARGET: P%d lidar_to_rear_axis=%.3fm '
                  'inset=%.3fm front_edge_margin=%.3fm' % (
                      int(self.survey_current['source_id'])+1,
                      depth - center_depth - float(self.params('pick_lidar_forward_from_base_m')),
                      center_depth,
                      depth - center_depth - float(self.params('front_edge_x_m'))))
        # A new pallet never inherits rear measurements from the prior action.
        self.clear_dock_rear_measurement()
        self.pick_dock_rear_gate_pose = None
        self.pick_dock_rear_gate_ns = 0
        self.pick_dock_gate_action_start_ns = self.get_clock().now().nanoseconds
        self.pick_dock_anchor_odom = tuple(float(v) for v in face_odom)
        self.pick_dock_source_id = self.survey_current['source_id']
        self.pick_dock_last_scan_ns = self.pick_dock_front_scan_ns
        self.pick_dock_last_measurement_at = self.pick_dock_front_observed_at
        self.pick_dock_track_reason = 'INITIAL_3_SCAN_CONSENSUS'
        self.pick_dock_feedback_diag_at = 0.0
        self.pick_dock_phase = 'AXIS'  # one action, OpenNav handles ALIGN then INSERT
        self.pick_dock_goal_odom = self.dock_trial_goal_from_face(
            self.pick_dock_anchor_odom)
        self.pick_lidar_insert_target_odom = self.pick_dock_goal_odom
        self.pick_dock_begin_odom = self.current_fresh_docking_odom_pose()
        if self.pick_dock_begin_odom is not None:
            initial_metrics = pallet_docking_odom_metrics(
                self.pick_dock_begin_odom, self.pick_dock_begin_odom,
                self.pick_dock_goal_odom)
            self.emit('PICK_DOCK_ODOM_BEGIN: P%d start_odom=(%.3f,%.3f) '
                      'required_along=%.3fm center_odom=(%.3f,%.3f)' % (
                          int(self.pick_dock_source_id)+1,
                          self.pick_dock_begin_odom[0],
                          self.pick_dock_begin_odom[1],
                          initial_metrics['required_along_m'],
                          self.pick_dock_goal_odom[0],
                          self.pick_dock_goal_odom[1]))
        self.pick_lidar_stage_count += 1
        self.pick_lidar_stage_active = True
        self.emit('PICK_DOCK_CONTROLLER_HANDOFF: P%d one OpenNav action, '
                  'face=(%.3f,%.3f,%+.2fdeg) center_inset=%.3fm' % (
                      int(self.pick_dock_source_id)+1,
                      self.pick_dock_anchor_odom[0],
                      self.pick_dock_anchor_odom[1],
                      math.degrees(self.pick_dock_anchor_odom[2]),
                      center_depth))
        self.dock_trial_send_goal()


    def dock_trial_on_goal(self, future):
        if self.active_action != 'dock_trial' or self.state == 'FAULT':
            return
        try:
            handle = future.result()
            if not handle.accepted:
                self.fail('DOCK_GOAL_REJECTED: phase=' + self.pick_dock_phase)
                return
            self.goal_handle = handle
            self.emit('DOCK_TRIAL_GOAL_ACCEPTED: phase=AXIS_OPENNAV')
            handle.get_result_async().add_done_callback(self.dock_trial_on_result)
        except Exception as exc:
            self.fail('DOCK_GOAL_EXCEPTION: ' + str(exc))


    def dock_trial_on_result(self, future):
        """OpenNav alone certifies the rear-post docking completion.

        During one DockRobot action OpenNav crosses the FRONT entrance,
        follows the REAR post pair, and finishes when its own controller
        measures LiDAR at the REAR plane. Task Manager must never drive
        or independently re-verify the final centimetres.
        """
        if (self.active_action != 'dock_trial' or self.state == 'FAULT' or
                self.pick_dock_phase != 'AXIS'):
            return
        try:
            result = future.result()
            ok = (result.status == GoalStatus.STATUS_SUCCEEDED and
                  bool(result.result.success))
            code = int(result.result.error_code)
        except Exception as exc:
            self.fail('DOCK_RESULT_EXCEPTION: ' + str(exc))
            return
        if not ok:
            self.fail('DOCK_TRIAL_FAILED: phase=TWO_STAGE_OPENNAV '
                      'action_status=%s error_code=%s Pn=%s '
                      'last_tracking=%s pose_age_s=%.2f' % (
                          result.status, code, self.pick_dock_source_id,
                          self.pick_dock_track_reason,
                          time.monotonic()-self.pick_dock_last_pose_at))
            return

        # No extra ODOM_FINISH state, no independent ODOM acceptance test.
        # The OpenNav result itself is the sole docking completion authority.
        self.active_action = None
        self.goal_handle = None
        self.pick_lidar_stage_active = False
        self.pick_dock_phase = 'IDLE'
        self.stop_motion()
        self.emit('PICK_DOCK_OPENNAV_REAR_SUCCESS: P%d '
                  'phase=REAR_POSTS lidar_target_gap=%.3fm '
                  'rear_observed_count=%d; lift MAX next' % (
                      int(self.pick_dock_source_id)+1,
                      float(self.virtual_settings['pallet_depth_m']) -
                      float(self.pick_lidar_insert_center_depth_m) -
                      float(self.params('pick_lidar_forward_from_base_m')),
                      self.pick_dock_rear_seen_count))
        self.pick_dock_anchor_odom = None
        self.pick_dock_goal_odom = None
        self.pick_dock_corridor_odom = None
        self.pick_dock_begin_odom = None
        self.request_nav_disable()
        self.lift_command_started_at = time.monotonic()
        self.transition('WAIT_LIFT_UP_ARM',
                        'OpenNav rear-post docking SUCCESS; NAV OFF before lift')

