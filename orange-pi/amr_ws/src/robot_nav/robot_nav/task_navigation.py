"""Nav2 goal dispatch, map pose and speed profile integrations.

Methods moved unchanged from the 2026-11-15 amr_ws task source.
No additional ROS node or velocity publisher is created by this file.
"""

import math
import time
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, Spin, BackUp, DriveOnHeading
from nav2_msgs.msg import SpeedLimit
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException
)
from robot_core.parsing import safe_json, finite_pose
from robot_warehouse.slots import choose_slot
from robot_motion_controller.servo import body_goal_to_map


class NavigationTaskMixin:

    def nav_speed_for_state(self):
        """Absolute DWB speed limit selected by mission state."""
        mapping={
            'NAV_TO_PICK_STANDOFF': ('PICK_ROUTE', 'nav_speed_pick_approach_mps'),
            'NAV_SLOT': ('WAREHOUSE', 'nav_speed_warehouse_mps'),
            'DOCK_SLOT': ('WAREHOUSE_PLACE', 'dock_max_v'),
            'NAV_EXPLORE_SLOT': ('WAREHOUSE_EXPLORE', 'nav_speed_warehouse_mps'),
            'RETURN_OBSERVATION': ('RETURN', 'nav_speed_normal_mps'),
            'RETURN_HOME': ('RETURN_HOME', 'nav_speed_normal_mps'),
        }
        profile,param=mapping.get(self.state,('NORMAL','nav_speed_normal_mps'))
        speed=float(self.params(param))
        if not (math.isfinite(speed) and 0.02 <= speed <= 0.16):
            raise ValueError('INVALID_NAV_SPEED_PROFILE: %s=%r' % (param,speed))
        return profile,speed


    def publish_nav_speed_limit(self):
        profile,speed=self.nav_speed_for_state()
        msg=SpeedLimit()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.percentage=False
        msg.speed_limit=float(speed)
        self.nav_speed_limit_pub.publish(msg)
        if profile != self.nav_speed_profile or abs(speed-self.nav_speed_limit_mps)>1e-6:
            self.nav_speed_profile=profile
            self.nav_speed_limit_mps=speed
            self.emit('NAV_SPEED_PROFILE: %s max_linear=%.3fm/s' % (profile,speed))


    def current_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                str(self.params('fixed_map_frame')),
                'base_link',
                Time()
            )

            q = tf.transform.rotation

            yaw = math.atan2(
                2 * (q.w*q.z + q.x*q.y),
                1 - 2 * (q.y*q.y + q.z*q.z)
            )

            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
                yaw
            )

        except TransformException:
            return None


    def current_map_pose_at(self, stamp_ns):
        """Historical map pose, never silently substitute TF-now for sensor stamp."""
        try:
            stamp_ns = int(stamp_ns)
            if stamp_ns <= 0:
                return None
            tf = self.tf_buffer.lookup_transform(
                str(self.params('fixed_map_frame')), 'base_link',
                Time(nanoseconds=stamp_ns))
            q = tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                             1 - 2*(q.y*q.y + q.z*q.z))
            result = (float(tf.transform.translation.x),
                      float(tf.transform.translation.y), yaw)
            return result if all(math.isfinite(v) for v in result) else None
        except (TransformException, ValueError, TypeError, OverflowError):
            return None


    def current_locked_source_map_pose_at(self, stamp_ns):
        """Map pose for one LiDAR scan while preserving the frozen Pn map ROI.

        Prefer fully stamped map<-base_link TF. SLAM map<-odom is often
        published after the LiDAR timestamp, so exact full-chain lookup can
        temporarily extrapolate into the future. In that case compose the
        latest map<-odom with the SAME scan-stamped odom<-base_link. This
        preserves the scan-time robot motion, the frozen Pn map identity and
        all original spatial/three-scan verification gates. It does not
        substitute an unstamped robot pose or select a different pallet.
        """
        stamped = self.current_map_pose_at(stamp_ns)
        if stamped is not None:
            return stamped
        odom_at_scan = self.dock_trial_odom_at_scan(stamp_ns)
        if odom_at_scan is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                str(self.params('fixed_map_frame')), 'odom', Time())
            p, q = tf.transform.translation, tf.transform.rotation
            map_odom_yaw = math.atan2(
                2.0 * (q.w*q.z + q.x*q.y),
                1.0 - 2.0 * (q.y*q.y + q.z*q.z))
            result = body_goal_to_map(
                float(p.x), float(p.y), map_odom_yaw, *odom_at_scan)
            if not all(math.isfinite(v) for v in result):
                return None
            if not getattr(self, '_locked_map_tf_fallback_noted', False):
                self._locked_map_tf_fallback_noted = True
                self.emit('PICK_LIDAR_MAP_TF_RECOVERED: latest map->odom '
                          '+ scan-stamped odom->base_link; Pn source unchanged')
            return result
        except (TransformException, ValueError, TypeError, OverflowError):
            return None


    def make_goal(self, pose):
        from geometry_msgs.msg import PoseStamped

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()

        goal.pose.header.frame_id = str(
            self.params('fixed_map_frame')
        )

        goal.pose.header.stamp = (
            Time().to_msg()  # latest TF; avoid stale goal stamp on replans
        )

        goal.pose.pose.position.x = pose[0]
        goal.pose.pose.position.y = pose[1]

        yaw = pose[2]

        goal.pose.pose.orientation.z = (
            math.sin(yaw / 2)
        )
        goal.pose.pose.orientation.w = (
            math.cos(yaw / 2)
        )

        return goal


    def pick_predock_nav_goal(self, pose):
        """Outside-only pose on pallet axis, precise Nav2 goal checker."""
        import os
        from ament_index_python.packages import get_package_share_directory
        goal = self.make_goal(pose)
        goal.behavior_tree = os.path.join(
            get_package_share_directory('robot_nav'), 'behavior_trees',
            'nav_pick_predock.xml')
        return goal


    def send_action(self, kind, goal, next_state):
        if self.active_action:
            self.fail(
                'Overlapping Nav2 actions forbidden'
            )
            return

        client = {
            'nav': (self.nav_through_client if isinstance(goal, NavigateThroughPoses.Goal) else self.nav_client),
            'spin': self.spin_client,
            'survey_spin': self.survey_spin_client,
            'back': self.back_client,
            'drive': self.drive_client,
        }[kind]

        if kind == 'nav':
            try:
                self.publish_nav_speed_limit()
            except (TypeError,ValueError,OverflowError) as exc:
                self.fail(str(exc))
                return

        if not client.wait_for_server(timeout_sec=0.0):
            if kind == 'nav' and self.state in ('NAV_SLOT', 'DOCK_SLOT'):
                self.reason = 'WAREHOUSE_WAIT_NAV2_SERVER'
                return
            if (kind == 'nav' and self.state == 'NAV_TO_PICK_STANDOFF' and
                    self.pick_lidar_stage_active and self.pick_lidar_predock_face_odom is not None):
                self.reason = 'PICK_PRE_DOCK_WAIT_NAV2_SERVER'
                return
            self.fail(
                f'Nav2 {kind} action server unavailable'
            )
            return

        self.active_action = kind
        self.action_started = time.monotonic()

        self.mode_pub.publish(
            String(data='NAV')
        )

        if kind == 'nav':
            target = goal.poses[-1] if isinstance(goal, NavigateThroughPoses.Goal) else goal.pose
            p = target.pose
            pose_now = self.current_map_pose()
            q = p.orientation
            raw_pose = (p.position.x, p.position.y, math.atan2(
                2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            diagnostic = raw_pose
            frame = str(target.header.frame_id)
            if frame != str(self.params('fixed_map_frame')):
                try:
                    tf = self.tf_buffer.lookup_transform(
                        str(self.params('fixed_map_frame')), frame, Time())
                    tq = tf.transform.rotation
                    yaw = math.atan2(2*(tq.w*tq.z+tq.x*tq.y),
                                     1-2*(tq.y*tq.y+tq.z*tq.z))
                    diagnostic = body_goal_to_map(tf.transform.translation.x,
                                                  tf.transform.translation.y,
                                                  yaw, *raw_pose)
                except TransformException:
                    diagnostic = None  # diagnostics only; Nav2 owns its TF
            dist = (math.hypot(diagnostic[0]-pose_now[0], diagnostic[1]-pose_now[1])
                    if pose_now is not None and diagnostic is not None else float('nan'))
            self.nav_initial_goal_distance_m = dist
            self.nav_diagnostic_goal = diagnostic
            self.nav_progress_anchor_odom = None
            self.nav_progress_sample_at = 0.0
            self.nav_progress_pose_valid = False
            # Only the FIRST source observation (never later LiDAR staging).
            self.nav_view_start_map = (tuple(pose_now) if
                self.state == 'NAV_TO_PICK_STANDOFF' and
                not self.pick_lidar_stage_active and pose_now is not None
                else None)
            self.nav_view_cancel_pending = False
            self.nav_sensor_cancel_intent = False
            self.nav_view_check_at = 0.0
            self.emit('NAV2_GOAL_SENT: state=%s frame=%s goal=(%.3f,%.3f) '
                      'distance_from_robot=%.3fm' % (
                          self.state, frame, p.position.x, p.position.y, dist))
        if kind == 'nav':
            self.nav_feedback_logged_at = 0.0
            self.nav_plan_heading_last = None
            self.nav_plan_heading_at = 0.0
            self.nav_progress_at = self.action_started
            self.nav_best_distance_m = float('inf')
            self.nav_last_recovery_count = 0
            future = client.send_goal_async(goal, feedback_callback=self.on_nav_feedback)
        else:
            future = client.send_goal_async(goal)

        future.add_done_callback(
            lambda f: self.on_goal_sent(
                f, kind, next_state
            )
        )


    def on_nav_plan(self, msg):
        """Log live A* tangent; never generate or modify any command."""
        if self.active_action != 'nav' or msg.header.frame_id != str(self.params('fixed_map_frame')):
            return
        robot = self.current_map_pose()
        if robot is None or len(msg.poses) < 2:
            return
        # Closest path sample plus a fixed lookahead on the actual A* path.
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        i = min(range(len(points)), key=lambda k: math.dist(points[k], robot[:2]))
        j = i
        distance = 0.
        while j+1 < len(points) and distance < .25:
            distance += math.dist(points[j], points[j+1])
            j += 1
        if j == i or math.dist(points[j], points[i]) < .001:
            return
        angle = math.atan2(points[j][1]-points[i][1], points[j][0]-points[i][0])
        diff = math.atan2(math.sin(angle-robot[2]), math.cos(angle-robot[2]))
        previous = getattr(self, 'nav_plan_heading_last', None)
        now = time.monotonic()
        if previous is not None and (now-getattr(self, 'nav_plan_heading_at', 0.) < 1.0 or
                abs(math.atan2(math.sin(angle-previous), math.cos(angle-previous))) < math.radians(25)):
            return
        self.nav_plan_heading_last = angle
        self.nav_plan_heading_at = now
        self.emit('NAV2_PATH_HEADING: state=%s robot=%+.1fdeg path=%+.1fdeg turn=%+.1fdeg' % (
            self.state, math.degrees(robot[2]),math.degrees(angle),math.degrees(diff)))


    def on_nav_feedback(self, message):
        """Log Nav2 controller/recovery progress without interfering with its path."""
        if self.active_action != 'nav' or self.state == 'FAULT':
            return
        fb = getattr(message, 'feedback', None)
        if fb is None:
            return
        try:
            left = float(fb.distance_remaining)
            rec = int(fb.number_of_recoveries)
        except (TypeError, ValueError, AttributeError, OverflowError):
            return
        now = time.monotonic()
        # Frontier exploration retains its existing path-progress policy. It
        # is disabled by the current demo config. For ordinary mission routes,
        # a fresh Nav2 feedback distance may refer to a previous/first path.
        # Track actual IEKF displacement (including yaw) instead.
        if self.state == 'NAV_EXPLORE_SLOT':
            if math.isfinite(left) and left >= 0.0:
                if not (left == 0.0 and math.isinf(self.nav_best_distance_m) and
                        self.nav_initial_goal_distance_m > .04) and left <= self.nav_best_distance_m-.04:
                    self.nav_best_distance_m = left
                    self.nav_progress_at = now
            self.nav_progress_pose_valid = True
        elif now - getattr(self, 'nav_progress_sample_at', 0.0) >= .2:
            self.nav_progress_sample_at = now
            get_pose = getattr(self, 'current_fresh_docking_odom_pose', None)
            pose = get_pose() if callable(get_pose) else None
            if pose is not None:
                anchor = getattr(self, 'nav_progress_anchor_odom', None)
                if (anchor is None or math.hypot(pose[0]-anchor[0], pose[1]-anchor[1]) >= .04 or
                        abs(math.atan2(math.sin(pose[2]-anchor[2]), math.cos(pose[2]-anchor[2]))) >= .035 or
                        not getattr(self, 'nav_progress_pose_valid', False)):
                    self.nav_progress_anchor_odom = pose
                    self.nav_progress_at = now
                self.nav_progress_pose_valid = True
            else:
                self.nav_progress_pose_valid = False
        if now - self.nav_feedback_logged_at < 5.0:
            return
        self.nav_feedback_logged_at = now
        stationary_s = (now-self.nav_progress_at if getattr(self, 'nav_progress_pose_valid', False)
                        else float('nan'))
        detail = ''
        goal = getattr(self, 'nav_diagnostic_goal', None)
        get_map_pose = getattr(self, 'current_map_pose', None)
        robot = get_map_pose() if goal is not None and callable(get_map_pose) else None
        if robot is not None:
            dx, dy = goal[0]-robot[0], goal[1]-robot[1]
            c, s = math.cos(goal[2]), math.sin(goal[2])
            yaw = math.atan2(math.sin(goal[2]-robot[2]), math.cos(goal[2]-robot[2]))
            detail = (' xy_error_m=%.3f along_m=%+.3f cross_m=%+.3f yaw_error_deg=%+.2f' %
                      (math.hypot(dx,dy),c*dx+s*dy,s*dx-c*dy,math.degrees(yaw)))
        self.emit('NAV2_ROUTE_PROGRESS: state=%s elapsed_s=%.1f '
                  'remaining_m=%.3f recoveries=%d stationary_s=%.1f%s' % (
                      self.state, now-self.action_started, left, rec, stationary_s, detail))
        # Diagnostic only. Never use this log to cancel picking/storage.
        if stationary_s >= 15.0:
            self.emit('NAV2_ROUTE_SLOW: no measured >=4cm / 2deg progress for %.1fs; '
                      'inspect Nav2 controller/costmaps and ScanGuard' % stationary_s)
        # This is a REPLAN trigger, not a motion permission or a new fault.
        # Never cancel docking/pick/return goals here. The existing Nav2 action
        # must terminate before another frontier action is requested.
        if (self.state == 'NAV_EXPLORE_SLOT' and
                not self.explore_cancel_pending and
                self.goal_handle is not None and
                stationary_s >= float(self.params('warehouse_explore_stall_replan_s'))):
            self.explore_cancel_pending = True
            self.explore_cancel_sent_at = now
            self.emit('WAREHOUSE_FRONTIER_STALLED_REPLAN: stationary=%.1fs '
                      'remaining=%.3fm; request Nav2 cancel then select different frontier' %
                      (stationary_s, left))
            try:
                self.goal_handle.cancel_goal_async()
            except Exception as exc:
                self.explore_cancel_pending = False
                self.emit('WAREHOUSE_FRONTIER_CANCEL_RETRY: %s' % str(exc))


    def on_goal_sent(self, future, kind, next_state):
        if (
            self.state == 'FAULT'
            or self.active_action != kind
        ):
            return

        try:
            handle = future.result()

            if not handle.accepted:
                self.fail(
                    'Nav2 action goal rejected: ' + kind
                )
                return

            self.goal_handle = handle
            if kind == 'nav':
                self.emit('NAV2_GOAL_ACCEPTED: state=%s ack_ms=%.1f' % (
                    self.state, 1000.0*(time.monotonic()-self.action_started)))

            handle.get_result_async().add_done_callback(
                lambda f: self.on_action_result(
                    f, kind, next_state
                )
            )

        except Exception as exc:
            self.fail(
                'Nav2 send failure: ' + str(exc)
            )


    def confirm_storage_destination(self):
        """Report the already-selected storage goal at Lock2; no path action."""
        try:
            drop = self.storage_drop_pose()
            if drop is None:
                return
            entry = tuple(self.storage_entry_pose(drop))
            self.emit('PICK_STORAGE_DESTINATION_READY: P%d slot=%s entry=(%.3f,%.3f,%+.1fdeg) drop=(%.3f,%.3f)' % (
                int(self.survey_current['source_id'])+1,self.slot,
                entry[0],entry[1],math.degrees(entry[2]),drop[0],drop[1]))
        except (TypeError, ValueError, KeyError, OverflowError):
            # Diagnostic only. Live transport computes the current slot geometry.
            return
