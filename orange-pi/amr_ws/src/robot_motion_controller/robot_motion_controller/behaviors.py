"""robot_motion_controller behavior implementation (one canonical source).

Mixed into the existing RobotTaskManager node during the structural phase.
No additional node or independent /cmd_vel publisher is created.
"""

from geometry_msgs.msg import Twist
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import Spin
from robot_core.geometry import wrap
from robot_motion_controller.rotation_profile import OnePassRotation
from std_msgs.msg import String
import math
import time

class MotionBehaviorMixin:

    def start_initial_spin(self, angle, next_state, label):
        # NAV2_SURVEY_FROM_DIRECT_V1: Only change survey turn driver.
        if not (math.isfinite(angle) and 0 < abs(angle) <= math.radians(125)):
            self.fail('INVALID_SURVEY_SPIN_ANGLE'); return
        why=self.survey_direct_spin_ready()
        if why:
            self.reason='WAIT_NAV2_SURVEY_READY: '+why
            return
        odom_before = self.current_fresh_docking_odom_pose()
        if odom_before is None:
            self.fail('NAV2_SPIN_START_ODOM_UNAVAILABLE')
            return
        if label != 'SURVEY_TRIM':
            self.survey_spin_trim_attempts = 0
        self.survey_spin_goal_yaw_odom = wrap(odom_before[2] + float(angle))
        self.nav2_spin_driver = 'survey'
        self.nav2_spin_label = label
        self.nav2_spin_early_cancel_pending = False
        goal=Spin.Goal()
        goal.target_yaw=float(angle)
        goal.time_allowance.sec=0
        self.transition('SPIN_'+label,
                        'NAV2_SPIN %.1fdeg' % math.degrees(angle))
        # Only turns that actively SEARCH / RE-AIM with Vision run slowly.
        # Returning from the initial survey is not an observation phase, so it
        # keeps the normal Nav2 /spin speed.  Verification still uses the
        # survey driver/tolerance because this is part of the initial survey.
        slow_labels = {
            'SURVEY_RIGHT',
            'SURVEY_LEFT',
            'SURVEY_REFINE',
            'SURVEY_FINE_ALIGN',
        }
        action_kind = 'survey_spin' if label in slow_labels else 'spin'

        # Set both controls before the action can emit its first cmd_vel.
        self.supervised_pub.publish(String(data='SPIN'))
        self.mode_pub.publish(String(data='NAV'))
        self.emit('NAV2_SPIN_PROFILE: label=%s action=%s' % (label, action_kind))
        self.send_action(action_kind, goal, next_state)


    def begin_precision_spin(self, relative_rad, next_state, label, max_rate=None):
        """Direct IEKF-closed-loop pivot. LiDAR, camera and SLAM keep running.

        Task Manager sets target yaw; ESP32 only tracks wheel commands.
        Observed turn error must be strictly below 1% of the ordered angle.
        Survey LEFT returns to the original, captured HOME yaw, not +60
        degrees relative to a possibly imperfect RIGHT turn.
        """
        pose = self.current_fresh_docking_odom_pose()
        if pose is None:
            self.reason = 'WAIT_PRECISION_SPIN_IEKF_ODOM'
            return False
        angle = float(relative_rad)
        if not math.isfinite(angle) or abs(angle) < math.radians(0.5):
            self.fail('PRECISION_SPIN_INVALID_ANGLE')
            return False

        if label == 'SURVEY_RIGHT':
            self.survey_direct_home_yaw = pose[2]
        if label == 'SURVEY_LEFT' and self.survey_direct_home_yaw is not None:
            goal = self.survey_direct_home_yaw
        elif label == 'HOME_SWEEP_LEFT':
            self.precision_home_sweep_origin_yaw = pose[2]
            goal = wrap(pose[2] + angle)
        elif label in ('HOME_SWEEP_RIGHT', 'HOME_SWEEP_CENTER') and self.precision_home_sweep_origin_yaw is not None:
            home_offset = (-float(self.params('home_final_sweep_angle_deg'))
                           if label == 'HOME_SWEEP_RIGHT' else 0.0)
            goal = wrap(self.precision_home_sweep_origin_yaw + math.radians(home_offset))
        else:
            goal = wrap(pose[2] + angle)
        self.precision_spin_goal_yaw = goal
        # Route turns are relative, with a fixed positive direction even at pi.
        # Keep survey/HOME absolute-yaw behavior unchanged.
        self.route_spin_requested = angle if label in ('PICK_LEFT', 'RETURN') else None
        self.route_spin_progress = 0.0
        self.route_spin_last_yaw = pose[2]
        self.precision_spin_next_state = next_state
        self.precision_spin_label = label
        self.precision_spin_tolerance_rad = abs(angle) * 0.008  # 0.8%, inside the requested <1%
        self.precision_spin_max_w = min(0.35, max(0.10,
            float(max_rate if max_rate is not None else self.params('pick_fast_spin_rad_s'))))
        self.precision_spin_last_cmd = 0.0
        self.precision_spin_last_tick = time.monotonic()
        self.precision_spin_last_measure_at = self.precision_spin_last_tick
        self.precision_spin_last_measure_yaw = pose[2]
        self.precision_spin_omega = 0.0
        self.precision_spin_settled_samples = 0
        self.precision_spin_last_diag_at = 0.0
        # A sign fixed at the START of the maneuver prevents hunting on
        # overshoot. Return-to-HOME still uses its captured absolute yaw.
        initial_error = wrap(goal - pose[2])
        direction = 1 if initial_error > 0.0 else -1
        if self.route_spin_requested is not None or abs(abs(initial_error) - math.pi) <= 1e-6:
            direction = 1 if angle > 0.0 else -1
        self.precision_spin_planner = OnePassRotation(
            direction, self.precision_spin_max_w,
            self.precision_spin_tolerance_rad)
        self.precision_spin_phase = 'APPROACH'
        self.precision_spin_hold_since = 0.0
        if label == 'PICK_LEFT':
            self.pick_direct_spin_target_yaw = goal
        if label.startswith('SURVEY_'):
            self.transition('SPIN_'+label, 'DIRECT_IEKF_CLOSED_LOOP; LiDAR+SLAM_ALWAYS_ON')
        else:
            self.transition('SPIN_'+label, 'DIRECT_IEKF_PRECISION; no Nav2 collision Spin')
        self.mode_pub.publish(String(data='DOCK'))
        self.supervised_pub.publish(String(data='SPIN'))
        self.publish_dock(0.0, 0.0)
        self.emit('PRECISION_SPIN_BEGIN: label=%s requested=%+.2fdeg goal_yaw=%+.2fdeg '
                  'tol=%.3fdeg max_w=%.3f' % (
                      label, math.degrees(angle), math.degrees(goal),
                      math.degrees(self.precision_spin_tolerance_rad), self.precision_spin_max_w))
        return True


    def begin_direct_survey_turn(self, relative_rad, next_state, label):
        """Keep the established survey state flow; remove time-only completion."""
        self.begin_precision_spin(relative_rad, next_state, label,
                                  max_rate=float(self.params('survey_direct_angular_rad_s')))


    def precision_spin_tick(self, now=None):
        """Single-pass goal-oriented turn; measured IEKF yaw with predicted braking.

        Sign is fixed at start. On BRAKING, output only 0 (no second correction).
        The configured Nav2 velocity smoother alone performs downstream angular
        acceleration limiting. LiDAR/SLAM never pause during this motion.
        """
        now = time.monotonic() if now is None else now
        if self.precision_spin_goal_yaw is None:
            self.publish_dock(0.0, 0.0)
            return
        pose = self.current_fresh_docking_odom_pose()
        if pose is None:
            self.publish_dock(0.0, 0.0)
            self.precision_spin_last_cmd = 0.0
            if now - self.precision_spin_last_diag_at >= 1.5:
                self.precision_spin_last_diag_at = now
                self.emit('PRECISION_SPIN_WAIT_IEKF: label=%s; zero angular command' %
                          self.precision_spin_label)
            return
        yaw = pose[2]
        route_angle = getattr(self, 'route_spin_requested', None)
        if route_angle is not None:
            self.route_spin_progress += wrap(yaw - self.route_spin_last_yaw)
            self.route_spin_last_yaw = yaw
            error = route_angle - self.route_spin_progress
        else:
            error = wrap(self.precision_spin_goal_yaw - yaw)
        dt_measured = now - self.precision_spin_last_measure_at
        delta = (0.0 if self.precision_spin_last_measure_yaw is None
                 else wrap(yaw - self.precision_spin_last_measure_yaw))
        if dt_measured >= 0.025 and abs(delta) > 1e-7:
            raw_w = max(-1.2, min(1.2, delta / dt_measured))
            self.precision_spin_omega = (0.55 * raw_w +
                                         0.45 * self.precision_spin_omega)
            self.precision_spin_last_measure_yaw = yaw
            self.precision_spin_last_measure_at = now
        elif dt_measured >= 0.40:
            # When yaw is unchanged, don't retain a phantom speed forever.
            self.precision_spin_omega = 0.0
            self.precision_spin_last_measure_at = now

        measured_w = self.precision_spin_omega
        if (self.wheel_odom_w is not None and
                now - self.wheel_odom_seen_at < 0.25 and
                math.isfinite(self.wheel_odom_w)):
            measured_w = (0.60 * measured_w + 0.40 * self.wheel_odom_w)
        planner = self.precision_spin_planner
        was_braking = planner.braking
        command = planner.command(error, measured_w)
        # Never rely on the instantaneous yaw error's sign for cmd_w.
        self.precision_spin_last_tick = now
        self.precision_spin_last_cmd = command
        self.publish_dock(0.0, command)
        if planner.braking and not was_braking:
            self.precision_spin_phase = 'BRAKING'
            self.precision_spin_hold_since = now
            self.emit('PRECISION_SPIN_BRAKE: label=%s remaining=%+.3fdeg '
                      'omega_est=%+.3f stopping_angle=%.3fdeg; ONE_PASS_NO_REVERSE' % (
                          self.precision_spin_label, math.degrees(error),
                          measured_w, math.degrees(planner.stop_distance)))
        if now - self.precision_spin_last_diag_at >= 0.8:
            self.precision_spin_last_diag_at = now
            self.emit('PRECISION_SPIN_TRACK: label=%s remaining=%+.3fdeg '
                      'omega_est=%+.3f cmd_w=%+.3f phase=%s stop_deg=%.3f' % (
                          self.precision_spin_label, math.degrees(error),
                          measured_w, command, self.precision_spin_phase,
                          math.degrees(planner.stop_distance)))
        if not planner.braking:
            return
        # All turns transfer at measured standstill, without a fixed dwell.
        # Preserve each mode's existing measured standstill check.
        fresh_wheel = (self.wheel_odom_w is not None and
                       now - self.wheel_odom_seen_at < 0.65 and
                       math.isfinite(self.wheel_odom_w))
        if (abs(measured_w) > 0.025 or
                (route_angle is not None and fresh_wheel and
                 abs(self.wheel_odom_w) > 0.025)):
            return
        label = self.precision_spin_label
        next_state = self.precision_spin_next_state
        tol = self.precision_spin_tolerance_rad
        final_error_deg = math.degrees(error)
        self.publish_dock(0.0, 0.0)
        self.precision_spin_goal_yaw = None
        self.precision_spin_label = None
        self.precision_spin_next_state = None
        self.precision_spin_planner = None
        self.precision_spin_phase = 'IDLE'
        self.route_spin_requested = None
        if abs(error) >= tol:
            self.emit('PRECISION_SPIN_OUT_OF_TOL: label=%s final_error=%+.3fdeg '
                      'tol=%.3fdeg; ONE_PASS_NO_REVERSE; NOT_ACCEPTED' % (
                          label, final_error_deg, math.degrees(tol)))
            # This is a route orientation, not the precision placement gate.
            # Nav2 starts from the measured pose, without a second trim turn.
            info = 'IEKF one-pass turn outside requested tolerance; check logs'
        else:
            self.emit('PRECISION_SPIN_DONE: label=%s final_error=%+.3fdeg '
                      'tol=%.3fdeg one_pass=1 corrections=0' % (
                          label, final_error_deg, math.degrees(tol)))
            info = 'IEKF single-pass turn completed'
        if label == 'PICK_LEFT':
            self.pick_direct_spin_target_yaw = None
            if abs(error) < tol:
                self.emit('PICK_DIRECT_SPIN_DONE: remaining=%+.3fdeg; one_pass=1' %
                          final_error_deg)
        if label and label.startswith('SURVEY_'):
            self.survey_direct_next = None
        self.transition(next_state, info)
        if route_angle is not None:
            self.supervised_pub.publish(String(data='NONE'))
            self.emit('ROUTE_TURN_HANDOFF: label=%s actual_delta=%+.2fdeg '
                      'remaining=%+.2fdeg; next=%s' % (
                          label, math.degrees(route_angle-error), final_error_deg,
                          next_state))
            if next_state == 'AFTER_PICK_LEFT':
                self.nav_to_slot()
            elif next_state == 'AFTER_TURN':
                self.continue_session_after_drop()


    def direct_survey_turn_tick(self, now):
        """Survey angle closes on fresh IEKF yaw, never a fixed timer."""
        self.precision_spin_tick(now)


    def demo_retrace_permitted(self):
        """One mission START authorizes bounded reverse along the docking axis.

        There is NO claim of rear obstacle sensing; a person must keep the
        controlled demo aisle clear. Odom/ESP32 freshness is non-negotiable.
        """
        now = time.monotonic()
        return (bool(self.params('demo_auto_bounded_retrace'))
                and self.bridge_connected and self.bridge_error in ('NONE', '')
                and -5 <= self.bridge_base_age_ms <= 1500
                and now-self.status_time < 2.0
                and self.current_fresh_docking_odom_pose() is not None)


    def demo_spin_permitted(self):
        """Permit the next mission pivot after successful reverse.

        Unlike reverse, the spin must not depend on a pallet-docking odometry
        cache that is no longer used after the lift. Equipment/link integrity
        remains checked separately by the existing motion health routine.
        """
        now = time.monotonic()
        return (bool(self.params('demo_auto_bounded_retrace'))
                and self.bridge_connected and self.nav_ready
                and self.bridge_error in ('NONE', '')
                and 0 <= self.bridge_base_age_ms <= 1500
                and now - self.status_time < 2.0)


    def record_retrace_odom(self):
        """Keep the actually travelled dock approach in odom (20 Hz).

        The trail contains body poses, not camera/LiDAR geometric estimates.
        Only its last two metres are needed for a 0.4/0.5 m reverse.
        """
        phase = None
        if self.state in ('NAV_TO_PICK_STANDOFF', 'SECOND_LOCK_REALIGN',
                          'WAIT_TARGET', 'PICK_LIDAR_ACQUIRE',
                          'PICK_LIDAR_DOCK_INSIDE') and not self.carrying:
            phase = 'pick'
        elif self.state in ('NAV_SLOT', 'DOCK_SLOT') and self.carrying:
            phase = 'drop'
        if phase is None:
            return
        pose = self.current_fresh_docking_odom_pose()
        if pose is None:
            return
        p = tuple(float(v) for v in pose)
        history = self.retrace_trails[phase]
        if not history or math.hypot(p[0]-history[-1][0], p[1]-history[-1][1]) >= 0.018:
            history.append(p)
            # Keep last 2 m of physical path. Old points are never reused
            # for a new pallet/slot after the route is armed.
            while len(history) > 3:
                length = sum(math.hypot(b[0]-a[0], b[1]-a[1])
                             for a,b in zip(history[:-1],history[1:]))
                if length <= 2.0:
                    break
                history.pop(0)


    def begin_demo_retrace(self, distance_m, state):
        """Arm a straight exit exactly once, with fresh odom and NAV ACK.

        The existing recorded approach length check is retained; it is not
        a proof that a rear obstacle cannot appear. The controlled demo
        aisle must be kept clear. Never replay heading changes from the
        inbound Nav2 route after depositing a pallet.
        """
        distance = float(distance_m)
        speed = float(self.params('demo_retrace_cruise_mps'))
        angular = float(self.params('demo_retrace_angular_max_rad_s'))
        lookahead = float(self.params('demo_retrace_lookahead_m'))
        accel = float(self.params('demo_retrace_accel_mps2'))
        tolerance = float(self.params('demo_retrace_goal_tolerance_m'))
        if not (all(math.isfinite(v) and v > 0 for v in
                    (distance, speed, angular, lookahead, accel, tolerance)) and
                speed <= 0.08 and angular <= 0.12 and tolerance < distance):
            self.fail('RETRACE_CONFIG_INVALID: existing ScanGuard limits v<=0.08, w<=0.12')
            return
        pose = self.current_fresh_docking_odom_pose()
        if pose is None:
            return
        # Preserve the existing measured-route availability requirement.
        # The trail is used ONLY as evidence of previous travel, not as a
        # set of steering/yaw targets. Do not copy or trim the whole path.
        phase = 'pick' if state == 'BACK_OUT_PICK' else 'drop'
        history = self.retrace_trails[phase]
        points = [tuple(pose), *reversed(history)]
        travel = sum(math.hypot(b[0]-a[0], b[1]-a[1])
                     for a, b in zip(points, points[1:]))
        if travel < distance - 1e-4:
            self.fail('RETRACE_INSUFFICIENT_MEASURED_ROUTE: %.3f/%.3fm' % (travel, distance))
            return
        self.retrace_origin = tuple(float(v) for v in pose)
        self.retrace_distance_m = distance
        self.retrace_speed = speed
        self.retrace_last_v = 0.0
        self.retrace_last_tick = time.monotonic()
        self.retrace_last_diag_at = 0.0
        # The lift handshake already owns STOP. Do not send a new Nav2
        # action or Spin during this exit. Tick owns the DOCK/REVERSE mode.
        self.transition(state, 'IEKF straight reverse on captured extraction axis')
        self.emit('DEMO_STRAIGHT_REVERSE_BEGIN: state=%s distance=%.3fm '
                  'yaw=%+.2fdeg speed=%.3fm/s recorded=%.3fm' % (
                      state, distance, math.degrees(pose[2]), speed, travel))


    def demo_retrace_tick(self):
        """One straight reverse controller for pickup and drop exits."""
        if not self.check_motion_health(docking=False):
            return
        origin = getattr(self, 'retrace_origin', None)
        pose = self.current_fresh_docking_odom_pose()
        if origin is None or pose is None:
            self.publish_dock(0.0, 0.0)
            return
        from robot_motion_controller.retrace import straight_reverse_command
        now = time.monotonic()
        v, omega, progress, cross, yaw_error, done = straight_reverse_command(
            origin, pose, self.retrace_distance_m, self.retrace_last_v,
            now-self.retrace_last_tick,
            speed=self.retrace_speed,
            lookahead=float(self.params('demo_retrace_lookahead_m')),
            w_max=float(self.params('demo_retrace_angular_max_rad_s')),
            accel=float(self.params('demo_retrace_accel_mps2')),
            tolerance=float(self.params('demo_retrace_goal_tolerance_m')))
        self.retrace_last_tick = now
        self.retrace_last_v = abs(v)
        self.publish_dock(v, omega)
        if done:
            self.emit('DEMO_STRAIGHT_REVERSE_DONE: state=%s travelled=%.3fm '
                      'cross=%+.3fm yaw_err=%+.2fdeg' % (
                          self.state, progress, cross, math.degrees(yaw_error)))
            pickup = self.state == 'BACK_OUT_PICK'
            self.retrace_origin = None
            if pickup:
                # Release extraction before arming the pivot. If a map/odom
                # transform is temporarily missing, the existing AFTER state
                # retries the handoff, never the already-completed reverse.
                self.transition('AFTER_PICK_RETRACE',
                                'Straight exit complete; orient toward warehouse')
                self.begin_pick_transport()
            else:
                # Preserve the existing post-drop half-turn and return flow.
                self.transition('AFTER_DROP_RETRACE',
                                'Straight exit complete; scheduled IEKF pivot next')
                self.begin_route_exit_spin(False)
            return
        if now-self.retrace_last_diag_at >= 2.0:
            self.retrace_last_diag_at = now
            self.emit('DEMO_STRAIGHT_REVERSE_TRACK: state=%s along=%.3fm '
                      'cross=%+.3fm yaw_err=%+.2fdeg v=%+.3f w=%+.3f' % (
                          self.state, progress, cross, math.degrees(yaw_error), v, omega))
            if self.state == 'BACK_OUT_PICK':
                # Preview during ongoing motion, never block extraction on it.
                try:
                    heading = self.pick_transport_heading()
                except (TypeError, ValueError, OverflowError):
                    heading = None  # preview only; final handoff reports config errors
                if heading is not None:
                    entry, map_pose, target, angle = heading
                    self.emit('PICK_TRANSPORT_PREVIEW: slot=%s entry=(%.3f,%.3f) '
                              'bearing=%+.2fdeg turn_now=%+.2fdeg' % (
                                  self.slot, entry[0], entry[1],
                                  math.degrees(target), math.degrees(angle)))


    def publish_dock(self, v, w):
        if self.stamped:
            msg = TwistStamped()

            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )

            msg.header.frame_id = 'base_link'
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(w)

        else:
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)

        self.dock_pub.publish(msg)


    def rotation_safe(self, now=None, search=False, supervised=False):
        """Check mission/ESP32 readiness for in-place spins, without LiDAR.

        Obstacle checks are reserved for forward motion. The commanded
        pivot still depends on bridge status and the existing permission rule.
        """
        now = time.monotonic() if now is None else now
        radius = self.rotation_swept_radius_m()
        step = float(self.params('search_step_rad'))
        max_steps = int(self.params('search_max_steps'))
        wait_s = float(self.params('search_observe_s'))
        expected = ('CARRY', 'TOP_CONFIRMED') if self.carrying else (
            'EMPTY', 'BOTTOM_CONFIRMED')
        permission = (self.demo_spin_permitted() or
                      (self.rear_clear_confirmed and
                       self.supervised_maneuver_kind == 'SPIN' and
                       0 <= now - self.rear_clear_checked_at <
                       float(self.params('supervised_maneuver_max_s'))))
        return (
            bool(self.params('motion_enabled'))
            and (not search or bool(self.params('search_rotate_enabled')))
            and math.isfinite(radius) and radius >= 0.25
            and math.isfinite(step) and 0 < step <= 0.35
            and 1 <= max_steps <= 18
            and math.isfinite(wait_s) and wait_s >= 0.8
            and (not supervised or permission)
            and self.bridge_connected and self.nav_ready
            and self.bridge_error in ('NONE', '')
            and 0 <= self.bridge_base_age_ms <= 1500
            and now - self.status_time <= 2.0
            and (self.bridge_cargo, self.bridge_lift_pos) == expected
        )


    def pick_transport_heading(self):
        """Get bearing to the CURRENT selected slot entry entirely in map.

        This is a geometric bearing, not a Nav2 path or an obstacle guarantee.
        It is previewed during reverse and recomputed at the actual exit pose.
        Do not store a stale map bearing or mix map yaw with odom yaw.
        """
        drop = self.storage_drop_pose()
        if drop is None:
            raise ValueError('Missing measured drop pose: ' + str(self.slot))
        entry = self.storage_entry_pose(drop)
        if not all(math.isfinite(v) for v in entry):
            raise ValueError('Non-finite storage entry pose')
        pose = self.current_map_pose()
        if pose is None or not all(math.isfinite(v) for v in pose):
            return None
        dx, dy = entry[0]-pose[0], entry[1]-pose[1]
        # Bearing of a zero-length vector is undefined. If already at the
        # entry, use its configured yaw; Nav2 still owns final placement.
        target = entry[2] if dx == 0.0 and dy == 0.0 else math.atan2(dy, dx)
        return entry, pose, target, wrap(target-pose[2])

    def begin_pick_transport(self):
        """Hand off the completed reverse to one IEKF turn, then Nav2.

        No planning request or fixed pause before the turn. The already
        existing route spin tracks a relative yaw in continuous IEKF odom.
        AFTER_PICK_RETRACE remains the retry state until a turn or Nav2 is armed.
        """
        if not self.check_motion_health(docking=False):
            return False
        if self.active_action is not None:
            self.fail('Overlapping Nav2 actions forbidden')
            return False
        self.rear_clear_confirmed = False
        self.supervised_maneuver_kind = 'NONE'
        self.supervised_pub.publish(String(data='NONE'))
        try:
            heading = self.pick_transport_heading()
        except (TypeError, ValueError, OverflowError) as exc:
            self.fail('STORAGE_ROUTE_CONFIG: ' + str(exc))
            return False
        if heading is None:
            self.reason = 'WAIT_PICK_TRANSPORT_MAP_TF'
            return False
        entry, map_pose, target, angle = heading
        tolerance = math.radians(float(self.params('mission_spin_early_accept_deg')))
        if abs(angle) > tolerance and not self.demo_spin_permitted():
            self.reason = 'WAIT_ROUTE_TURN_PERMISSION'
            return False
        self.emit('PICK_TRANSPORT_HEADING: slot=%s entry=(%.3f,%.3f) '
                  'robot_map_yaw=%+.2fdeg target_map_yaw=%+.2fdeg requested=%+.2fdeg' % (
                      self.slot, entry[0], entry[1], math.degrees(map_pose[2]),
                      math.degrees(target), math.degrees(angle)))
        # Reuse the existing mission handoff tolerance for insignificant turns.
        # The precision profile's own tolerance is not changed.
        if abs(angle) <= tolerance:
            self.emit('PICK_REVERSE_NAV_HANDOFF: owner=Nav2; turn_skipped=1 dwell=0')
            self.nav_to_slot()
            return True
        # Keep the internal PICK_LEFT label for the existing Mux and callbacks;
        # relative angle is SIGNED, so this maneuver can turn either direction.
        if not self.begin_precision_spin(angle, 'AFTER_PICK_LEFT', 'PICK_LEFT',
                                         max_rate=float(self.params('pick_fast_spin_rad_s'))):
            return False
        self.emit('PICK_REVERSE_SPIN_HANDOFF: slot=%s requested=%+.2fdeg '
                  'owner=IEKF dwell=0; Nav2 next' % (self.slot, math.degrees(angle)))
        return True

    def begin_route_exit_spin(self, pickup):
        """Dynamic pickup/next-source bearing; retain the same IEKF pivot."""
        if pickup:
            return self.begin_pick_transport()
        if not self.check_motion_health(docking=False):
            return False
        angle = float(self.params('return_spin_rad'))
        if not self.mission.complete:
            pose = self.current_map_pose()
            if pose is None:
                self.reason = 'WAIT_NEXT_SOURCE_MAP_TF'
                return False
            try:
                source = self.survey_items[self.mission.delivered]
                goal = self.source_view_candidates(source,pose)[0]
                dx,dy = goal[0]-pose[0],goal[1]-pose[1]
                target = goal[2] if math.hypot(dx,dy) < float(self.params('pick_local_hop_m')) else math.atan2(dy,dx)
                angle = wrap(target-pose[2])
            except (IndexError, KeyError, TypeError, ValueError, OverflowError) as exc:
                self.fail('NEXT_SOURCE_VIEW_CONFIGURATION: '+str(exc))
                return False
            self.emit('RETURN_NEXT_SOURCE_HEADING: P%d requested=%+.2fdeg' % (
                self.mission.delivered+1,math.degrees(angle)))
            if abs(angle) <= math.radians(float(self.params('mission_spin_early_accept_deg'))):
                self.continue_session_after_drop()
                return True
        if not self.demo_spin_permitted():
            self.reason = 'WAIT_ROUTE_TURN_PERMISSION'
            return False
        if not math.isfinite(angle) or not 0.01 < abs(angle) <= math.pi + 1e-6:
            self.fail('INVALID_ROUTE_TURN_ANGLE')
            return False
        label = 'RETURN'
        after = 'AFTER_TURN'
        if not self.begin_precision_spin(angle, after, label,
                                         max_rate=float(self.params('pick_fast_spin_rad_s'))):
            return False
        self.emit('ROUTE_TURN_BEGIN: label=%s signed_deg=%+.2f owner=IEKF; Nav2 next' % (
            label, math.degrees(angle)))
        return True

    def begin_pick_direct_spin(self):
        return self.begin_route_exit_spin(True)

    def pick_direct_spin_tick(self):
        self.precision_spin_tick()


    def start_spin(self, angle, next_state, label, trim=False):
        """Mission return/HOME yaw from IEKF; other Nav2 behaviors unchanged."""
        supervised = label in ('PICK_LEFT', 'RETURN', 'HOME_SWEEP_LEFT',
                               'HOME_SWEEP_RIGHT', 'HOME_SWEEP_CENTER')
        if not math.isfinite(float(angle)) or not 0.01 < abs(angle) <= math.pi+0.05:
            self.fail('INVALID_NAV2_SPIN_ANGLE')
            return
        if not self.rotation_safe(search=(label == 'SEARCH_STEP'),
                                  supervised=supervised):
            self.fail('SPIN_BLOCKED: rotation interlock not ready')
            return
        # The mission return and final HOME survey use the same precise,
        # non-costmap-blocked in-place control as pickup. This does not change
        # Nav2's camera-directed Lock2 Spin.
        if not trim and label in ('RETURN', 'HOME_SWEEP_LEFT',
                                  'HOME_SWEEP_RIGHT', 'HOME_SWEEP_CENTER'):
            max_w = min(0.30, float(self.params('pick_fast_spin_rad_s')))
            self.begin_precision_spin(angle, next_state, label, max_rate=max_w)
            return
        odom = self.current_fresh_docking_odom_pose()
        if odom is None:
            self.fail('NAV2_SPIN_ODOM_STALE')
            return
        if not trim:
            self.survey_spin_trim_attempts = 0
        self.survey_spin_goal_yaw_odom = wrap(odom[2]+float(angle))
        self.nav2_spin_driver = 'general'
        self.nav2_spin_label = label
        self.nav2_spin_early_cancel_pending = False
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        # 180deg at 0.065rad/s requires ~50sec; old 25sec always times out.
        goal.time_allowance.sec = 0
        self.transition('SPIN_'+label,
                        'NAV2_SPIN %+.1fdeg' % math.degrees(angle))
        self.supervised_pub.publish(String(data='SPIN'))
        self.mode_pub.publish(String(data='NAV'))
        self.send_action('spin', goal, next_state)


    def mission_spin_early_accept_tick(self):
        """Avoid creeping through the last few degrees of mission turns.

        Send one Nav2 cancellation at a measured IEKF heading. The next action
        begins ONLY after the old spin action has returned CANCELED / SUCCEEDED.
        Camera/LiDAR fine realignment is excluded: it retains slow precise motion.
        """
        if self.active_action not in ('spin', 'survey_spin'):
            return False
        if self.goal_handle is None or self.nav2_spin_early_cancel_pending:
            return False
        if not self.state.startswith('SPIN_'):
            return False
        allowed_labels = {
            'SURVEY_RIGHT', 'SURVEY_LEFT', 'SURVEY_RETURN',
            'PICK_LEFT', 'RETURN',
            'HOME_SWEEP_LEFT', 'HOME_SWEEP_RIGHT', 'HOME_SWEEP_CENTER',
        }
        if self.nav2_spin_label not in allowed_labels:
            return False
        if self.survey_spin_goal_yaw_odom is None:
            return False
        pose = self.current_fresh_docking_odom_pose()
        if pose is None:
            return False
        remaining_deg = math.degrees(wrap(self.survey_spin_goal_yaw_odom - pose[2]))
        threshold = float(self.params(
            'survey_spin_early_accept_deg' if self.nav2_spin_driver == 'survey'
            else 'mission_spin_early_accept_deg'))
        if not (0.0 < threshold <= 7.0 and abs(remaining_deg) <= threshold):
            return False
        self.nav2_spin_early_cancel_pending = True
        self.emit('NAV2_SPIN_EARLY_CANCEL: state=%s remaining_deg=%+.2f '
                  'limit_deg=%.1f; no trim, wait Nav2 ACK' %
                  (self.state, remaining_deg, threshold))
        try:
            self.goal_handle.cancel_goal_async()
        except Exception as exc:
            # Let the already-running Nav2 action finish normally.
            self.nav2_spin_early_cancel_pending = False
            self.emit('NAV2_SPIN_EARLY_CANCEL_RACE: %s; wait original result' % exc)
            return False
        return True

