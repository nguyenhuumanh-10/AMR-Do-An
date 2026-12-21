"""Mission state machine and service/action outcomes; sequencing only.

Methods moved unchanged from the 2026-11-15 amr_ws task source.
No additional ROS node or velocity publisher is created by this file.
"""

import json
import math
import time
from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from robot_core.mission_progress import MissionProgress
from robot_pallet.pallet_nav2_pose import (
    center_error, observation_view_goal, lidar_roi_observation_goal,
    source_left_to_right_key, source_home_bearing)
from robot_pallet.geometry import (
    wrap,
    lidar_direct_stage_distance,
    automatic_swept_radius,
    initial_roi_view_handoff_ready,
    camera_target_pixel_from_odom,
    camera_filter_lidar_points,
    pallet_docking_odom_metrics,
    measure_rear_pallet_legs,
)
from robot_core.parsing import safe_json, finite_pose
from robot_warehouse.slots import SLOT_ORDER
from robot_motion_controller.servo import body_goal_to_map


class MissionFlowMixin:

    def emit(self, message):
        self.event_pub.publish(
            String(data=message)
        )
        self.get_logger().info(message)


    def transition(self, new, info=''):
        previous = self.state
        if new == 'WAIT_TARGET' and previous != 'WAIT_TARGET':
            self.search_observe_started = time.monotonic()
            self.seen_count = 0
            self.seen_stamp = None
            self.seen_pixel = None
        self.state = new
        self.reason = info
        self.close_count = 0
        self.emit(f'{new}: {info}')


    def stop_motion(self):
        self.mode_pub.publish(
            String(data='STOP')
        )
        self.publish_dock(0.0, 0.0)


    def fail(self, reason):
        self.stop_motion()

        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

        self.active_action = None
        self.goal_handle = None
        self.lift_request_pending = False
        self.nav_enable_requested = False
        self.rear_clear_confirmed = False
        self.supervised_maneuver_kind = 'NONE'

        if self.bridge_stop_cli.service_is_ready():
            self.bridge_stop_cli.call_async(
                Trigger.Request()
            )

        self.transition('FAULT', reason)


    def on_action_result(self, future, kind, next_state):
        if (
            self.state == 'FAULT'
            or self.active_action != kind
        ):
            return

        try:
            result = future.result()

            # Continuous turn handoff: wait until Nav2 actually releases the
            # canceled Spin goal. A canceled goal in this one intended path is
            # NOT a fault; do not start the next action while its cmd_vel owns mux.
            if (kind in ('spin', 'survey_spin') and self.state.startswith('SPIN_')
                    and self.nav2_spin_early_cancel_pending and
                    result.status in (GoalStatus.STATUS_CANCELED,
                                      GoalStatus.STATUS_SUCCEEDED)):
                self.nav2_spin_early_cancel_pending = False
                self.active_action = None
                self.goal_handle = None
                self.nav2_verify_kind = None
                self.survey_spin_trim_attempts = 0
                self.rear_clear_confirmed = False
                self.supervised_maneuver_kind = 'NONE'
                pose = self.current_fresh_docking_odom_pose()
                remaining = (math.degrees(wrap(self.survey_spin_goal_yaw_odom - pose[2]))
                             if pose is not None and self.survey_spin_goal_yaw_odom is not None
                             else float('nan'))
                self.emit('NAV2_SPIN_EARLY_ACCEPT: state=%s remaining_deg=%+.2f '
                          'nav2_status=%d; continue without trim' %
                          (self.state, remaining, result.status))
                self.mode_pub.publish(String(data='NAV'))
                self.transition(next_state, 'IEKF angle accepted; Nav2 action released')
                return

            # NAV2_NEAR_PALLET_REFACTOR_V1:
            # Camera can stop a directed Nav2 Spin early once the ACTIVE pallet
            # is sufficiently visible/centered. A canceled Spin is then a normal
            # successful reacquire handoff, not a navigation fault.
            if (kind == 'spin' and self.state == 'SECOND_LOCK_REALIGN'
                    and bool(getattr(self, 'second_lock_realign_nav2_cancel', False))
                    and result.status in (
                        GoalStatus.STATUS_CANCELED,
                        GoalStatus.STATUS_SUCCEEDED)):
                self.active_action = None
                self.goal_handle = None
                self.second_lock_realign_nav2_cancel = False
                self.stop_motion()
                self.emit('SECOND_LOCK_REALIGN_NAV2_CENTERED_CANCEL: '
                          'ACTIVE source view sufficient')
                self.transition(
                    'WAIT_TARGET',
                    'ACTIVE source visible enough; Nav2 Spin handoff complete')
                return

            # Sensor handoff accepts the terminal CANCELED/SUCCEEDED result,
            # never cancellation-request ACK alone. Lock2 remains mandatory.
            view_handoff_ack = (
                kind == 'nav' and self.state == 'NAV_TO_PICK_STANDOFF' and
                (self.nav_view_cancel_pending or getattr(self, 'nav_sensor_cancel_intent', False)) and
                result.status in (GoalStatus.STATUS_CANCELED,
                                  GoalStatus.STATUS_SUCCEEDED))
            if view_handoff_ack:
                self.nav_view_cancel_pending = False
                self.nav_sensor_cancel_intent = False
                self.emit('NAV2_SENSOR_HANDOFF_ACK: status=%d; same ACTIVE source, refresh after release' % result.status)
            # Storage uses one Nav2 action at a time. Nav2 owns route
            # avoidance; layout edits happen only after motion ownership ends.
            if kind == 'nav' and self.state in ('NAV_SLOT', 'DOCK_SLOT'):
                if (getattr(self, 'storage_cancel_for_backoff', False) and
                        result.status in (GoalStatus.STATUS_CANCELED,
                                          GoalStatus.STATUS_ABORTED,
                                          GoalStatus.STATUS_SUCCEEDED)):
                    self.active_action = None
                    self.goal_handle = None
                    self.stop_motion()
                    self.storage_backoff_after_release()
                    return
                if result.status == GoalStatus.STATUS_ABORTED:
                    self.storage_navigation_aborted()
                    return
                if result.status == GoalStatus.STATUS_SUCCEEDED:
                    self.active_action = None
                    self.goal_handle = None
                    self.begin_storage_axis()
                    return
            if (kind == 'nav' and self.state == 'NAV_TO_PICK_STANDOFF' and
                    self.pick_lidar_stage_active and
                    self.pick_lidar_predock_face_odom is not None and
                    result.status == GoalStatus.STATUS_ABORTED):
                self.active_action = None
                self.goal_handle = None
                self.stop_motion()
                self.pick_predock_retry_scan_ns = int(getattr(self, 'survey_lidar_stamp_ns', 0))
                self.reason = 'PICK_PRE_DOCK_REPLAN_WAIT_NEW_SCAN'
                self.emit(self.reason)
                return
            if (kind == 'nav' and self.state == 'NAV_TO_PICK_STANDOFF' and
                    getattr(self, 'pick_view_identity_confirmed', False) and
                    result.status == GoalStatus.STATUS_ABORTED):
                self.active_action = None
                self.goal_handle = None
                self.nav_view_cancel_pending = False
                self.pick_lidar_stage_active = False
                self.stop_motion()
                self.resume_locked_lidar_view()
                return
            if (kind == 'nav' and self.state == 'NAV_TO_PICK_STANDOFF' and
                    not self.pick_lidar_stage_active and
                    result.status == GoalStatus.STATUS_ABORTED):
                self.active_action = None
                self.goal_handle = None
                self.stop_motion()
                self.advance_source_view('NAV2_VIEW_ABORTED')
                return
            if result.status != GoalStatus.STATUS_SUCCEEDED and not view_handoff_ack:
                self.emit('NAV2_ACTION_FAIL_DETAIL: kind=%s state=%s status=%d elapsed_s=%.1f' %
                          (kind, self.state, result.status,
                           time.monotonic() - self.action_started))
                # ABORTED is an ordinary planner result when the pallet is
                # marked occupied. Retry other known-free staging poses once
                # each. Never retry hardware/link faults or repeat indefinitely.
                failure_policy = ('warehouse_strategy=single_direct_nav2_goal'
                                  if self.state == 'NAV_SLOT' else
                                  'pick_staging_policy=single_nav2_goal')
                self.fail(f'Nav2 {kind} failed; status={result.status}; '
                          + failure_policy)
                return

        except Exception as exc:
            self.fail(
                'Nav2 result failure: ' + str(exc)
            )
            return
        # NAV2_INSERT_AND_LOCK2_HANDOFF_V2:
        if kind == 'spin' and self.state == 'PICK_LIDAR_ALIGN':
            self.active_action = None
            self.goal_handle = None
            self.pick_lidar_samples = []
            self.pick_lidar_last_scan_ns = 0
            self.pick_lidar_acquire_started = time.monotonic()
            self.transition('PICK_LIDAR_ACQUIRE',
                            'Nav2 Spin finished; verify LiDAR axis again')
            return

        if kind == 'drive' and self.state == 'PICK_LIDAR_DIRECT_STAGE':
            # Close the outside staging leg WITHOUT a new global Nav2 path.
            # This is only used when three LiDAR scans already established a
            # verified aperture, nearly-zero lateral offset and entrance yaw.
            # Re-measure the opening at the new pose BEFORE physical insertion.
            actual = self.current_fresh_docking_odom_pose()
            target = self.pick_lidar_direct_stage_target_odom
            if actual is None or target is None:
                self.fail('PICK_DIRECT_STAGE_FINISH_ODOM_MISSING')
                return
            err, yaw_err = center_error(actual, target)
            if err > 0.045 or abs(yaw_err) > math.radians(2.5):
                self.fail('PICK_DIRECT_STAGE_ODOM_MISMATCH: xy=%.3f yaw=%.1fdeg' %
                          (err, math.degrees(yaw_err)))
                return
            self.active_action = None
            self.goal_handle = None
            self.pick_lidar_stage_active = False
            self.pick_lidar_direct_stage_target_odom = None
            self.pick_lidar_samples = []
            self.pick_lidar_last_scan_ns = 0
            self.pick_lidar_acquire_started = time.monotonic()
            self.stop_motion()
            self.emit('PICK_LIDAR_DIRECT_STAGE_REACHED: odom_err=%.3fm; '
                      'reacquire 3 LiDAR scans before insertion' % err)
            self.transition('PICK_LIDAR_ACQUIRE',
                            'Outside straight stage complete; verify opening again')
            return

        if kind == 'drive' and self.state == 'PICK_NAV2_INSERT':
            # Nav2 reports complete; verify *physical* odom target before lift.
            actual = self.current_fresh_docking_odom_pose()
            target = self.pick_lidar_insert_target_odom
            if actual is None or target is None:
                self.fail('PICK_INSERT_FINISH_ODOM_MISSING')
                return
            err, yaw_err = center_error(actual, target)
            if err > 0.025 or abs(yaw_err) > math.radians(2.5):
                self.fail('PICK_INSERT_ODOM_MISMATCH: xy=%.3f yaw=%.1fdeg' %
                          (err, math.degrees(yaw_err)))
                return
            self.active_action = None
            self.goal_handle = None
            self.stop_motion()
            self.emit('PICK_INSERT_CONFIRMED: pallet_depth=%.3fm '
                      'center_inset=%.3fm center_err=%.3fm' % (
                          float(self.virtual_settings['pallet_depth_m']),
                          float(getattr(self, 'pick_lidar_insert_center_depth_m', 0.0)), err))
            self.request_nav_disable()
            self.lift_command_started_at = time.monotonic()
            self.transition('WAIT_LIFT_UP_ARM',
                            'Nav2 DriveOnHeading reached LiDAR entrance + half pallet depth')
            return

        # As soon as Nav2 reaches the source observation viewpoint,
        # immediately turn toward the frozen ACTIVE source.
        if kind == 'nav' and self.state == 'NAV_TO_PICK_STANDOFF':
            self.active_action = None
            self.goal_handle = None
            if view_handoff_ack:
                self.emit('NAV2_PICK_VIEW_ZONE_ACCEPTED: elapsed_s=%.2f '
                          'phase=INITIAL_VIEW; exact Nav2 XY goal not required '
                          'for camera turn and YOLO Lock2' %
                          (time.monotonic()-self.action_started))
            else:
                self.emit('NAV2_PICK_GOAL_REACHED: elapsed_s=%.2f phase=%s' %
                          (time.monotonic()-self.action_started,
                           'LIDAR_STAGE' if self.pick_lidar_stage_active else 'INITIAL_VIEW'))
            if view_handoff_ack and getattr(self, 'pick_view_identity_confirmed', False):
                self.pick_lidar_stage_active = False
                self.stop_motion()
                self.resume_locked_lidar_view()
                return
            predock_face = self.pick_lidar_predock_face_odom
            if self.pick_lidar_stage_active and predock_face is not None:
                self.pick_lidar_predock_face_odom = None
                self.pick_predock_goal_map = None
                self.pick_predock_goal_odom = None
                self.pick_predock_retry_scan_ns = None
                self.pick_lidar_stage_active = False
                self.stop_motion()
                # Compatibility: a legacy pre-dock result must not hand off
                # an old axis. Reacquire the same Pn before physical docking.
                self.pick_lidar_samples = []
                self.pick_lidar_last_scan_ns = int(self.survey_lidar_stamp_ns)
                self.pick_lidar_acquire_started = time.monotonic()
                self.emit('PICK_PRE_DOCK_NAV_DONE: P%d; reacquire same Pn front edges' % (
                    int(self.survey_current['source_id']) + 1))
                self.transition('PICK_LIDAR_ACQUIRE', 'Refresh same Pn after legacy pre-dock')
                return
            if self.pick_lidar_stage_active and getattr(self, 'pick_lidar_view_recovery_used', False):
                self.pick_lidar_stage_active = False
                self.stop_motion()
                self.resume_locked_lidar_view()
                return
            if self.pick_lidar_stage_active:
                self.pick_lidar_stage_active = False
                self.pick_lidar_samples = []
                self.pick_lidar_last_scan_ns = 0
                self.pick_lidar_acquire_started = time.monotonic()
                self.transition('PICK_LIDAR_ACQUIRE',
                                'Nav2 outside LiDAR entrance; reacquire 3 scans')
                return

            self.stop_motion()
            if getattr(self, 'pick_view_identity_confirmed', False):
                self.resume_locked_lidar_view()
            else:
                self.transition('WAIT_TARGET', 'Observation pose reached; identify ACTIVE source')
            return

        # Slow camera-survey Spin is already a single Nav2 action with live YOLO.
        # Do NOT force the velocity mux to STOP and wait 0.65 s after every
        # survey turn.  That pause made the robot visibly stop between survey
        # segments.  Check the measured yaw immediately and keep NAV mode armed
        # so the next action can start on the next Task Manager tick.  A real
        # reversal still naturally crosses zero because Nav2 changes w sign.
        if kind == 'survey_spin' and self.state.startswith('SPIN_'):
            self.active_action = None
            self.goal_handle = None
            if self.survey_spin_goal_yaw_odom is None:
                self.fail('NAV2_SURVEY_SPIN_GOAL_YAW_MISSING')
                return
            pose = self.current_fresh_docking_odom_pose()
            if pose is None:
                # No new motion command. Reuse the existing 3-second
                # NAV2 post-spin TF verification window (not a new threshold).
                self.nav2_verify_kind = 'survey_end_tf'
                self.nav2_verify_next = next_state
                self.nav2_verify_at = time.monotonic()
                self.nav2_verify_deadline = self.nav2_verify_at + 3.0
                self.stop_motion()
                self.emit('NAV2_SURVEY_SPIN_END_WAIT_ODOM_TF: '
                          'Action finished; TF temporarily unavailable')
                self.transition('VERIFY_NAV2_SPIN',
                                'Wait next fresh odom TF; no corrective Spin')
                return
            remaining = wrap(self.survey_spin_goal_yaw_odom - pose[2])
            deg = math.degrees(remaining)
            self.emit('NAV2_SURVEY_SPIN_END: remaining_deg=%+.2f omega_rad_s=%+.4f' %
                      (deg, self.wheel_odom_w if self.wheel_odom_w is not None else 0.0))
            if abs(deg) > 7.0:
                self.fail('NAV2_SPIN_NOT_ACCURATE: %+.2fdeg' % deg)
                return
            # Returning to HOME X is a boundary, unlike continuous camera scanning.
            # Stop the mux and verify fresh stable yaw before advancing.
            if next_state in ('AFTER_SURVEY_RIGHT_POSITION', 'AFTER_SURVEY_LEFT_FULL'):
                self.nav2_verify_kind = None
                self.survey_spin_trim_attempts = 0
                
                # Keep NAV armed so the following Nav2 action can start immediately.
                self.mode_pub.publish(String(data='NAV'))
                self.emit(
                     'NAV2_SURVEY_SPIN_ACCEPT: remaining_deg=%+.2f '
                     '(tolerance=7deg, continue immediately)' % deg
                )
                self.transition(
                     next_state,
                      'Survey sweep accepted <=7deg; no post-stop dwell'
                )
                return
                # Keep the old settled verification for an actual survey-return boundary.
            if next_state == 'AFTER_SURVEY_RETURN':     
                self.stop_motion()
                self.nav2_verify_kind = 'spin'
                self.nav2_verify_next = next_state
                self.nav2_verify_at = time.monotonic() + 0.25
                self.nav2_verify_deadline = time.monotonic() + 3.0
                self.nav2_verify_last_stamp = 0.0
                self.nav2_verify_last_yaw = None
                self.nav2_verify_stable_samples = 0
                self.transition('VERIFY_NAV2_SPIN', 'Survey boundary: stop and verify odom')
                return
                
            self.nav2_verify_kind = None
            self.survey_spin_trim_attempts = 0
            # Keep NAV selected. Re-publishing NAV does not clear the mux's
            # cached Nav2 command, unlike stop_motion() which selected STOP.
            self.mode_pub.publish(String(data='NAV'))
            self.emit('NAV2_SURVEY_SPIN_ACCEPT: remaining_deg=%+.2f '
                      '(tolerance=7deg, no forced stop)' % deg)
            self.transition(next_state,
                            'Survey spin accepted <=7deg; continue without verify dwell')
            return

        # PICK / RETURN / HOME mission spins: no 0.65s dwell or tiny trim.
        # Docking's camera realignment uses a different action state and stays
        # precise. Accept the existing 7-degree survey tolerance for all
        # ordinary mission turn handoffs, using actual IEKF odom yaw.
        if kind == 'spin' and self.state.startswith('SPIN_'):
            self.active_action = None
            self.goal_handle = None
            self.nav2_spin_early_cancel_pending = False
            pose = self.current_fresh_docking_odom_pose()
            if pose is None:
                # Reuse the immediate next-TF pathway; no three-sample
                # settled-yaw gate or second corrective Spin.
                self.nav2_verify_kind = 'survey_end_tf'
                self.nav2_verify_next = next_state
                self.nav2_verify_at = time.monotonic()
                self.nav2_verify_deadline = time.monotonic() + 3.0
                self.nav2_verify_last_stamp = 0.0
                self.nav2_verify_last_yaw = None
                self.nav2_verify_stable_samples = 0
                self.stop_motion()
                self.transition('VERIFY_NAV2_SPIN', 'Wait fresh IEKF yaw only')
                return
            remaining = wrap(self.survey_spin_goal_yaw_odom - pose[2])
            deg = math.degrees(remaining)
            if abs(deg) <= 7.0:
                self.nav2_verify_kind = None
                self.rear_clear_confirmed = False
                self.supervised_maneuver_kind = 'NONE'
                self.emit('NAV2_MISSION_SPIN_ACCEPT: remaining_deg=%+.2f '
                          '(tolerance=7deg; no trim or settle dwell)' % deg)
                self.mode_pub.publish(String(data='NAV'))
                self.transition(next_state, 'Mission Spin accepted by actual IEKF yaw')
            else:
                self.fail('NAV2_SPIN_NOT_ACCURATE: %+.2fdeg' % deg)
            return

        if (kind == 'back' and self.state == 'SECOND_LOCK_BACKOFF' and
                getattr(self, 'pick_view_identity_confirmed', False)):
            self.active_action = None
            self.goal_handle = None
            self.stop_motion()
            self.resume_locked_lidar_view()
            return

        if kind == 'spin' and self.state == 'SECOND_LOCK_REALIGN':
            bearing = self.second_lock_expected_source_bearing()
            self.emit('SECOND_LOCK_SPIN_DONE: elapsed_s=%.2f source_remaining_deg=%s' % (
                time.monotonic() - self.action_started,
                ('%+.1f' % math.degrees(bearing[0])) if bearing is not None else 'UNKNOWN'))
        self.active_action = None
        self.goal_handle = None
        self.rear_clear_confirmed = False
        self.supervised_maneuver_kind = 'NONE'

        self.stop_motion()
        self.transition(next_state)


    def on_start(self, req, resp):
        # The operator START triggers startup. ESP32 lift/session initialization
        # is not a precondition of this service; MIN is a precondition of MOVING.
        if bool(self.params('startup_auto_empty_enabled')):
            if self.state != 'IDLE':
                resp.success = False
                resp.message = 'Already running or fault: ' + self.state
                return resp
            if not bool(self.params('motion_enabled')):
                resp.success = False
                resp.message = 'motion_enabled=false; calibrate first'
                return resp
            if self.startup_phase in ('FAULT', 'LOAD_UNVERIFIED'):
                resp.success = False
                resp.message = 'STARTUP_LIFT_FAULT: ' + self.startup_error
                return resp
            if self.startup_start_requested:
                resp.success = True
                resp.message = 'START already received; startup phase=' + self.startup_phase
                return resp
            self.begin_fresh_mission_session()
            self.startup_start_requested = True
            self.startup_mission_wait_reason = ''
            self.emit('START_ACCEPTED: initialize ESP32 session and lift MIN before survey')
            resp.success = True
            resp.message = 'START_ACCEPTED: homing lift to MIN, then automatic survey'
            return resp
        return self._start_mission_after_lift(req, resp)


    def _start_mission_after_lift(self, req, resp):
        if bool(self.params('startup_auto_empty_enabled')) and self.startup_phase != 'READY':
            resp.success = False
            resp.message = 'STARTUP_LIFT_NOT_READY: ' + self.startup_phase
            return resp
        if self.state != 'IDLE':
            resp.success = False
            resp.message = (
                f'Already running or fault: {self.state}'
            )
            return resp

        if not self.params('motion_enabled'):
            resp.success = False
            resp.message = (
                'motion_enabled=false; calibrate first'
            )
            return resp

        if (not self.warehouse_ready or self.home_map is None or
                self.validated_map_revision < 0 or
                time.monotonic()-self.map_last_seen > self.map_stale_limit_s):
            resp.success=False
            resp.message='VIRTUAL_WAREHOUSE_NOT_READY: '+self.warehouse_reason
            return resp
        if not (self.stock_reviewed or bool(self.params('demo_assume_empty_warehouse_on_boot'))):
            resp.success=False
            resp.message='CONFIRM_PHYSICALLY_EMPTY_A_B_STOCK_FIRST'
            return resp

        if (
            not self.bridge_connected
            or self.bridge_cargo != 'EMPTY'
            or self.bridge_lift_pos != 'BOTTOM_CONFIRMED'
            or not self.bridge_nav_off_ack
        ):
            resp.success = False
            resp.message = 'Initial empty + verified bottom + NAV OFF ACK required'
            return resp

        if not finite_pose(
            self.warehouse.get('observation_pose_home')
        ):
            resp.success = False
            resp.message = (
                'Measure observation_pose_home first'
            )
            return resp

        # Optional per-trip return-to-search positions must be MEASURED,
        # not guessed or derived from an unvalidated pallet layout.
        per_trip = self.warehouse.get('observation_pose_after_delivery', {})
        if not isinstance(per_trip, dict) or any(
                value is not None and not finite_pose(value)
                for value in per_trip.values()):
            resp.success = False
            resp.message = 'Invalid observation_pose_after_delivery'
            return resp

        for name in (
            'A11', 'A21', 'B11', 'B21'
        ):
            slot_cfg = (
                self.warehouse
                .get('slots', {})
                .get(name)
            )

            if (
                not isinstance(slot_cfg, dict)
                or not finite_pose(
                    slot_cfg.get('robot_drop_pose')
                )
            ):
                resp.success = False
                resp.message = (
                    'Measure robot_drop_pose for ' + name
                )
                return resp

        # Physical insertion uses LiDAR opening + 0.30m pallet depth.
        # Pickup is controlled by one-time YOLO lock, LiDAR and Nav2.
        depth = float(self.virtual_settings['pallet_depth_m'])
        width = float(self.virtual_settings['pallet_width_m'])
        inner = float(self.virtual_settings.get('pallet_inner_width_m', width-0.10))
        robot_width = 2.0*float(self.params('body_half_width_m'))
        if not (0.28 <= depth <= 0.35 and
                0.32 <= width <= 0.90 and
                0.25 <= inner <= width-0.045 and
                robot_width+0.040 <= inner):
            resp.success = False
            resp.message = 'INVALID_LIDAR_PALLET_INSERT_GEOMETRY'
            return resp

        backout = float(
            self.params('backout_distance_m')
        )
        pick_backout = float(self.params('pickup_backout_distance_m'))
        if not 0.12 <= pick_backout <= 1.20:
            resp.success = False
            resp.message = 'pickup_backout_distance_m must be in [0.12,1.20]m'
            return resp

        if not (
            0.12 <= backout <= 0.70
        ):
            resp.success = False
            resp.message = (
                'Measure backout_distance_m first'
            )
            return resp

        p = self.current_map_pose()

        if p is None:
            resp.success = False
            resp.message = (
                'map->base_link TF unavailable'
            )
            return resp

        if (math.hypot(p[0]-self.home_map[0], p[1]-self.home_map[1]) > 0.08 or
            abs(wrap(p[2]-self.home_map[2])) > math.radians(5)):
            resp.success = False
            resp.message = 'ROBOT_MOVED_SINCE_SESSION_HOME'
            return resp

        self.survey_acc = None
        self.survey_items = []
        self.survey_current = None
        self.survey_started_at = 0.0
        self.survey_frame_stamp = None
        self.survey_pick_goods = None
        self.survey_stage_odom_start = None
        self.survey_stage_distance_m = 0.0
        self.survey_stage_started = 0.0
        self.search_steps_completed = 0
        self.search_round = 0
        self.source_search_exhausted = False
        self.search_phase = 'RESET'
        self.search_center_started = 0.0
        self.explore_steps = 0
        self.explore_frontier_history = []
        self.explore_map_coverage_before = None
        self.explore_map_wait_started = 0.0
        self.explore_cancel_pending = False
        self.explore_cancel_sent_at = 0.0
        self.precision_spin_goal_yaw = None
        self.precision_spin_next_state = None
        self.precision_spin_label = None
        self.survey_direct_home_yaw = None
        self.precision_home_sweep_origin_yaw = None
        self.rotation_clearance_ok = False
        self.home_sweep_finished = False
        self.home_sweep_seen = {'LEFT': False, 'RIGHT': False}

        self.seen_pixel = None

        self.goods = None
        self.slot = None
        self.carrying = False
        self.mission = MissionProgress()
        self.emit('MISSION_INVENTORY_PENDING: required=survey slots=%d' % len(self.occupied))

        self.transition(
            'WAIT_NAV_SEARCH',
            'Waiting for ESP32 NAV enable ACK'
        )

        resp.success = True
        self.request_nav_enable()
        resp.message = (
            'Mission started; NAV enable requested through existing bridge'
        )

        return resp


    def on_stop(self, req, resp):
        self.startup_start_requested = False
        self.startup_phase = 'FAULT'
        self.startup_error = 'OPERATOR_STOP'
        self.fail('OPERATOR_STOP')

        resp.success = True
        resp.message = (
            'Task STOP requested; verify physical stop'
        )

        return resp


    def on_confirm_pick(self, req, resp):
        if self.state != 'WAIT_PICK_CONFIRM':
            resp.success = False
            resp.message = (
                'Not ready for pickup confirmation'
            )
            return resp

        if not self.set_survey_source_status('PICKED',('ACTIVE',)):
            resp.success = False
            resp.message = 'Frozen source pallet state invalid'
            return resp

        self.carrying = True

        # Lock2 selected the destination for this source. Do not choose a
        # different slot after lifting: only drop confirmation marks it occupied.
        if (self.slot not in SLOT_ORDER.get(self.goods, ()) or
                self.occupied.get(self.slot, False)):
            self.fail(
                'Selected storage slot unavailable: goods=%s slot=%s' % (self.goods, self.slot)
            )

            resp.success = False
            resp.message = 'Selected storage slot unavailable'

        else:
            self.transition(
                'WAIT_PICK_REAR_AND_NAV',
                f'Picked {self.goods}; straight reverse then goal-directed IEKF turn; destination={self.slot}'
            )

            self.try_start_straight_exit()
            resp.success = self.state != 'FAULT'
            resp.message = (
                'Pickup confirmed; enable NAV'
            )

        return resp


    def on_confirm_drop(self, req, resp):
        if self.state != 'WAIT_DROP_CONFIRM':
            resp.success = False
            resp.message = (
                'Not ready for drop confirmation'
            )
            return resp

        if (self.slot not in self.occupied or self.occupied[self.slot]
                or self.mission.complete
                or self.slot in self.mission.slots_recorded):
            self.fail('Drop slot missing, duplicate or mission already complete')
            resp.success = False
            resp.message = 'Invalid drop slot'
            return resp

        source_item=(self._survey_item_by_id(self.survey_current.get('source_id'))
                     if isinstance(self.survey_current,dict) else None)
        if source_item is None or source_item.get('status') != 'PICKED':
            self.fail('Frozen source pallet not PICKED before drop bookkeeping')
            resp.success = False
            resp.message = 'Frozen source pallet delivery state invalid'
            return resp

        # Session occupancy is updated before counting this successful drop.
        self.occupied[self.slot] = True
        try:
            # Session-only occupancy; do not reuse old slot assignments after reboot.
            destination = self.mission.record_successful_drop(self.slot)
        except (OSError, ValueError) as exc:
            self.occupied[self.slot] = False
            self.fail('Session drop bookkeeping failed: ' + str(exc))
            resp.success = False
            resp.message = 'Session drop bookkeeping failed'
            return resp

        # Mission counter and occupied slot are committed; this same frozen
        # source pallet is now permanently excluded from future PICK targets.
        source_item['status']='DELIVERED'
        self.survey_current['status']='DELIVERED'
        self.emit('SOURCE_PALLET_STATUS: P%d PICKED->DELIVERED' %
                  (int(source_item['source_id'])+1))

        self.carrying = False
        self.rear_clear_confirmed = False
        # The next observation is built from the live pose after the pivot.
        # Do not query map/prepare a redundant preview before the exit.
        self.next_source_preview = None
        self.transition(
            'WAIT_REAR_AND_NAV',
            f'Delivery {self.mission.delivered}/'
            f'{self.mission.required_deliveries} complete; '
            f'after straight reverse and half-turn continue to {destination}'
        )
        self.try_start_straight_exit()
        resp.success = self.state != 'FAULT'
        resp.message = (
            f'{self.slot} occupied in this session; '
            f'delivered={self.mission.delivered}/'
            f'{self.mission.required_deliveries}'
        )

        return resp


    def on_confirm_stock(self, req, resp):
        if self.state != 'IDLE':
            resp.success = False
            resp.message = (
                'Review only permitted at IDLE'
            )
        else:
            self.stock_reviewed = True
            resp.success = True
            resp.message = (
                'Physical A/B zones confirmed empty for THIS session'
            )

        return resp


    def on_confirm_rear_clear(self, req, resp):
        # Operator at the robot checks the full swept area in person.
        # Each service call permits ONE specified maneuver for <=35 seconds;
        # no automatic permission for the following spin or backup.
        allowed = {
            'WAIT_PICK_REAR_AND_NAV': 'REVERSE',
            'WAIT_PICK_SPIN_CLEAR': 'SPIN',
            'WAIT_REAR_AND_NAV': 'REVERSE',
            'WAIT_DROP_SPIN_CLEAR': 'SPIN',
            'WAIT_HOME_SWEEP_LEFT_CLEAR': 'SPIN',
            'WAIT_HOME_SWEEP_RIGHT_CLEAR': 'SPIN',
            'WAIT_HOME_SWEEP_CENTER_CLEAR': 'SPIN',
        }
        kind = allowed.get(self.state)
        if kind is None:
            resp.success = False
            resp.message = 'Not awaiting supervised reverse/turn confirmation'
            return resp
        if not bool(self.params('require_rear_clearance_confirmation')):
            resp.success = False
            resp.message = 'Operator confirmation interlock disabled'
            return resp
        self.rear_clear_confirmed = True
        self.rear_clear_checked_at = time.monotonic()
        self.supervised_maneuver_kind = kind
        resp.success = True
        resp.message = f'{kind} area confirmed for ONE next maneuver, max 35s'
        self.emit(f'SUPERVISED_{kind}: operator confirmed physical swept area')
        return resp


    def request_nav_disable(self):
        if self.bridge_nav_off_cli.service_is_ready():
            self.bridge_nav_off_cli.call_async(
                SetBool.Request(data=False)
            )


    def try_start_straight_exit(self):
        """Dispatch once on the first coherent BASE/NAV acknowledgement.

        Lift/cargo confirmation is owned by BaseIO. The link and IEKF checks
        already used by the reverse controller remain in effect.
        """
        pickup = self.state == 'WAIT_PICK_REAR_AND_NAV'
        if not pickup and self.state != 'WAIT_REAR_AND_NAV':
            return
        expected = ('CARRY', 'TOP_CONFIRMED') if pickup else ('EMPTY', 'BOTTOM_CONFIRMED')
        if (self.bridge_cargo, self.bridge_lift_pos) != expected:
            if pickup and time.monotonic()-self.lift_command_started_at > 3.0:
                self.fail('Missing synchronized CARRY/TOP status')
            return
        # Request NAV as soon as the BASE cargo/limit state is coherent;
        # do not serialize the handshake behind an unrelated odom lookup.
        # Actual reverse still requires the existing motion permission.
        if not self.nav_ready:
            if self.bridge_nav_off_ack:
                self.request_nav_enable()
            return
        if not self.demo_retrace_permitted():
            return
        distance = float(self.params('pickup_backout_distance_m' if pickup else 'backout_distance_m'))
        if not 0.12 <= distance <= (1.20 if pickup else 0.70):
            self.fail('Backout distance not calibrated')
            return
        self.begin_demo_retrace(distance, 'BACK_OUT_PICK' if pickup else 'BACK_OUT')

    def continue_session_after_drop(self):
        """Choose the next surveyed source; HOME only after the final drop."""
        # Called after the scheduled half-turn; use the live pose for Nav2.
        self.goods = None
        self.survey_current = None
        self.survey_pick_goods = None
        self.raw_pallet_detections = None
        self.raw_pallet_stamp = None
        self.raw_pallet_received_at = 0.0
        if not self.mission.complete:
            self.slot = None  # the next survey source selects its own destination
            self.emit('SURVEY_REUSE_FROZEN: delivered=%d total_sources=%d' % (
                self.mission.delivered, len(self.survey_items)))
            self.select_next_frozen_source()
        else:
            if self.home_map is None:
                self.fail('HOME_POSE_MISSING_AFTER_DELIVERY')
                return
            self.transition('RETURN_HOME', 'All surveyed sources delivered; return HOME once')
            self.send_action('nav', self.make_goal(self.home_map), 'AFTER_RETURN_HOME')

    def finish_session_at_home(self, now):
        if not self.mission.complete or not self.search_verify_home():
            self.fail('RETURN_HOME_POSITION_OR_INVENTORY_INVALID')
            return
        self.source_search_exhausted = True
        self.stop_motion()
        self.request_nav_disable()
        self.finish_started_at = now
        self.transition('WAIT_HOME_NAV_OFF', 'Session complete; wait NAV OFF ACK')


    def lock2_image_odom(self, candidate, moving):
        if not moving:
            return self.current_fresh_docking_odom_pose()
        # In motion do not attach a delayed image bearing to the latest pose.
        try:
            stamp = candidate['stamp']
            return self.dock_trial_odom_at_scan(int(stamp['sec'])*1000000000+int(stamp['nanosec']))
        except (TypeError, ValueError, KeyError, OverflowError):
            return None

    def confirm_active_lock2(self, candidate, moving=False):
        # Lock2 verifies the already-selected source/goods; never
        # silently change the destination chosen at survey.
        if (self.slot not in SLOT_ORDER.get(self.survey_pick_goods, ()) or
                self.occupied.get(self.slot, False)):
            self.fail('NO_FREE_STORAGE_SLOT_FOR_'+str(self.survey_pick_goods))
            return False
        self.goods = self.survey_pick_goods
        origin = self.lock2_image_odom(candidate, moving)
        if origin is None:
            self.reason = 'WAIT_ODOM_TO_FREEZE_LOCK2_BEARING'
            return False
        # Freeze one P1 identity; camera keeps guiding LiDAR
        # rays while P1 remains visible and is not on-axis.
        self.pick_view_identity_confirmed = True
        self.emit('PICK_STORAGE_CONFIRMED: P%d goods=%s slot=%s' % (
            int(self.survey_current['source_id'])+1, self.goods, self.slot))
        self.pick_lock2_bearing_odom = wrap(
            origin[2] + float(candidate['observed_bearing_rad']))
        distance = float(candidate['expected_distance_m'])
        self.pick_lock2_anchor_odom = (origin[0]+distance*math.cos(self.pick_lock2_bearing_odom),
                                       origin[1]+distance*math.sin(self.pick_lock2_bearing_odom))
        self.pick_lidar_face_odom = None
        self.pick_lidar_rear_depth_m = None
        self.pick_lidar_samples = []
        self.pick_lidar_last_scan_ns = int(getattr(self, 'survey_lidar_stamp_ns', 0)) if moving else 0
        self.pick_lidar_stage_count = 0
        self.pick_lidar_align_count = 0
        self.pick_dock_anchor_odom = None
        self.pick_locked_front_legs_map = None
        self.pick_locked_front_legs_odom = None
        self.pick_locked_front_leg_source_id = None
        self.pick_dock_goal_odom = None
        self.pick_dock_corridor_odom = None
        self.pick_dock_front_face_odom = None
        self.pick_dock_front_scan_ns = 0
        self.pick_dock_front_observed_at = 0.0
        self.pick_dock_rear_inner_axis_odom = None
        self.pick_dock_rear_scan_ns = 0
        self.pick_dock_rear_gate_pose = None
        self.pick_dock_rear_gate_ns = 0
        self.pick_dock_gate_action_start_ns = 0
        self.pick_dock_last_scan_ns = 0
        self.pick_dock_last_pose_at = 0.0
        self.pick_dock_last_measurement_at = 0.0
        self.pick_dock_rear_last_diag_at = 0.0
        self.pick_dock_rear_seen_count = 0
        self.pick_dock_rear_mid_odom = None
        self.pick_dock_rear_observed_at = 0.0
        self.pick_dock_track_reason = 'WAIT_START'
        self.pick_dock_phase = 'IDLE'
        self.pick_camera_last_assist = 'NOT_VISIBLE'
        self.pick_dock_source_id = None
        self.pick_dock_last_diag_at = 0.0
        self.pick_lidar_stage_active = False
        self.pick_lidar_predock_face_odom = None
        self.pick_lidar_acquire_started = time.monotonic()
        self.confirm_storage_destination()
        self.emit('SECOND_LOCK_CONFIRMED: P%d goods=%s frames=%d YOLO_IDENTITY_ONLY=1 moving=%d' % (
            int(self.survey_current['source_id'])+1, self.goods, self.seen_count, int(moving)))
        if not moving:
            self.stop_motion()
            self.transition('PICK_LIDAR_ACQUIRE',
                            'ACTIVE source frozen; YOLO+LiDAR on P%d entrance' % (int(self.survey_current['source_id'])+1))
        return True

    def track_active_lock2(self, now, moving=False):
        if self.pick_view_identity_confirmed:
            return True
        self.emit_second_lock_yolo_diag()
        if moving:
            stamp = getattr(self,'raw_pallet_stamp',None)
            try:
                ns = int(stamp['sec'])*1000000000+int(stamp['nanosec'])
                robot_map = self.current_locked_source_map_pose_at(ns)
            except (TypeError, ValueError, KeyError, OverflowError):
                return False
            if robot_map is None:
                return False  # optional early lock; normal stationary branch remains available
            candidate = self.second_lock_camera_candidate(require_complete=False, robot_map=robot_map)
        else:
            candidate = self.second_lock_camera_candidate(require_complete=False)
        frames_required = int(self.params('pick_identity_confirm_frames'))
        if candidate is not None and candidate.get('complete'):
            # Distinct frames, same existing continuity check and identity policy.
            stamp = candidate['stamp']
            coords = candidate['center_px']
            if stamp != self.seen_stamp:
                continuous = (self.seen_pixel is not None and
                    math.hypot(coords[0]-self.seen_pixel[0],coords[1]-self.seen_pixel[1]) <=
                    float(self.params('search_track_tolerance_px')))
                self.seen_count = self.seen_count + 1 if continuous else 1
                self.seen_stamp = stamp
                self.seen_pixel = coords
            self.reason = 'ACTIVE_IDENTITY_TRACK: P%d goods=%s frames=%d/%d' % (
                int(self.survey_current['source_id'])+1, self.survey_pick_goods,
                self.seen_count, frames_required)
            if self.seen_count >= frames_required:
                return self.confirm_active_lock2(candidate, moving)
        else:
            self.seen_count = 0
            self.seen_stamp = None
            self.seen_pixel = None
            self.reason = ('ACTIVE_IDENTITY_INCOMPLETE' if candidate is not None
                           else 'WAIT_ACTIVE_SOURCE_IDENTITY')
        if not moving and now-self.search_observe_started >= float(self.params('pick_view_observe_timeout_s')):
            self.emit_second_lock_yolo_diag(force=True)
            self.recover_second_lock_view(candidate, now)
        return False


    def tick(self):
        now = time.monotonic()
        self.virtual_warehouse_tick(now)
        self.startup_lift_tick(now)
        self.record_retrace_odom()
        # Focus is only a selection hint; lock uses fresh raw YOLO observations.
        focus=(self.survey_pick_goods if self.survey_current is not None
               and not self.carrying else '')
        self.vision_focus_pub.publish(String(data=focus))
        self.publish_warehouse_markers()
        # Never publish NAV/DOCK mode after the operator disables motion.
        if (self.state not in ('IDLE', 'FAULT', 'COMPLETE')
                and not bool(self.params('motion_enabled'))):
            self.fail('MOTION_DISABLED: operator lock restored')
            return

        # NAV / DOCK / STOP chi mot bo dieu khien
        # On observation-view handoff, keep Mux in STOP until Nav2 acknowledges
        # cancellation. Never run a Spin concurrently with NavigateToPose.
        if (self.state == 'NAV_TO_PICK_STANDOFF' and
                self.nav_view_cancel_pending):
            mode = 'STOP'
        elif (self.state == 'NAV_TO_PICK_STANDOFF' and self.pick_lidar_stage_active and
              self.pick_lidar_predock_face_odom is not None):
            mode = 'NAV' if self.active_action == 'nav' else 'STOP'
        elif self.state == 'PICK_LIDAR_DOCK_INSIDE':
            mode = 'DOCK_NAV2'
        elif self.state in ('SPIN_SURVEY_RIGHT', 'SPIN_SURVEY_LEFT',
                                 'SPIN_PICK_LEFT', 'SPIN_RETURN',
                                 'SPIN_HOME_SWEEP_LEFT', 'SPIN_HOME_SWEEP_RIGHT',
                                 'SPIN_HOME_SWEEP_CENTER', 'SPIN_EXPLORE_SCAN'):
            mode = 'DOCK'
        elif self.state == 'DOCK_SLOT':
            mode = 'DOCK'
        elif self.state == 'NAV_SLOT':
            mode = ('NAV' if self.active_action == 'nav' and
                    not getattr(self, 'storage_cancel_for_backoff', False) else 'STOP')
        elif self.state in ('BACK_OUT_PICK','BACK_OUT',
                             'AFTER_PICK_RETRACE','AFTER_DROP_RETRACE'):
            mode = 'DOCK'

        elif (
            self.state.startswith('SPIN_')
            or self.state in (
                'NAV_TO_PICK_STANDOFF',
                'NAV_SLOT',
                'RETURN_OBSERVATION',
                'RETURN_HOME',
                'SECOND_LOCK_REALIGN',
                'SECOND_LOCK_BACKOFF',
                'PICK_LIDAR_ALIGN',
                'PICK_NAV2_INSERT',
            )
        ):
            mode = 'NAV'

        else:
            mode = 'STOP'

        self.mode_pub.publish(
            String(data=mode)
        )
        kind = 'NONE'
        active_supervised = {
            'BACK_OUT_PICK': 'REVERSE',
            'BACK_OUT': 'REVERSE',
            'SPIN_PICK_LEFT': 'SPIN',
            'SPIN_RETURN': 'SPIN',
            'SPIN_HOME_SWEEP_LEFT': 'SPIN',
            'SPIN_HOME_SWEEP_RIGHT': 'SPIN',
            'SPIN_HOME_SWEEP_CENTER': 'SPIN',
            'SPIN_EXPLORE_SCAN': 'SPIN',
        }
        expected_kind = active_supervised.get(self.state)
        # The active state is the already-authorized maneuver. Publish its
        # type for the velocity pipeline, not a second expiring permission.
        # Entry handlers check authorization before dispatch; the motion
        # controller checks actual link/odom health while following the route.
        if expected_kind:
            kind = expected_kind
        elif self.state.startswith('SPIN_SURVEY_') and self.nav_ready and not self.carrying:
            kind = 'SPIN'
        self.supervised_pub.publish(String(data=kind))

        if self.state not in (
            'BACK_OUT_PICK', 'BACK_OUT', 'DOCK_SLOT',
            'SPIN_SURVEY_RIGHT', 'SPIN_SURVEY_LEFT', 'SPIN_PICK_LEFT',
            'SPIN_RETURN', 'SPIN_HOME_SWEEP_LEFT',
            'SPIN_HOME_SWEEP_RIGHT', 'SPIN_HOME_SWEEP_CENTER',
            'SPIN_EXPLORE_SCAN'
        ):
            self.publish_dock(0.0, 0.0)

        # Survey turns use fresh IEKF yaw to finish within 0.8% target.
        # LiDAR, SLAM, camera stay active; missing side/rear scan never gates yaw.
        if self.state in ('SPIN_SURVEY_RIGHT', 'SPIN_SURVEY_LEFT'):
            self.direct_survey_turn_tick(now)
            return
        if self.state.startswith('SPIN_'):
            if not self.check_motion_health(docking=False):
                return
        if self.state == 'SPIN_PICK_LEFT':
            self.pick_direct_spin_tick()
            return
        if self.state in ('SPIN_RETURN', 'SPIN_HOME_SWEEP_LEFT',
                          'SPIN_HOME_SWEEP_RIGHT', 'SPIN_HOME_SWEEP_CENTER',
                          'SPIN_EXPLORE_SCAN'):
            self.precision_spin_tick(now)
            return

        # End a broad mission turn early if IEKF is already near its target.
        # The action-result callback performs the actual handoff after ACK.
        if self.mission_spin_early_accept_tick():
            return

        if self.state == 'VERIFY_NAV2_SPIN':
            self.nav2_survey_verify_tick()
            return

        # ---------- ONE IEKF-closed-loop survey RIGHT -> HOME 0 ----------
        if self.state == 'WAIT_NAV_SEARCH' and self.nav_ready:
            # Initialize the capture once. A turn request can return without
            # changing state while the motion controller is awaiting its pose.
            # On the next tick retry dispatch, preserving the same accumulator.
            if self.search_phase != 'RECORD_RIGHT' or self.survey_acc is None:
                # Scan for the road axis opportunistically, never hold the survey
                # rotation waiting for five LiDAR fits or an odom/TF sample.
                if not self.survey_road_axis_ready:
                    self.survey_capture_road_axis()
                    if not self.survey_road_axis_ready and self.home_map is not None:
                        self.survey_road_yaw_map = float(self.home_map[2])
                self.survey_current = None
                self.survey_pick_goods = None
                self.goods = None
                # Record the configured right sector in one accumulator.
                self.search_reset_accumulator()
                self.search_phase = 'RECORD_RIGHT'
                self.emit('SURVEY_ONCE_CAPTURE_BEGIN: HOME 0deg -> -%.1fdeg; YOLO+LiDAR RECORD' % float(self.params('survey_right_deg')))
            self.search_heading(-float(self.params('survey_right_deg')), 'AFTER_SURVEY_RIGHT_POSITION', 'SURVEY_RIGHT')

        elif self.state == 'AFTER_SURVEY_RIGHT_POSITION':
            # Keep the SAME accumulated sources and laser frames; do not reset.
            self.search_phase = 'RECORD_LEFT'
            self.emit('SURVEY_ONCE_CAPTURE_CONTINUE: return to original heading; YOLO+LiDAR RECORD')
            self.search_heading(0.0, 'AFTER_SURVEY_LEFT_FULL', 'SURVEY_LEFT')

        elif self.state == 'AFTER_SURVEY_LEFT_FULL':
            # Keep observations at the returned HOME-facing boundary.
            self.search_phase = 'LEFT_END_OBSERVE'
            self.search_center_started = now
            self.transition('SEARCH_LEFT_BOUNDARY_OBSERVE',
                            'Timed survey complete; finish boundary frames')

        elif self.state == 'SEARCH_LEFT_BOUNDARY_OBSERVE':
            if now-self.search_center_started >= min(0.25, float(self.params('initial_pick_observe_s'))):
                self.freeze_source_inventory()

        elif self.state == 'AFTER_SEARCH_FINAL_RETURN':
            if not self.search_verify_home():
                self.fail('SEARCH_FINAL_HOME_POSE_NOT_RESTORED')
                return
            if not self.source_search_exhausted:
                self.fail('SURVEY_ONCE_EMPTY_FINISH_NOT_AUTHORIZED')
                return
            self.finish_session_at_home(now)

        elif self.state == 'SURVEY_STAGE_NEXT':
            self.prepare_next_survey_target()

        elif self.state == 'NAV_TO_PICK_STANDOFF':
            if self.pick_lidar_stage_active and self.pick_lidar_predock_face_odom is not None and self.active_action is None:
                self.retry_pick_predock_nav()
            elif self.active_action == 'nav' and not self.nav_view_cancel_pending:
                self.observe_active_source_during_nav(now)


        # ---------- Chon pallet ----------
        elif self.state == 'SECOND_LOCK_BACKOFF':
            self.second_lock_backoff_tick()
            return

        elif self.state == 'SECOND_LOCK_REALIGN':
            self.second_lock_realign_tick()
            return

        elif self.state == 'WAIT_TARGET':
            self.publish_dock(0.0, 0.0)
            if self.pick_view_identity_confirmed:
                self.resume_locked_lidar_view()
            else:
                self.track_active_lock2(now)

        elif self.state == 'PICK_LIDAR_ACQUIRE':
            self.pick_lidar_acquire_tick()
        elif self.state == 'PICK_LIDAR_DOCK_INSIDE':
            # OpenNav alone owns Mux DOCK_NAV2 for the physical insertion.
            # OpenNav/ScanGuard own target freshness and live collision handling.
            # A transient historical scan TF miss must not abort their action.
            if self.check_motion_health(docking=False):
                self.dock_trial_publish_tracked_pose()

        elif self.state in ('BACK_OUT_PICK', 'BACK_OUT'):
            self.demo_retrace_tick()

        # ---------- Storage: Nav2 owns staging and precise final pose ----------
        elif self.state == 'NAV_SLOT':
            self.storage_staging_tick()
        elif self.state == 'DOCK_SLOT':
            self.dock_slot_tick()

        elif self.state in ('WAIT_PICK_REAR_AND_NAV', 'WAIT_REAR_AND_NAV'):
            self.try_start_straight_exit()

        elif self.state == 'AFTER_PICK_RETRACE':
            self.begin_pick_transport()

        elif self.state == 'AFTER_DROP_RETRACE':
            self.begin_route_exit_spin(False)

        elif self.state == 'AFTER_PICK_LEFT':
            self.nav_to_slot()

        elif self.state == 'AFTER_TURN':
            self.continue_session_after_drop()

        if self.state == 'AFTER_RETURN_HOME':
            self.finish_session_at_home(now)

        if self.state == 'WAIT_HOME_NAV_OFF':
            if self.bridge_nav_off_ack and not self.nav_ready:
                if not self.mission.complete or not self.search_verify_home():
                    self.fail('MISSION_COMPLETE_REJECTED: HOME or inventory incomplete')
                    return
                self.stop_motion()
                self.transition('COMPLETE', 'All surveyed sources delivered; HOME; NAV OFF')
            elif now - self.finish_started_at > 5.0:
                self.fail('HOME NAV OFF ACK timeout')

        if (self.state in ('WAIT_LIFT_UP_ARM', 'WAIT_LIFT_DOWN_ARM')
                and now - self.lift_command_started_at > 5.0):
            self.fail('NAV OFF ACK or cargo/limit confirmation timeout before lift')

        # ---------- Automatic lift ARM only after NAV OFF acknowledgement ----------
        if (
            self.state in ('WAIT_LIFT_UP_ARM', 'WAIT_LIFT_DOWN_ARM')
            and self.bridge_nav_off_ack and not self.nav_ready
            and bool(self.params('motion_enabled'))
        ):
            self.on_lift_step(None, Trigger.Response())

        if (self.nav_enable_requested and not self.nav_ready and
                now - self.nav_enable_requested_at > 5.0 and
                self.state != 'FAULT'):
            self.fail('NAV enable ACK timeout')

        # Nav2 journey timeout is disabled when nav_timeout_s <= 0.
        # Preserve action aborts for genuine planner/controller/TF errors.
        nav_timeout_s = float(self.params('nav_timeout_s'))
        if (
            self.active_action
            and self.state not in ('NAV_SLOT', 'DOCK_SLOT')
            and nav_timeout_s > 0.0
            and now - self.action_started > nav_timeout_s
        ):
            self.fail('Nav2 action timeout')

        # ---------- Theo doi ESP32 khi robot dang chay ----------
        nav_states = (
            'NAV_TO_PICK_STANDOFF',
            'PICK_LIDAR_ALIGN',
            'PICK_LIDAR_DIRECT_STAGE',
            'PICK_NAV2_INSERT',
            'NAV_SLOT',
            'DOCK_SLOT',
            'BACK_OUT',
            'BACK_OUT_PICK',
            'RETURN_OBSERVATION',
            'RETURN_HOME'
        )

        if (
            self.state in nav_states
            or self.state.startswith('SPIN_')
        ):
            self.check_motion_health()

        # ---------- Lift timeout ----------
        if (
            self.state in (
                'LIFT_UP_ARMING', 'LIFT_DOWN_ARMING',
                'LIFT_UP_ACTIVE', 'LIFT_DOWN_ACTIVE',
                'WAIT_CARRY_ACK', 'WAIT_SETDOWN_ACK'
            )
            and self.lift_request_pending
            and now - self.lift_command_started_at > (
                9.2 if self.state.endswith('_ACTIVE') else 3.0
            )
        ):
            self.fail(
                'Lift telemetry timeout'
            )

        # ---------- Mat bridge ----------
        if (
            now - self.status_time > 2.0
            and self.state not in (
                'IDLE',
                'FAULT'
            )
        ):
            self.fail(
                'Bridge status missing'
            )

        # ---------- Publish trang thai ----------
        last_pub = getattr(
            self,
            '_last_status_pub',
            0.0
        )

        if now - last_pub > 0.5:
            self._last_status_pub = now

            status = {
                'state': self.state,
                'reason': self.reason,
                'warehouse_mode': 'session_virtual_home_y_plus_backoff',
                'warehouse_reset_count': self.warehouse_reset_count,
                'warehouse_x_gap_m': self.virtual_settings.get('warehouse_x_gap_m'),
                'warehouse_b_y_offset_m': 0.0,
                'warehouse_b_x_offset_m': (float(self.virtual_settings['pallet_width_m'])
                                           + float(self.virtual_settings['warehouse_x_gap_m'])),
                'warehouse_layout_axes': 'home_y_plus',
                'pallet_size_m': [self.virtual_settings.get('pallet_width_m'),
                                  self.virtual_settings.get('pallet_depth_m')],
                'warehouse_markers_topic': '/robot_task/virtual_warehouse_markers',
                'warehouse_ready': self.warehouse_ready,
                'warehouse_layout_verified': self.warehouse_layout_verified,
                'warehouse_explore_steps': self.explore_steps,
                'warehouse_goal_guided_explore': bool(self.params('warehouse_goal_guided_explore')),
                'warehouse_use_known_free_demo': bool(self.params('warehouse_use_known_free_demo')),
                'supervised_maneuver': self.supervised_maneuver_kind,
                'calculated_rotation_radius_m': round(self.rotation_swept_radius_m(), 3),
                'pick_target_policy': ('DOCKABLE_PALLET_NAV_STAGING'
                                       if self.goods and not self.carrying
                                       else 'NORMAL_OBSTACLE'),
                'warehouse_target_x_home_m': 0.0,
                'warehouse_target_y_home_m': self.virtual_settings.get('preferred_y_m'),
                'survey_count': len(self.survey_items),
                'pick_dock_locked_source_id': self.pick_dock_source_id,
                'pick_front_leg_source_id': self.pick_locked_front_leg_source_id,
                'pick_front_leg_pair_map': (
                    [list(p) for p in self.pick_locked_front_legs_map]
                    if self.pick_locked_front_legs_map is not None else None),
                'pick_dock_track_reason': self.pick_dock_track_reason,
                'pick_dock_odom_progress': (
                    pallet_docking_odom_metrics(
                        self.pick_dock_begin_odom,
                        self.current_fresh_docking_odom_pose(),
                        self.pick_dock_goal_odom)
                    if self.state == 'PICK_LIDAR_DOCK_INSIDE' else None),
                'pick_dock_pose_age_s': (round(now-self.pick_dock_last_pose_at, 2)
                                         if self.pick_dock_last_pose_at else None),
                'pick_dock_last_lidar_match_age_s': (
                    round(now-self.pick_dock_last_measurement_at, 2)
                    if self.pick_dock_last_measurement_at else None),
                'survey_frames': self.survey_acc.frames if self.survey_acc else 0,
                'survey_pending_pallets': sum(p.get('status') == 'PENDING' for p in self.survey_items),
                'survey_pick_order': [{'source_id':p.get('source_id'),
                                       'goods':p['label'],
                                       'status':p.get('status','UNKNOWN'),
                                       'x_home_m':p['projection']['x_home_m'] if p['projection'] else None}
                                      for p in self.survey_items],
                'nav_speed_profile': self.nav_speed_profile,
                'nav_speed_limit_mps': round(self.nav_speed_limit_mps,3),
                'survey_current_pick': (self.mission.delivered+1 if self.survey_items and not self.mission.complete and self.mission.delivered < len(self.survey_items) else None),
                'warehouse_shift_towards_home_m': self.warehouse_shift_towards_home_m,
                'warehouse_proposed_slots_map': {
                    k: [round(v,3) for v in value['map_pose']]
                    for k,value in self.proposed_slots.items()
                },
                'warehouse_reason': self.warehouse_reason,
                'session_home_map': (list(self.home_map) if self.home_map else None),
                'wall_gap_m': self.virtual_settings.get('wall_gap_m'),
                'virtual_slots_map': {
                    k: [round(v,3) for v in value['map_pose']]
                    for k,value in self.virtual_slots.items()
                } if self.warehouse_ready else {},
                'stock_physically_confirmed': self.stock_reviewed,
                'stock_assumed_empty_by_demo_config': (
                    bool(self.params('demo_assume_empty_warehouse_on_boot'))
                    and not self.stock_reviewed),
                'goods': self.goods,
                'slot': self.slot,
                'carrying': self.carrying,
                'occupied': self.occupied,
                'nav_enabled': self.nav_ready,
                'bridge_connected': self.bridge_connected,
                'vision_authorized': bool(
                    self.goods is not None and
                    self.goods == self.survey_pick_goods and
                    isinstance(self.survey_current, dict) and
                    self.survey_current.get('status') == 'ACTIVE'),
                'pick_predock_axis_active': bool(self.state == 'NAV_TO_PICK_STANDOFF' and
                    self.pick_lidar_stage_active and self.pick_lidar_predock_face_odom is not None),
                'pickup_lidar_phase': self.state in
                    ('PICK_LIDAR_ACQUIRE','PICK_LIDAR_ALIGN',
                     'PICK_LIDAR_DIRECT_STAGE',
                     'PICK_LIDAR_DOCK_INSIDE','PICK_NAV2_INSERT'),
                'delivered_count': self.mission.delivered,
                'required_deliveries': self.mission.required_deliveries,
                'mission_finish_on_empty_scan': bool(self.params('mission_finish_on_empty_scan')),
                'source_search_exhausted': self.source_search_exhausted,
                'survey_once_frozen': bool(self.survey_items),
                'survey_once_phase': self.search_phase,
                'mission_sources_finished': (self.mission.complete or self.source_search_exhausted),
                'startup_lift_phase': self.startup_phase,
                'startup_start_received': self.startup_start_requested,
                'startup_mission_wait_reason': self.startup_mission_wait_reason,
                'startup_ready': (
                    self.startup_phase == 'READY' and self.bridge_connected
                    and self.bridge_error in ('NONE', '')
                    and 0 <= self.bridge_base_age_ms < 1500
                    and now - self.status_time < 2.0),
                'startup_lift_error': self.startup_error,
                'next_return_destination': (
                    self.mission.return_destination
                    if self.mission.delivered else None
                ),
                'home_reached': self.state == 'COMPLETE',
                'home_sweep_finished': self.home_sweep_finished,
                'home_sweep_left_detected': self.home_sweep_seen['LEFT'],
                'home_sweep_right_detected': self.home_sweep_seen['RIGHT'],
                'front_lidar_body_ignored_count':
                    self.front_lidar_diagnostic.get('body_hits_ignored_count'),
            }

            self.status_pub.publish(
                String(
                    data=json.dumps(
                        status,
                        ensure_ascii=False
                    )
                )
            )
