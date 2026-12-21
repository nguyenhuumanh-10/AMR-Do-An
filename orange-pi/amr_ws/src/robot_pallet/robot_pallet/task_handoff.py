"""Pallet observation-stage handoff between Nav2 and LiDAR docking.

Methods moved unchanged from the 2026-11-15 amr_ws task source.
No additional ROS node or velocity publisher is created by this file.
"""

import math
from robot_survey.survey_frames import (
    map_to_frame, frame_to_map, home_to_road_xy,
)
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


class PalletNavHandoffMixin:

    def maybe_handoff_initial_roi_view(self, now):
        """Ask Nav2 to release a sufficiently approached ROI camera viewpoint.

        NEVER treat ROI coordinates as pallet identity or entrance geometry.
        Nav2 must acknowledge cancellation before directed Spin / Lock2.
        No velocity override, new waypoint or direct wheel command here.
        """
        if (self.state != 'NAV_TO_PICK_STANDOFF' or
                self.active_action != 'nav' or
                self.pick_lidar_stage_active or
                self.nav_view_cancel_pending or
                self.goal_handle is None or
                not self.nav_ready or
                not self.second_lock_source_is_active_leftmost() or
                self.nav_view_start_map is None or
                not isinstance(self.survey_current, dict)):
            return
        projection = self.survey_current.get('projection')
        if (not isinstance(projection, dict) or
                projection.get('method') != 'LIDAR_ROI_VIEW_ONLY' or
                self.home_map is None):
            return
        # Keep per-feedback cost small on Orange Pi: at most ~5 Hz TF checks.
        if now < self.nav_view_check_at:
            return
        self.nav_view_check_at = now + 0.20
        robot = self.current_map_pose()
        if robot is None:
            return
        try:
            source_map = frame_to_map(
                self.home_map, self.home_map[2],
                float(projection['x_home_m']),
                float(projection['y_home_m']), 0.0)
            view_gap = float(self.params('initial_pick_view_standoff_m'))
            # Existing 0.23 m local view-adjustment step defines the allowable
            # observation-zone width; do not enlarge the nominal 1.10 m goal.
            step = float(self.params('pick_local_hop_m'))
        except (ValueError, TypeError, KeyError, OverflowError):
            return
        if not initial_roi_view_handoff_ready(
                robot, self.nav_view_start_map, source_map,
                view_gap, step):
            return
        # Do not create another action while this NavigateToPose still owns
        # cmd_vel. The result callback handles CANCELED and SUCCEEDED races.
        self.nav_view_cancel_pending = True
        self.emit('NAV2_ROI_VIEW_HANDOFF_REQUEST: P%d source_range=%.3fm '
                  'nominal=%.3fm view_step=%.3fm; cancel current Nav2 '
                  'goal, then face frozen ACTIVE source' % (
                      int(self.survey_current['source_id']) + 1,
                      math.hypot(source_map[0]-robot[0],
                                 source_map[1]-robot[1]), view_gap, step))
        self.stop_motion()
        try:
            future = self.goal_handle.cancel_goal_async()
            future.add_done_callback(self.on_initial_view_cancel_response)
        except Exception as exc:
            self.fail('NAV2_ROI_VIEW_CANCEL_REQUEST_FAILED: ' + str(exc))


    def on_initial_view_cancel_response(self, future):
        if self.state != 'NAV_TO_PICK_STANDOFF' or not self.nav_view_cancel_pending:
            return
        try:
            response = future.result()
            if not getattr(response, 'goals_canceling', []):
                # Cancellation may have raced with NavigateToPose success;
                # the normal result callback still decides the next step.
                self.emit('NAV2_ROI_VIEW_CANCEL_PENDING_RESULT: '
                          'no canceling goal reported, check action result')
        except Exception as exc:
            self.fail('NAV2_ROI_VIEW_CANCEL_ACK_FAILED: ' + str(exc))


    def observe_active_source_during_nav(self, now):
        """Read sensors only while NavigateToPose owns motion.

        Lock2 can be confirmed early; a verified aperture, not arrival at a
        distance waypoint, asks Nav2 to release. Actual docking uses fresh
        stopped scans after the terminal result.
        """
        if not self.check_motion_health(docking=False):
            return
        if getattr(self, 'pick_lidar_predock_face_odom', None) is not None:
            return  # legacy predock action: normal terminal result owns release
        if not self.pick_view_identity_confirmed:
            if self.pick_lidar_stage_active or not self.track_active_lock2(now, moving=True):
                return
        if self.goal_handle is None or now < self.nav_view_check_at:
            return
        self.nav_view_check_at = now + .20
        self.refresh_active_moving_bearing()
        if not self.pick_lidar_acquire_tick(observe_only=True):
            return
        self.nav_view_cancel_pending = True
        self.nav_sensor_cancel_intent = True
        self.stop_motion()
        self.emit('NAV2_SENSOR_HANDOFF_REQUEST: P%d Lock2+3 verified scans; cancel then refresh' % (
            int(self.survey_current['source_id'])+1))
        try:
            future = self.goal_handle.cancel_goal_async()
            handle = self.goal_handle
            future.add_done_callback(lambda f:self.on_sensor_handoff_cancel_response(f,handle))
        except Exception as exc:
            self.nav_view_cancel_pending = False
            self.emit('NAV2_SENSOR_HANDOFF_CANCEL_RETRY: '+str(exc))

    def on_sensor_handoff_cancel_response(self, future, handle):
        if self.goal_handle is not handle or self.state != 'NAV_TO_PICK_STANDOFF':
            return
        if not self.nav_view_cancel_pending:
            return
        try:
            if future.result().goals_canceling:
                return  # terminal result, not this ACK, releases motion ownership
        except Exception:
            pass
        # Rejected/racing cancellation must not leave a still-active Nav2
        # owner with STOP forever. Resume normal Nav2; retry with new evidence.
        self.nav_view_cancel_pending = False
        self.pick_lidar_samples = []
        self.emit('NAV2_SENSOR_HANDOFF_CANCEL_NOT_ACCEPTED: continue current Nav2 action')

    def refresh_active_moving_bearing(self):
        """Refresh the ray hint only; Lock2 identity/ownership is immutable."""
        stamp = getattr(self, 'raw_pallet_stamp', None)
        if stamp == getattr(self, 'moving_bearing_stamp', None):
            return
        try:
            ns = int(stamp['sec'])*1000000000 + int(stamp['nanosec'])
            robot_map = self.current_locked_source_map_pose_at(ns)
            odom = self.dock_trial_odom_at_scan(ns)
            if robot_map is None or odom is None:
                return
            candidate = self.second_lock_camera_candidate(require_complete=True, robot_map=robot_map)
            if candidate is None or not candidate.get('complete'):
                return
            yaw = wrap(odom[2]+float(candidate['observed_bearing_rad']))
            distance = float(candidate['expected_distance_m'])
            self.pick_lock2_anchor_odom = (odom[0]+distance*math.cos(yaw), odom[1]+distance*math.sin(yaw))
            self.pick_lock2_bearing_odom = yaw
            self.moving_bearing_stamp = stamp
        except (KeyError, TypeError, ValueError, OverflowError):
            return  # no moving TF or incomplete camera data: retain last hint
