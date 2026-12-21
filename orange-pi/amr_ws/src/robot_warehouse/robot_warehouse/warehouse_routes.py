"""Nav2 to the warehouse entry, then one metric axis placement controller.

The global action must release ownership before direct motion is armed.
The final drop pose and acceptance tolerances are never relaxed. Only
positive obstacle evidence may revise an unoccupied slot, as before.
"""
import math
import os
import time
from robot_warehouse.storage_geometry import storage_goal_obstruction
from robot_warehouse.virtual_warehouse import backoff_unoccupied_slots
from robot_motion_controller.retrace import straight_reverse_command
from robot_warehouse.storage_axis import (
    errors, within_goal, forward_command, reverse_path_command,
    XY_TOL_M, YAW_TOL_RAD, STOP_V_MPS, STOP_W_RADPS,
    STORAGE_RETRY_LIMIT, goal_in_odom, reverse_recovery_standoff, reverse_axis_command)


class WarehouseRouteMixin:
    def storage_drop_pose(self):
        cfg = self.warehouse.get('slots', {}).get(self.slot)
        home = cfg.get('robot_drop_pose') if isinstance(cfg, dict) else None
        if not isinstance(home, dict):
            return None
        return self.map_pose_from_home(dict(home, yaw=math.pi / 2))

    def storage_entry_pose(self, drop):
        stand = float(self.warehouse.get('storage_standoff_m', 0.40))
        if not 0.25 <= stand <= 0.8:
            raise ValueError('Storage standoff out of range')
        c, sn = math.cos(drop[2]), math.sin(drop[2])
        return drop[0]-stand*c, drop[1]-stand*sn, drop[2]

    def storage_nav_goal(self, drop):
        from ament_index_python.packages import get_package_share_directory
        goal = self.make_goal(self.storage_entry_pose(drop))
        goal.behavior_tree = os.path.join(
            get_package_share_directory('robot_nav'), 'behavior_trees',
            'nav_slot_entry.xml')
        return goal

    def nav_to_slot(self):
        """Start a new storage leg only once, just after straight pickup exit."""
        self.retrace_trails['drop'] = []
        self.storage_axis_path = []
        self.storage_axis_phase = 'IDLE'
        self.storage_axis_retries = 0
        self.storage_route_retry_count = 0
        self.storage_cancel_for_backoff = False
        self.storage_cancel_request_pending = False
        self.storage_retry_scan_ns = None
        self.storage_wait_blocked = False
        self.storage_backoff_scan_ns = None
        self.transition('NAV_SLOT', 'Nav2 warehouse entry ' + str(self.slot))
        self.dispatch_storage_route()

    def storage_measured_obstruction(self, goal):
        """Optional positive occupancy evidence; not a condition to move.

        Preserve the original scan freshness policy for layout edits only.
        A scan frame without its historical transform is simply not used
        as evidence. Raw live collision handling is independent in Nav2.
        """
        stamp = int(getattr(self, 'survey_lidar_stamp_ns', 0))
        if stamp <= 0 or stamp == getattr(self, 'storage_backoff_scan_ns', None):
            return None, stamp, False
        received = float(getattr(self, 'survey_lidar_received_at', 0.0))
        if received <= 0 or time.monotonic()-received > float(self.params('scan_timeout_s')):
            return None, stamp, False
        scan_pose = self.current_map_pose_at(stamp)
        if scan_pose is None:
            scan_pose = self.current_locked_source_map_pose_at(stamp)
        if scan_pose is None:
            return None, stamp, False
        placed = [(key, value['map_pose']) for key, value in self.virtual_slots.items()
                  if self.occupied.get(key, False)]
        # Use the existing docking insertion setpoint to locate cargo relative
        # to base_link. If unavailable, retain the old loaded envelope.
        settings = dict(self.virtual_settings)
        inset = getattr(self, 'pick_lidar_insert_center_depth_m', 0.)
        offset = 0.0
        if math.isfinite(inset) and inset > 0.:
            offset = float(settings['pallet_depth_m'])/2 - inset
        else:
            settings.pop('body_length_m', None)
            settings.pop('body_width_m', None)
        points = tuple(self.survey_lidar_points_base)
        self.storage_obstacle_snapshot = (points, scan_pose, settings, placed, offset)
        hit = storage_goal_obstruction(points, scan_pose, goal, settings, placed,
                                       cargo_offset_x_m=offset)
        return hit, stamp, True

    def storage_backoff_after_release(self):
        """Compare 5 cm then 10 cm against the SAME positive scan evidence."""
        if self.active_action is not None:
            return
        self.storage_cancel_for_backoff = False
        self.storage_cancel_request_pending = False
        local = self.state == 'DOCK_SLOT'
        initial_entry = local and not self.storage_axis_path
        snapshot = getattr(self, 'storage_obstacle_snapshot', None)
        chosen = None
        if snapshot is not None:
            points, scan_pose, settings, placed, offset = snapshot
            for step in (0.05, 0.10):
                if step > float(self.virtual_settings['backoff_step_m']) + 1e-9:
                    continue
                candidate = backoff_unoccupied_slots(self.home_map, self.virtual_settings,
                    self.virtual_slots, self.occupied, self.slot, step_m=step)
                if candidate is None:
                    continue
                goal = candidate[self.slot]['map_pose']
                hit = storage_goal_obstruction(points, scan_pose, goal, settings, placed,
                                               cargo_offset_x_m=offset)
                self.emit('WAREHOUSE_BACKOFF_CANDIDATE: slot=%s shift=%.3fm measured_hit=%d' % (
                    self.slot, step, int(hit is not None)))
                if hit is None:
                    chosen = candidate
                    break
        if chosen is None or not self.shift_warehouse_for_front_obstacle(chosen):
            self.storage_wait_blocked = True
            self.reason = 'WAREHOUSE_WAIT_FREE_PLACEMENT: measured blockage; no clear configured backoff'
            self.publish_dock(0., 0.)
            return
        self.storage_wait_blocked = False
        self.storage_axis_path = []
        self.storage_axis_retries = 0
        self.storage_route_retry_count = 0
        self.storage_retry_scan_ns = None
        if local:
            # Already at the entry: a short odom reverse to the revised entry.
            # If already inserting, proceed to the revised drop unless behind.
            drop = self.storage_drop_pose()
            self.storage_backoff_target = self.storage_entry_pose(drop) if initial_entry else drop
            self.storage_backoff_origin = None
            self.storage_axis_phase = 'BACKOFF_REVERSE'
            self.emit('STORAGE_BACKOFF_LOCAL: slot=%s; no NavigateToPose' % self.slot)
            return
        # A failed Nav2 route has not reached the local entry; keep Nav2 ownership.
        self.storage_axis_phase = 'IDLE'
        self.transition('NAV_SLOT', 'Revised storage pose; continue with same planner')
        self.dispatch_storage_route()

    def storage_backoff_reverse_tick(self):
        if not self.check_motion_health(docking=False):
            return
        now = time.monotonic()
        pose, odom = self.current_map_pose(), self.current_fresh_docking_odom_pose()
        if pose is None or odom is None:
            self.publish_dock(0., 0.)
            return
        if self.storage_backoff_origin is None:
            remaining = -errors(pose, self.storage_backoff_target)[0]
            if remaining <= XY_TOL_M/2:
                # Revised drop is still ahead, or already at the revised entry.
                self.storage_axis_phase = 'FORWARD'
                self.publish_dock(0., 0.)
                return
            self.storage_backoff_origin = tuple(odom)
            self.storage_backoff_distance = remaining
            self.storage_backoff_v = 0.
            self.storage_backoff_tick_at = now
            self.emit('STORAGE_BACKOFF_REVERSE_BEGIN: slot=%s distance=%.3fm' % (self.slot, remaining))
        v, w, progress, _, _, done = straight_reverse_command(
            self.storage_backoff_origin, odom, self.storage_backoff_distance,
            self.storage_backoff_v, now-self.storage_backoff_tick_at,
            speed=float(self.params('dock_max_v')),
            lookahead=float(self.params('demo_retrace_lookahead_m')),
            w_max=min(float(self.params('dock_max_w')), float(self.params('demo_retrace_angular_max_rad_s'))),
            accel=float(self.params('demo_retrace_accel_mps2')),
            tolerance=min(XY_TOL_M/2, self.storage_backoff_distance/2))
        self.storage_backoff_v = abs(v)
        self.storage_backoff_tick_at = now
        self.publish_dock(v, w)
        if done:
            self.storage_axis_phase = 'FORWARD'
            self.emit('STORAGE_BACKOFF_REVERSE_DONE: slot=%s progress=%.3fm' % (self.slot, progress))

    def storage_navigation_aborted(self):
        """A failed route is not itself evidence that the placement is blocked."""
        self.active_action = None
        self.goal_handle = None
        self.stop_motion()
        drop = self.storage_drop_pose()
        if drop is None:
            self.fail('Missing measured drop pose: ' + str(self.slot))
            return
        hit, stamp, observed = self.storage_measured_obstruction(drop)
        if hit is not None:
            self.storage_backoff_scan_ns = stamp
            self.emit('STORAGE_GOAL_OBSTACLE: slot=%s kind=%s goal_xy=(%.3f,%.3f)' % (
                self.slot, hit['kind'], hit['goal_x'], hit['goal_y']))
            self.storage_backoff_after_release()
            return
        self.storage_route_retry_count = getattr(self, 'storage_route_retry_count', 0)+1
        if self.storage_route_retry_count > 1:
            self.fail('WAREHOUSE_ENTRY_NAV_ABORTED: repeated route failure')
            return
        self.storage_retry_scan_ns = int(getattr(self, 'survey_lidar_stamp_ns', 0))
        self.reason = 'WAREHOUSE_REPLAN_WAIT_NEW_SCAN'
        self.emit(self.reason)

    def storage_staging_tick(self):
        self.dock_slot_tick()

    def storage_request_cancel(self):
        handle = self.goal_handle
        if handle is None or getattr(self, 'storage_cancel_request_pending', False):
            return
        self.storage_cancel_request_pending = True
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(lambda f: self.storage_cancel_ack(f, handle))
        except Exception as exc:
            self.storage_cancel_request_pending = False
            self.reason = 'STORAGE_CANCEL_RETRY: ' + str(exc)

    def storage_cancel_ack(self, future, handle):
        if self.goal_handle is not handle or not self.storage_cancel_for_backoff:
            return
        try:
            accepted = bool(future.result().goals_canceling)
        except Exception:
            accepted = False
        if not accepted:
            self.storage_cancel_request_pending = False
            self.reason = 'STORAGE_CANCEL_RETRY'

    def dispatch_storage_route(self):
        if self.active_action is not None:
            return
        if not self.nav_client.server_is_ready():
            self.reason = 'WAREHOUSE_WAIT_NAV2_SERVER'
            return
        drop = self.storage_drop_pose()
        if drop is None:
            self.fail('Missing measured drop pose: ' + str(self.slot))
            return
        try:
            goal = self.storage_nav_goal(drop)
        except (TypeError, ValueError, KeyError) as exc:
            self.fail('STORAGE_ROUTE_CONFIG: ' + str(exc))
            return
        self.storage_retry_scan_ns = None
        entry = self.storage_entry_pose(drop)
        self.emit('WAREHOUSE_ENTRY_ROUTE: slot=%s entry=(%.3f,%.3f,%+.1fdeg) drop=(%.3f,%.3f)' % (
            self.slot, entry[0], entry[1], math.degrees(entry[2]), drop[0], drop[1]))
        self.send_action('nav', goal, 'DOCK_SLOT')

    def dock_slot_tick(self):
        """Nav2 owns obstacle avoidance en route; placement checks are local."""
        if getattr(self, 'storage_cancel_for_backoff', False):
            # Legacy cancellation path: never replace an in-flight goal.
            self.storage_request_cancel()
            return
        # Do not stop, change the slot, or cancel DWB while Nav2 is planning
        # or tracking the route, including the asynchronous goal-ACK window.
        # The existing costmaps and ScanGuard still own collision avoidance.
        if self.active_action is not None:
            return
        drop = self.storage_drop_pose()
        if drop is None:
            self.fail('Missing measured drop pose: ' + str(self.slot))
            return
        if self.state == 'DOCK_SLOT' and getattr(self, 'storage_axis_phase', None) == 'BACKOFF_REVERSE':
            self.storage_backoff_reverse_tick()
            return
        if (self.state == 'DOCK_SLOT' or
                getattr(self, 'storage_wait_blocked', False)):
            hit, stamp, observed = self.storage_measured_obstruction(drop)
            if getattr(self, 'storage_wait_blocked', False):
                # Only a new, usable scan can release a measured blockage.
                # A persistent hit must not restart the same exhausted backoff.
                if not observed or stamp == getattr(self, 'storage_backoff_scan_ns', None):
                    return
                if hit is not None:
                    self.storage_backoff_scan_ns = stamp
                    self.storage_backoff_after_release()
                    return
                self.storage_wait_blocked = False
                self.storage_retry_scan_ns = None
                self.emit('WAREHOUSE_PLACEMENT_REOBSERVED: slot=%s; resume same goal' % self.slot)
                if self.state == 'DOCK_SLOT':
                    self.storage_axis_tick(drop)
                else:
                    self.dispatch_storage_route()
                return
            if hit is not None:
                self.storage_backoff_scan_ns = stamp
                self.emit('STORAGE_GOAL_OBSTACLE: slot=%s kind=%s goal_xy=(%.3f,%.3f)' % (
                    self.slot, hit['kind'], hit['goal_x'], hit['goal_y']))
                self.stop_motion()
                self.storage_backoff_after_release()
                return
            self.storage_axis_tick(drop)
            return
        # Initial dispatch and ordinary retry: never depend on a scan-time
        # map TF to start a Nav2 route. Keep the existing one-scan retry policy.
        retry = getattr(self, 'storage_retry_scan_ns', None)
        stamp = int(getattr(self, 'survey_lidar_stamp_ns', 0))
        if retry is not None and stamp == retry:
            return
        self.dispatch_storage_route()

    def begin_storage_axis(self):
        """Called only on acknowledged Nav2 success at the outside entry."""
        self.storage_axis_path = []
        self.storage_axis_phase = 'FORWARD'
        self.storage_axis_retries = 0
        self.storage_axis_last_diag = 0.0
        self.storage_axis_reverse_index = 0
        self.transition('DOCK_SLOT', 'Nav2 released; metric storage axis owns motion')
        from std_msgs.msg import String
        self.mode_pub.publish(String(data='DOCK'))
        self.emit('STORAGE_AXIS_BEGIN: slot=%s xy_tol=%.3fm yaw_tol=%.3frad' % (
            self.slot, XY_TOL_M, YAW_TOL_RAD))
        # Do not wait for another mission state/timer to compute the command.
        self.dock_slot_tick()

    def storage_axis_tick(self, drop):
        if not self.check_motion_health(docking=False):
            return
        now = time.monotonic()
        pose = self.current_map_pose()
        odom = self.current_fresh_docking_odom_pose()
        if (pose is None or odom is None or not all(math.isfinite(v) for v in (*pose, *odom))):
            self.publish_dock(0., 0.)
            self.reason = 'STORAGE_AXIS_WAIT_POSE'
            return
        # Actual measured stop, not another pose-confirmation counter.
        measured_v = getattr(self, 'wheel_odom_v', None)
        measured_w = getattr(self, 'wheel_odom_w', None)
        fresh_velocity = (measured_v is not None and measured_w is not None and
                          now-self.wheel_odom_seen_at <= .65)
        stopped = bool(fresh_velocity and abs(measured_v) <= STOP_V_MPS and
                       abs(measured_w) <= STOP_W_RADPS)
        if within_goal(pose, drop):
            self.publish_dock(0., 0.)
            if stopped:
                self.stop_motion()
                self.emit('STORAGE_PLACE_AXIS_DONE: slot=%s xy=%.4fm yaw=%+.2fdeg' % (
                    self.slot, math.dist(pose[:2], drop[:2]),
                    math.degrees(errors(pose, drop)[2])))
                self.request_nav_disable()
                self.lift_command_started_at = now
                self.transition('WAIT_LIFT_DOWN_ARM', 'Storage position/yaw/stop reached; NAV OFF ACK')
            else:
                self.reason = 'STORAGE_AXIS_SETTLE'
            return
        vmax = float(self.params('dock_max_v'))
        wmax = float(self.params('dock_max_w'))
        # Reverse alignment stays on the same storage axis in IEKF odom.
        # Keep the old retrace path as a fallback for extreme entry headings.
        path = self.storage_axis_path
        phase = self.storage_axis_phase
        if phase == 'REVERSE_ALIGN':
            self.storage_reverse_travel += math.dist(odom[:2], self.storage_reverse_last[:2])
            self.storage_reverse_last = tuple(odom)
            v,w,done = reverse_axis_command(odom, self.storage_reverse_goal,
                                            self.storage_reverse_standoff,
                                            vmax, min(wmax,.12))
            if done:
                self.publish_dock(0.,0.)
                if stopped:
                    self.storage_axis_path = [odom]
                    self.storage_axis_phase = 'FORWARD'
                    self.emit('STORAGE_AXIS_REAPPROACH: retry=%d reverse_travel=%.3fm' % (
                        self.storage_axis_retries,self.storage_reverse_travel))
                return
            if v == 0. or self.storage_reverse_travel >= self.storage_reverse_limit:
                self.publish_dock(0.,0.)
                self.fail('STORAGE_AXIS_REVERSE_PATH_UNAVAILABLE: bounded reverse alignment')
                return
        elif phase == 'REVERSE_PATH':
            v,w,index,done = reverse_path_command(odom, path, self.storage_axis_reverse_index,
                                                  vmax, min(wmax,.12))
            self.storage_axis_reverse_index = index
            if done:
                self.publish_dock(0.,0.)
                if stopped:
                    self.storage_axis_path = [odom]
                    self.storage_axis_phase = 'FORWARD'
                    self.emit('STORAGE_AXIS_REAPPROACH: previous approach retraced')
                return
            if v == 0.:
                self.fail('STORAGE_AXIS_REVERSE_PATH_UNAVAILABLE')
                return
        else:
            v,w,phase = forward_command(pose, drop, vmax, wmax)
            if not path or math.dist(path[-1][:2], odom[:2]) >= .012:
                path.append(odom)
            if phase == 'OVERSHOOT' and (len(path) < 2 or
                    math.dist(path[0][:2], odom[:2]) < abs(errors(pose, drop)[0])):
                phase = 'RETRY'
            if phase == 'RETRY':
                self.publish_dock(0.,0.)
                if not stopped:
                    return
                if self.storage_axis_retries >= STORAGE_RETRY_LIMIT:
                    self.fail('STORAGE_AXIS_NOT_CONVERGED: no remaining bounded correction')
                    return
                self.storage_axis_retries += 1
                along,_,heading = errors(pose,drop)
                if abs(heading) >= math.pi/2:
                    # Retain the existing retrace for a large heading mismatch.
                    if len(path) < 2 or math.dist(path[0][:2],odom[:2]) < .06:
                        self.fail('STORAGE_AXIS_REVERSE_PATH_UNAVAILABLE')
                        return
                    self.storage_axis_reverse_index = len(path)-1
                    self.storage_axis_phase = 'REVERSE_PATH'
                    self.emit('STORAGE_AXIS_REVERSE_BEGIN: retry=%d path_points=%d' % (
                        self.storage_axis_retries,len(path)))
                    return
                initial = float(getattr(self,'warehouse',{}).get('storage_standoff_m',.40))
                self.storage_reverse_standoff = reverse_recovery_standoff(
                    along,initial,self.storage_axis_retries)
                self.storage_reverse_goal = goal_in_odom(pose,odom,drop)
                self.storage_reverse_last = tuple(odom)
                self.storage_reverse_travel = 0.
                self.storage_reverse_limit = max(0.,self.storage_reverse_standoff-along)+.15
                self.storage_axis_phase = 'REVERSE_ALIGN'
                self.emit('STORAGE_AXIS_REVERSE_BEGIN: retry=%d/%d standoff=%.3fm max_travel=%.3fm mode=ALIGN' % (
                    self.storage_axis_retries,STORAGE_RETRY_LIMIT,self.storage_reverse_standoff,
                    self.storage_reverse_limit))
                return
        self.publish_dock(v, w)
        if now-self.storage_axis_last_diag >= 1.0:
            self.storage_axis_last_diag = now
            a,b,h=errors(pose, drop)
            self.emit('STORAGE_AXIS_TRACK: slot=%s phase=%s xy=%.3fm along=%+.3fm cross=%+.3fm yaw=%+.2fdeg v=%+.3f w=%+.3f' % (
                self.slot, phase, math.hypot(a,b), a,b,math.degrees(h),v,w))
