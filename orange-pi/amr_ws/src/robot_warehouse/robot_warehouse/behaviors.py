"""robot_warehouse behavior implementation (one canonical source).

Mixed into the existing RobotTaskManager node during the structural phase.
No additional node or independent /cmd_vel publisher is created.
"""

from robot_core.geometry import wrap
from robot_core.parsing import finite_pose
from robot_motion_controller.servo import body_goal_to_map
from robot_pallet.geometry import automatic_swept_radius
from robot_warehouse.virtual_warehouse import Grid
from robot_warehouse.virtual_warehouse import backoff_unoccupied_slots
from robot_warehouse.virtual_warehouse import WarehouseMapError
from robot_warehouse.virtual_warehouse import choose_virtual_warehouse
from robot_warehouse.virtual_warehouse import propose_virtual_warehouse
from robot_warehouse.virtual_warehouse_markers import describe_layout
from robot_warehouse.virtual_warehouse_markers import to_ros_markers
import math
import time

class WarehouseBehaviorMixin:

    def source_is_in_warehouse_zone(self, x_home, y_home):
        """Never classify an object INSIDE a warehouse slot as a pickup source.

        The virtual warehouse positions are expressed in the HOME frame,
        just like each survey pallet projection.  This is a spatial exclusion
        for ALL slots, not merely slots marked occupied in RAM: it also avoids
        grabbing a stored pallet visible after the HOME sweep.  This cannot
        replace physical stock inspection after a power cycle.
        """
        radius = float(self.params('pick_warehouse_exclusion_radius_m'))
        if not math.isfinite(radius) or not 0.3 <= radius <= 0.8:
            raise ValueError('WAREHOUSE_SOURCE_EXCLUSION_RADIUS_INVALID')
        poses = []
        for cfg in self.warehouse.get('slots', {}).values():
            if isinstance(cfg, dict):
                poses.append(cfg.get('robot_drop_pose'))
        for cfg in getattr(self, 'virtual_slots', {}).values():
            if isinstance(cfg, dict):
                poses.append(cfg.get('home_pose'))
        for slot in poses:
            if not finite_pose(slot):
                continue
            if math.hypot(float(x_home)-float(slot['x']),
                          float(y_home)-float(slot['y'])) <= radius:
                return True
        return False


    def reset_warehouse_coordinates_for_task(self):
        """Reset ONLY HOME/slots of the current task; leave SLAM map untouched.

        Owned by the warehouse behavior. The mission coordinator invokes this
        once on START; neither this method nor Task contacts SLAM or IEKF.
        """
        self.validated_map_revision = -1
        self.map_last_check = 0.0
        self.home_map = None
        self.home_stability_samples = []
        self.home_last_check = 0.0
        self.warehouse_ready = False
        self.warehouse_layout_verified = False
        self.warehouse_validated_at = 0.0
        self.warehouse_reason = 'NEW_TASK_WAIT_CURRENT_HOME_AND_MAP'
        self.virtual_slots = {}
        self.proposed_slots = {}
        self.warehouse_shift_towards_home_m = None
        self.storage_backoff_scan_ns = None
        self.occupied = {name: False for name in ('A11', 'A21', 'B11', 'B21')}
        self.stock_reviewed = False
        self.warehouse['observation_pose_home'] = {'x': None, 'y': None, 'yaw': None}
        for key in self.occupied:
            self.warehouse['slots'][key]['robot_drop_pose'] = {
                'x': None, 'y': None, 'yaw': None}
        self.warehouse_reset_count += 1
        self.publish_warehouse_markers(force=True)


    def on_reset_virtual_warehouse(self, req, resp):
        """Re-capture session HOME and rebuild A/B only when safely idle."""
        if (self.state != 'IDLE' or self.carrying or
                any(self.occupied.values()) or self.nav_ready or
                bool(self.params('motion_enabled')) or
                self.active_action is not None or self.goal_handle is not None):
            resp.success=False
            resp.message=(
                'RESET_REFUSED: require IDLE, NAV OFF, motion_enabled=false, '
                'no cargo, no occupied slot and no active action')
            return resp
        self.home_map=None
        self.survey_road_axis_ready=False
        self.survey_road_axis_samples=[]
        self.survey_road_last_scan_ns=0
        self.survey_road_yaw_map=0.0
        self.survey_road_yaw_odom=0.0
        self.survey_lidar_cache.clear()
        self.survey_acc=None
        self.survey_items=[]
        self.survey_current=None
        self.home_stability_samples=[]
        self.home_last_check=0.0
        self.map_last_check=0.0
        self.validated_map_revision=-1
        self.warehouse_validated_at=0.0
        self.warehouse_ready=False
        self.warehouse_layout_verified=False
        self.explore_steps=0
        self.explore_frontier_history=[]
        self.explore_map_coverage_before=None
        self.explore_map_wait_started=0.0
        self.warehouse_reason='RESET_WAIT_STABLE_HOME_AND_MAP' 
        self.virtual_slots={}
        self.proposed_slots={}
        self.warehouse_shift_towards_home_m=None
        self.stock_reviewed=False
        self.warehouse['observation_pose_home']={'x':None,'y':None,'yaw':None}
        for key in ('A11','A21','B11','B21'):
            self.warehouse['slots'][key]['robot_drop_pose']={
                'x':None,'y':None,'yaw':None}
        self.warehouse_reset_count += 1
        self.publish_warehouse_markers(force=True)  # DELETEALL old positions
        self.emit('VIRTUAL_WAREHOUSE_RESET: reacquire stable session HOME')
        resp.success=True
        resp.message='RESET_ACCEPTED: waiting for stable TF and map; no motion'
        return resp


    def publish_warehouse_markers(self, force=False):
        now=time.monotonic()
        if not force and now-self.marker_last_pub < 1.0:
            return
        self.marker_last_pub=now
        try:
            layout=describe_layout(
                self.home_map,self.proposed_slots,self.virtual_slots,
                self.warehouse_ready,self.virtual_settings)
            markers=to_ros_markers(layout,self.home_map,
                str(self.params('fixed_map_frame')),
                self.get_clock().now().to_msg(),clear_previous=force)
            self.virtual_warehouse_pub.publish(markers)
        except (ValueError,TypeError,KeyError) as exc:
            self.get_logger().warn('WAREHOUSE_MARKER_ERROR: '+str(exc))


    def on_map(self, msg):
        # Map lifecycle is entirely owned by slam_toolbox, never by START.
        if msg.header.frame_id != str(self.params('fixed_map_frame')):
            self.warehouse_ready = False
            self.warehouse_reason = 'MAP_FRAME_MISMATCH'
            return
        self.latest_map = msg
        self.map_last_seen = time.monotonic()
        self.map_revision += 1


    def grid_snapshot(self):
        if self.latest_map is None:
            raise WarehouseMapError('MAP_MISSING')
        info = self.latest_map.info
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y),
                         1 - 2 * (q.y*q.y + q.z*q.z))
        return Grid(int(info.width), int(info.height),
                    float(info.resolution),
                    float(info.origin.position.x),
                    float(info.origin.position.y), yaw,
                    self.latest_map.data,
                    require_closed=not bool(self.params('warehouse_use_known_free_demo')))


    def virtual_warehouse_tick(self, now):
        # Re-capture HOME promptly after reset; costly grid checks stay 2.5s.
        if now - self.map_last_check < (0.35 if self.home_map is None else 2.5):
            return
        self.map_last_check = now
        if self.latest_map is None or now-self.map_last_seen > self.map_stale_limit_s:
            self.warehouse_ready = False
            self.warehouse_reason = 'MAP_MISSING_OR_STALE'
            # A transient missing map update is NOT a motion command.
            # Nav2 and the LiDAR guard remain responsible for motion handling;
            # do not abort an ongoing docking action from a warehouse preview.
            return
        if self.home_map is None:
            if now-self.home_last_check < 0.3:
                return
            self.home_last_check = now
            pose = self.current_map_pose()
            if pose is None or not all(math.isfinite(v) for v in pose):
                self.home_stability_samples = []
                self.warehouse_reason = 'WAIT_HOME_TF'
                return
            self.home_stability_samples.append((now, pose))
            if len(self.home_stability_samples)>5:
                self.home_stability_samples.pop(0)
            if len(self.home_stability_samples)<4:
                self.warehouse_reason = 'WAIT_STABLE_HOME'
                return
            samples=self.home_stability_samples
            if (math.hypot(pose[0]-samples[0][1][0],
                           pose[1]-samples[0][1][1])>0.03 or
                abs(wrap(pose[2]-samples[0][1][2]))>math.radians(2)):
                self.home_stability_samples=[(now,pose)]
                self.warehouse_reason = 'HOME_NOT_STILL'
                return
            self.home_map = pose  # freeze for THIS process only
            self.emit('SESSION_HOME_CAPTURED: ' + str(tuple(round(v,3) for v in pose)))
        # Preserve the active layout, including any measured storage backoff.
        if self.state != 'IDLE' and len(self.virtual_slots) == 4:
            return
        # Preview is computed immediately from HOME, even when the SLAM map
        # does not yet enclose the walls. Preview coordinates are NOT goals.
        try:
            self.proposed_slots = propose_virtual_warehouse(
                self.home_map,self.virtual_settings)
        except (WarehouseMapError, ValueError, TypeError, KeyError) as exc:
            self.proposed_slots = {}
            self.warehouse_ready = False
            self.warehouse_reason = str(exc)
            return
        try:
            if self.state != 'IDLE':
                # Recompute only before mission; never invalidate provisional
                # warehouse slots just because Nav2 aborted or state became FAULT.
                # Do NOT run heavyweight raster flood-fill during wheel control.
                # Nav2 and Scan Guard monitor while moving; we revalidate targets
                # at the stationary handoff BEFORE each warehouse navigation.
                return
            grid=self.grid_snapshot()
            new_slots=choose_virtual_warehouse(grid,self.home_map,
                                               self.virtual_settings)
            # Re-derive coordinates while IDLE only: no persistent map coordinates.
            for key,slot in new_slots.items():
                self.warehouse['slots'][key]['robot_drop_pose']=slot['home_pose']
            self.warehouse['observation_pose_home']={'x':0.,'y':0.,'yaw':0.}
            self.virtual_slots=new_slots
            self.validated_map_revision=self.map_revision
            self.warehouse_validated_at=now
            self.warehouse_ready=True
            self.warehouse_layout_verified=True
            # Backoff is along HOME Y+ toward HOME (smaller positive Y).
            center_y=(new_slots['A11']['home_pose']['y']+
                      new_slots['A21']['home_pose']['y'])/2.0
            self.warehouse_shift_towards_home_m=round(max(0.,
                float(self.virtual_settings['preferred_y_m'])-center_y),3)
            self.warehouse_reason=('READY_REQUIRES_STOCK_CONFIRMATION' if not (self.stock_reviewed or bool(self.params('demo_assume_empty_warehouse_on_boot'))) else 'READY')
        except (WarehouseMapError, ValueError, TypeError, KeyError) as exc:
            # Direct-nav demo only needs HOME and an updating SLAM map to
            # freeze virtual slot goals before START. UNKNOWN cells are
            # permitted during travel; Nav2/local LiDAR own path handling.
            # Virtual slot positions must not shift after pickup.
            if (self.state == 'IDLE' and
                    bool(self.params('warehouse_use_known_free_demo')) and
                    len(self.proposed_slots)==4):
                for key,slot in self.proposed_slots.items():
                    self.warehouse['slots'][key]['robot_drop_pose']=slot['home_pose']
                self.warehouse['observation_pose_home']={'x':0.,'y':0.,'yaw':0.}
                self.virtual_slots=dict(self.proposed_slots)
                self.warehouse_ready=True
                self.warehouse_layout_verified=False
                self.validated_map_revision=self.map_revision
                self.warehouse_validated_at=now
                self.warehouse_shift_towards_home_m=0.0
                self.warehouse_reason='PROVISIONAL_DIRECT_GOALS_SLAM_MAPPING: '+str(exc)
                return
            self.warehouse_ready=False
            self.warehouse_layout_verified=False
            self.warehouse_shift_towards_home_m = None
            if self.state == 'IDLE':
                self.virtual_slots = {}
            self.warehouse_reason=str(exc)
            if self.state not in ('IDLE', 'FAULT', 'COMPLETE'):
                self.fail('VIRTUAL_WAREHOUSE_INVALIDATED: '+str(exc))


    def shift_warehouse_for_front_obstacle(self, shifted=None):
        """Update virtual placement by one existing configured HOME -Y step."""
        if self.home_map is None or self.slot is None:
            return False
        if shifted is None:
            shifted = backoff_unoccupied_slots(
                self.home_map, self.virtual_settings, self.virtual_slots,
                self.occupied, self.slot)
        if shifted is None:
            return False
        old = self.virtual_slots[self.slot]['home_pose']['y']
        for key, value in shifted.items():
            # No coordinate of an actually delivered pallet changes.
            if not self.occupied.get(key, False):
                self.warehouse['slots'][key]['robot_drop_pose'] = dict(value['home_pose'])
        self.virtual_slots = shifted
        self.proposed_slots = dict(shifted)
        original = propose_virtual_warehouse(self.home_map, self.virtual_settings)
        self.warehouse_shift_towards_home_m = round(max(
            0.0, *[original[k]['home_pose']['y']-shifted[k]['home_pose']['y']
                   for k in shifted]), 3)
        self.warehouse_reason = 'LIVE_FRONT_OBSTACLE_HOME_Y_BACKOFF'
        self.warehouse_layout_verified = False  # a local observation, not a full map proof
        self.publish_warehouse_markers(force=True)
        self.emit('WAREHOUSE_BACKOFF_STEP: slot=%s old_y=%.3fm new_y=%.3fm '
                  'max_shift=%.3fm occupied_unchanged=1' % (
                      self.slot, old, shifted[self.slot]['home_pose']['y'],
                      self.warehouse_shift_towards_home_m))
        return True


    def map_pose_from_home(self, cfg):
        if (
            self.home_map is None
            or not finite_pose(cfg)
        ):
            return None

        return body_goal_to_map(
            *self.home_map,
            float(cfg['x']),
            float(cfg['y']),
            float(cfg['yaw'])
        )


    def rotation_swept_radius_m(self):
        calculated = automatic_swept_radius(
            self.virtual_settings, float(self.params('rotation_geometry_margin_m')))
        manual = float(self.params('search_rotation_radius_m'))
        if not math.isfinite(manual) or manual < 0.0:
            raise ValueError('INVALID_ROTATION_OVERRIDE')
        return max(calculated, manual)

