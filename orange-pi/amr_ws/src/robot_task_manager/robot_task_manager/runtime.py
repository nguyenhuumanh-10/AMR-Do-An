"""Runtime setup, ROS interfaces and state initialization for the task coordinator.

Methods moved unchanged from the 2026-11-15 amr_ws task source.
No additional ROS node or velocity publisher is created by this file.
"""

import math
from pathlib import Path
from collections import deque
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses, Spin, BackUp, DriveOnHeading
from nav2_msgs.msg import SpeedLimit
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from visualization_msgs.msg import MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger, SetBool
from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException
)
from robot_pallet.lidar_front_geometry import inspect_forward_scan, ForwardScanWindow
from robot_core.mission_progress import MissionProgress
try:
    from opennav_docking_msgs.action import DockRobot
except ImportError:
    DockRobot = None  # OpenNav optional, preserving original runtime behavior


class TaskRuntimeMixin:

    def __init__(self):
        super().__init__('robot_task_manager')

        package_share = Path(__file__).resolve().parent.parent

        defaults = {
            'warehouse_config_file': str(
                Path(get_package_share_directory('robot_warehouse')) / 'config/warehouse.yaml'
            ),
            'stamped_cmd_vel': False,
            'motion_enabled': False,
            'startup_auto_empty_enabled': True,
            'startup_auto_home_from_top': False,
            'demo_assume_empty_warehouse_on_boot': True,
            'warehouse_use_known_free_demo': False,
            'warehouse_goal_guided_explore': False,
            'warehouse_explore_max_steps': 8,
            'warehouse_explore_stall_replan_s': 20.0,  # replan a frontier stalled by Nav2, not a mission fault
            'pickup_backout_distance_m': 0.40,
            'pickup_left_spin_rad': math.pi / 2,
            'supervised_maneuver_max_s': 35.0,
            'require_rear_clearance_confirmation': True,  # Legacy manual service, optional
            'demo_auto_bounded_retrace': True,  # Controlled student demonstration
            'demo_retrace_cruise_mps': 0.080,  # bounded by ScanGuard's existing 0.08 m/s limit
            'demo_retrace_lookahead_m': 0.16,
            'demo_retrace_angular_max_rad_s': 0.12,
            'demo_retrace_accel_mps2': 0.10,
            'demo_retrace_goal_tolerance_m': 0.027,
            'pick_view_observe_timeout_s': 2.0,
            'pick_identity_confirm_frames': 3,
            'mission_spin_early_accept_deg': 4.0,  # +/-4deg early handoff, no trim
            'survey_spin_early_accept_deg': 3.0,  # retained for other Nav2 spins
            'survey_right_deg': 45.0,
            'survey_direct_angular_rad_s': 0.20,  # rad/s ceiling for IEKF-closed-loop survey
            'vision_timeout_s': 0.75,
            'scan_timeout_s': 0.6,
            'nav_timeout_s': 0.0,
            'docking_timeout_s': 18.0,
            # One short Nav2 BackUp can recover a complete YOLO view BEFORE Lock2.
            'pick_local_hop_m': 0.23,
            'rotation_geometry_margin_m': 0.10,
            'dock_max_v': 0.035,
            'dock_max_w': 0.20,
            'pick_dock_odom_center_tolerance_m': 0.040,  # same existing 4cm finish gate; never widen
            'pick_dock_odom_finish_speed_mps': 0.030,  # minimum practical creep speed for final odom insertion
            'pick_rear_post_target_lidar_gap_m': 0.0,  # LiDAR axial projection at the verified Pn rear-post plane
            'pick_rear_finish_axis_tolerance_m': 0.010,  # 1cm docking axial precision before lift
            'pick_rear_finish_lateral_tolerance_m': 0.020,  # 2cm docking side precision
            'pick_lidar_forward_from_base_m': 0.105,  # real forward displacement, scan points already base_link
            'pick_fast_spin_rad_s': 0.30,  # direct left turn after successful PICK reverse, no Nav2 collision checks
            'pick_fast_spin_accept_deg': 0.72,  # legacy parameter retained; precision spin uses 0.8% of commanded turn
            'min_clear_front_m': 0.12,
            'front_edge_x_m': 0.15,
            'rear_edge_x_m': -0.15,
            'frame_half_width_m': 0.10,
            'body_half_width_m': 0.139,  # measured overall width incl. wheels: 0.278m
            'pick_lidar_wall_margin_m': 0.020,  # inside clearance to a detected rear wall
                        'mission_finish_on_empty_scan': True,
            'home_final_sweep_angle_deg': 30.0,
            'home_final_sweep_observe_s': 1.5,
            'home_final_sweep_yaw_tolerance_deg': 8.0,
            'front_corridor_half_width_m': 0.14,
            'front_clearance_operational_enabled': False,
            'lidar_temporal_required_scans': 4,
            'lidar_temporal_max_spread_m': 0.35,
            'backout_distance_m': 0.50,
            'backout_speed_mps': 0.025,
            # Task-aware Nav2 path speed limits (m/s).
            # Frozen source identity / delivered-warehouse rejection gates.
            'pick_warehouse_exclusion_radius_m': 0.55,
            'return_spin_rad': math.pi,
            'search_rotate_enabled': False,
            'search_step_rad': 0.1745329252,  # 10 deg left per step
            'search_max_steps': 9,
            'search_observe_s': 1.5,
            'search_rotation_radius_m': 0.0,  # REQUIRED measured swept radius
            'search_track_tolerance_px': 60.0,
            # The left boundary is +45deg from HOME; search then continues toward the right.
            'initial_survey_camera_fx_px': 764.583,
            'initial_survey_camera_cx_px': 292.832,
            'initial_pick_observe_s': 0.25,
            'initial_pick_view_standoff_m': 1.10,  # outside view; not the LiDAR insertion stage


            'nav2_pick_docking_trial_enabled': True,  # DockRobot controls approach AND insertion under Pn
            'fixed_map_frame': 'map',
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        # All Nav2 speeds and marker-free approach settings have ONE source:
        # config/task_params.yaml. No mismatching Python defaults.
        required_yaml_params = (
            'nav_speed_normal_mps', 'nav_speed_pick_approach_mps',
            'nav_speed_warehouse_mps',
            'pick_lidar_standoff_m', 'pick_lidar_insert_speed_mps',
            'pick_lidar_acquire_timeout_s',
        )
        for name in required_yaml_params:
            p = self.declare_parameter(name)
            if p.value is None:
                raise RuntimeError('MISSING_REQUIRED_YAML_PARAMETER: ' + name)

        self.params = lambda n: self.get_parameter(n).value

        config_file = Path(
            str(self.params('warehouse_config_file'))
        ).expanduser()

        if not config_file.exists():
            raise RuntimeError(
                'Warehouse config missing: ' + str(config_file)
            )

        with config_file.open(encoding='utf-8') as f:
            self.warehouse = yaml.safe_load(f)

        if not isinstance(self.warehouse, dict):
            raise RuntimeError('Invalid warehouse config')

        # Session-only storage. No restored pallet identity/occupancy, HOME
        # pose, or mission phase is trusted across a reboot.
        # Session-only storage
        # and zone discovery. Never inherit old placements/occupancy as truth.
        self.occupied = {name: False for name in ('A11', 'A21', 'B11', 'B21')}
        self.stock_reviewed = False
        self.virtual_settings = dict(self.warehouse.get('virtual_warehouse', {}))
        self.warehouse_ready = False
        self.warehouse_layout_verified = False
        self.explore_steps = 0
        self.explore_frontier_history = []
        self.explore_map_coverage_before = None
        self.explore_map_wait_started = 0.0
        self.warehouse_reason = 'WAIT_MAP_AND_STABLE_HOME'
        self.virtual_slots = {}
        self.proposed_slots = {}  # non-actionable preview at HOME Y+1.50m
        self.warehouse_shift_towards_home_m = None
        self.latest_map = None
        self.map_last_seen = 0.0
        self.map_revision = 0
        self.validated_map_revision = -1
        self.warehouse_validated_at = 0.0
        self.map_last_check = 0.0
        self.home_stability_samples = []
        self.home_last_check = 0.0
        self.map_stale_limit_s = 15.0
        self.warehouse_reset_count = 0
        self.marker_last_pub = 0.0

        # Trang thai nhiem vu
        self.state = 'IDLE'
        self.reason = ''

        # Trang thai ESP32
        self.status_time = 0.0
        self.wheel_odom_seen_at = 0.0
        self.wheel_odom_yaw = None
        self.wheel_odom_w = None
        self.wheel_odom_v = None
        self.nav2_verify_deadline = 0.0
        self.nav2_verify_last_stamp = 0.0
        self.nav2_verify_last_yaw = None
        self.nav2_verify_stable_samples = 0
        self.nav_ready = False
        self.bridge_connected = False
        self.bridge_base_age_ms = -1
        self.bridge_error = ''

        # Vision

        self.seen_pixel = None
        self.seen_count = 0
        self.seen_stamp = None


        # Hang va kho
        self.goods = None
        self.slot = None
        self.carrying = False
        self.mission = MissionProgress()
        self.finish_started_at = 0.0
        self.home_sweep_observe_started = 0.0
        self.home_sweep_finished = False
        self.home_sweep_seen = {'LEFT': False, 'RIGHT': False}

        # HOME
        self.home_map = None
        # Each trip freezes ONE source selected on left-to-right survey.
        # HOME Y descending defines leftmost among the observed sources.
        self.survey_acc = None
        self.survey_items = []
        self.survey_current = None
        self.survey_started_at = 0.0
        self.survey_frame_stamp = None
        self.raw_pallet_detections = None
        self.raw_pallet_stamp = None
        self.raw_pallet_received_at = 0.0
        # Pose sampled when image arrives: optional fallback for delayed TF.
        self.raw_pallet_received_odom = None
        self.pick_lock2_bearing_odom = None
        self.pick_lidar_face_odom = None
        self.pick_lidar_rear_depth_m = None
        self.pick_lidar_samples = []
        self.pick_lidar_last_scan_ns = 0
        self._locked_map_tf_fallback_noted = False
        self.pick_lidar_acquire_started = 0.0
        self.pick_lidar_stage_count = 0
        self.pick_lidar_align_count = 0
        self.pick_lidar_stage_active = False
        # LiDAR may verify the locked pallet while Nav2 is still staging.
        # Handoff waits for Nav2's terminal result before starting DockRobot.
        self.pick_lidar_predock_face_odom = None
        self.pick_predock_goal_map = None
        self.pick_predock_goal_odom = None
        self.pick_predock_retry_scan_ns = None
        self.pick_lidar_direct_stage_target_odom = None
        self.pick_lidar_insert_target_odom = None
        self.pick_lidar_insert_started_odom = None
        self.pick_lidar_insert_distance_m = 0.0
        self.pick_lidar_insert_center_depth_m = 0.0
        self.pick_dock_anchor_odom = None  # frozen Pn identity, odom
        # Each physical FRONT leg is frozen in map and its odom companion.
        # The odom copy lets DockRobot track without requiring map TF on every
        # scan; neither pair changes when the AMR turns or drives under Pn.
        self.pick_locked_front_legs_map = None
        self.pick_locked_front_legs_odom = None
        self.pick_locked_front_leg_source_id = None
        self.pick_dock_goal_odom = None  # updated center target, odom
        # Last source-verified LiDAR inner-edge corridor in frozen odom.
        # Continues as an odom reference if pallet legs become occluded.
        self.pick_dock_corridor_odom = None
        self.pick_dock_front_face_odom = None
        self.pick_dock_front_scan_ns = 0
        self.pick_dock_front_observed_at = 0.0
        self.pick_dock_rear_inner_axis_odom = None
        self.pick_dock_last_scan_ns = 0
        self.pick_dock_last_pose_at = 0.0
        self.pick_dock_last_measurement_at = 0.0
        self.pick_dock_rear_last_diag_at = 0.0
        self.pick_dock_rear_seen_count = 0
        self.pick_dock_rear_mid_odom = None
        self.pick_dock_rear_yaw_odom = None
        self.pick_dock_rear_observed_at = 0.0
        self.pick_dock_rear_scan_ns = 0
        self.pick_dock_rear_gate_pose = None
        self.pick_dock_rear_gate_ns = 0
        self.pick_dock_gate_action_start_ns = 0
        self.survey_direct_finish_at = 0.0
        self.survey_direct_next = None
        self.survey_direct_angular = 0.0
        self.pick_dock_track_reason = 'WAIT_START'
        self.pick_camera_last_assist = 'NOT_VISIBLE'
        self.pick_dock_source_id = None
        self.pick_dock_last_diag_at = 0.0
        self.pick_dock_feedback_diag_at = 0.0
        self.pick_dock_phase = 'IDLE'
        self.pick_dock_begin_odom = None
        self.pick_dock_odom_finish_since = 0.0
        self.pick_dock_odom_finish_allow_s = 0.0
        self.pick_dock_odom_finish_last_diag_at = 0.0
        # Task owns only task state; SLAM and IEKF keep their own lifecycle.
        # Bounded timestamped base-frame scan cache for image/LiDAR association.
        self.survey_lidar_cache = deque(maxlen=40)
        self.survey_pairing_stats = {}
        self.survey_road_axis_ready = False
        self.survey_road_axis_samples = []
        self.survey_road_last_scan_ns = 0
        self.survey_road_yaw_map = 0.0
        self.survey_road_yaw_odom = 0.0  # Captured diagnostic only, not a live goal
        self.survey_pick_goods = None
        self.survey_stage_odom_start = None
        self.survey_stage_distance_m = 0.0
        self.survey_stage_started = 0.0
        self.search_steps_completed = 0
        # SECOND_LOCK_DIRECT_CAMERA_REACQUIRE_V1
        self.second_lock_backoff_origin = None
        self.second_lock_backoff_distance_m = 0.0
        self.second_lock_backoff_started_at = 0.0
        self.second_lock_backoff_count = 0
        self.second_lock_realign_origin_yaw = None
        self.second_lock_realign_started_at = 0.0
        self.second_lock_realign_done = False
        self.second_lock_realign_nav2_cancel = False
        self.second_lock_realign_count = 0  # At most two directed attempts before Lock2
        self.second_lock_spin_seen_count = 0
        self.second_lock_spin_last_stamp = None
        self.second_lock_spin_seen_pixel = None
        self.second_lock_yolo_diag_at = 0.0
        self.search_observe_started = 0.0
        self.search_round = 0
        self.source_search_exhausted = False
        self.search_phase = "RESET"
        self.search_center_started = 0.0
        self.rotation_clearance_ok = False

        # Docking
        self.pick_dock_started = 0.0
        self.close_count = 0

        # LiDAR
        self.scan_time = 0.0
        self.front_clear = None
        self.front_clear_verified = False
        self.front_lidar_diagnostic = {}
        self.guard_front_at = 0.0
        self.guard_front_valid = False
        self.guard_front_clear_m = None
        self.last_lidar_header_ns = None
        self.front_scan_window = ForwardScanWindow(
            required_scans=int(self.params('lidar_temporal_required_scans')),
            max_spread_m=float(self.params('lidar_temporal_max_spread_m')),
        )
        self.scan_tf_ok = False
        self.rear_clear_confirmed = False

        # Lift
        self.lift_started = False
        self.lift_request_pending = False
        self.lift_command_started_at = 0.0
        self.bridge_cargo = 'UNKNOWN'
        self.bridge_lift_pos = 'UNKNOWN'
        self.bridge_nav_off_ack = False

        # Demo policy: EMPTY at MIN is assumed at a fresh launch.
        # A TOP limit cannot prove absence of a pallet after power loss.
        self.startup_phase = 'WAIT_LINK'
        # START is the operator's permission to initialize the empty demo
        # session. No lift homing or NAV motion is started before START.
        self.startup_start_requested = False
        self.startup_mission_wait_reason = ''
        self.startup_nav_off_requested = False
        self.startup_nav_off_requested_at = 0.0
        self.startup_command_time = 0.0
        self.startup_error = ''
        self.nav_enable_requested = False
        self.nav_enable_requested_at = 0.0
        self.rear_clear_checked_at = 0.0
        self.supervised_maneuver_kind = 'NONE'
        self.pick_direct_spin_target_yaw = None
        self.pick_direct_spin_last_diag_at = 0.0
        # One IEKF-based angular controller for survey, pick, return and HOME sweeps.
        # Capture absolute HOME headings so opposite turns do not accumulate error.
        self.precision_spin_goal_yaw = None
        self.precision_spin_next_state = None
        self.precision_spin_label = None
        self.precision_spin_tolerance_rad = 0.0
        self.precision_spin_max_w = 0.0
        self.precision_spin_last_cmd = 0.0
        self.precision_spin_last_tick = 0.0
        self.precision_spin_last_measure_at = 0.0
        self.precision_spin_last_measure_yaw = None
        self.precision_spin_omega = 0.0
        self.precision_spin_settled_samples = 0
        self.precision_spin_last_diag_at = 0.0
        self.survey_direct_home_yaw = None
        self.precision_home_sweep_origin_yaw = None
        # Nav2 action must confirm cancel before picking another frontier.
        self.explore_cancel_pending = False
        self.explore_cancel_sent_at = 0.0
        # IEKF / odom breadcrumb trails for the last approach to Pn and slot.
        # Reversing holds one IEKF axis; recorded travel is availability evidence.
        self.retrace_trails = {'pick': [], 'drop': []}
        self.retrace_origin = None
        self.next_source_preview = None
        self.retrace_distance_m = 0.0
        self.retrace_last_diag_at = 0.0

        # Nav2 actions
        self.drive_client = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.nav_through_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')

        self.spin_client = ActionClient(
            self,
            Spin,
            'spin'
        )

        # Dedicated Nav2 Spin server for visual survey/fine alignment.
        # Task Manager selects it; Nav2 still generates the actual cmd_vel.
        self.survey_spin_client = ActionClient(
            self,
            Spin,
            'survey_spin'
        )

        self.back_client = ActionClient(
            self,
            BackUp,
            'backup'
        )

        # ESP32 services
        self.bridge_stop_cli = self.create_client(
            Trigger,
            '/robot_base/stop'
        )

        self.bridge_nav_off_cli = self.create_client(
            SetBool,
            '/robot_base/enable_nav'
        )

        self.bridge_lift_cli = self.create_client(
            SetBool,
            '/robot_base/lift_move'
        )
        self.bridge_lift_arm_cli = self.create_client(
            Trigger, '/robot_base/lift_arm'
        )
        self.bridge_carry_cli = self.create_client(
            Trigger, '/robot_base/lift_confirm_carry'
        )
        self.bridge_setdown_cli = self.create_client(
            Trigger, '/robot_base/lift_confirm_setdown'
        )
        self.bridge_nav_on_cli = self.bridge_nav_off_cli

        self.survey_spin_goal_yaw_odom = None
        self.nav2_spin_driver = None
        self.nav2_spin_label = None
        self.nav2_spin_early_cancel_pending = False
        self.survey_spin_trim_attempts = 0
        self.nav2_verify_kind = None
        self.nav2_verify_at = 0.0
        self.nav2_verify_next = ''
        self.goal_handle = None
        self.active_action = None
        self.action_started = 0.0

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Publishers
        self.mode_pub = self.create_publisher(
            String,
            '/robot_task/motion_mode',
            10
        )
        # Existing Task Manager alone emits the scoped reverse/spin mode.
        # One operator START authorizes the controlled demo; no rear scan is assumed.
        self.supervised_pub = self.create_publisher(
            String, '/robot_task/supervised_maneuver', 10
        )

        self.diag_cmd_pub = self.create_publisher(
            String, '/robot_base/diagnostic_cmd', 10
        )

        self.status_pub = self.create_publisher(
            String,
            '/robot_task/status',
            10
        )

        self.event_pub = self.create_publisher(
            String,
            '/robot_task/events',
            10
        )
        self.vision_focus_pub = self.create_publisher(
            String, '/robot_task/vision_focus', 10)

        # Nav2 Controller Server speed_limit input. Task Manager chooses only
        # the profile; DWB/Nav2 still computes v,w every control cycle.
        self.nav_speed_limit_pub = self.create_publisher(
            SpeedLimit, '/robot_task/nav_speed_limit', 10)
        self.nav_speed_profile = 'NONE'
        self.nav_speed_limit_mps = 0.0
        # Diagnostics: distinguish a slow Nav2 path from Task Manager waiting.
        self.nav_feedback_logged_at = 0.0
        self.nav_progress_at = 0.0
        self.nav_best_distance_m = float('inf')
        self.nav_last_recovery_count = 0
        # ROI observation: Nav2 still owns the first path. Handoff to YOLO
        # is permitted only inside the frozen source's camera-view zone.
        self.nav_view_start_map = None
        self.nav_view_cancel_pending = False
        self.nav_view_check_at = 0.0
        self.nav_initial_goal_distance_m = float('nan')
        self.source_reject_emit_at = 0.0


        # RViz2: transient-local full MarkerArray for late subscribers on VM.
        self.virtual_warehouse_pub = self.create_publisher(
            MarkerArray,
            '/robot_task/virtual_warehouse_markers',
            QoSProfile(depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )

        self.stamped = bool(
            self.params('stamped_cmd_vel')
        )

        self.dock_pub = self.create_publisher(
            TwistStamped if self.stamped else Twist,
            '/robot_task/dock_cmd',
            10
        )

        # DockRobot continuously receives the selected Pn pallet-center goal
        # (odom). The publishing timer is independent from new scan detection.
        self.pick_dock_pose_pub = self.create_publisher(
            PoseStamped, '/robot_task/pallet_dock_pose', 10)
        # Publish the same frozen LiDAR FRONT face as a pose for OpenNav's
        # single controller. This is geometry only, never a second cmd_vel.
        self.pick_dock_face_pub = self.create_publisher(
            PoseStamped, '/robot_task/pallet_dock_face', 10)
        # Only the two LiDAR REAR posts belonging to frozen ACTIVE Pn.
        # OpenNav uses this pose for its second docking phase and final result.
        self.pick_dock_rear_pub = self.create_publisher(
            PoseStamped, '/robot_task/pallet_dock_rear', 10)
        self.pick_dock_rear_axis_pub = self.create_publisher(
            PoseStamped, '/robot_task/pallet_dock_rear_axis', 10)
        # One measured rear-gap setpoint, derived from the SAME inset as
        # the odom lift-center goal. A rear-wall limit must not create
        # conflicting acceptance targets in OpenNav and Task Manager.
        self.pick_dock_target_gap_pub = self.create_publisher(
            Float64, '/robot_task/pallet_rear_target_gap', 10)
        self.pick_dock_corridor_pub = self.create_publisher(
            String, '/robot_task/pallet_lidar_corridor', 10)
        self.pick_dock_client = (ActionClient(self, DockRobot, '/dock_robot')
                                 if DockRobot is not None else None)

        # Subscribers
        # The one OpenNav controller owns the FRONT -> REAR phase boundary.
        self.create_subscription(
            PoseStamped, '/robot_task/pallet_rear_gate', self.on_pallet_rear_gate,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(NavPath, '/plan', self.on_nav_plan, 10)
        # Raw YOLO boxes for source inventory and one-time second lock.
        self.create_subscription(String, '/vision/detections',
                                 self.on_survey_detections, 10)


        self.create_subscription(
            String, '/safety/lidar_guard_detail', self.on_guard_front, 10
        )

        self.create_subscription(
            String,
            '/robot_base/status',
            self.on_bridge_status,
            10
        )

        self.create_subscription(
            Odometry, '/wheel/odom', self.on_wheel_odom,
            qos_profile_sensor_data)

        self.create_subscription(
            String,
            '/robot_base/lift_status',
            self.on_lift_status,
            10
        )

        self.create_subscription(
            LaserScan,
            '/scan',
            self.on_scan,
            qos_profile_sensor_data
        )

        self.create_subscription(
            OccupancyGrid,
            '/map',
            self.on_map,
            QoSProfile(depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )

        # Services cua package nhiem vu
        self.create_service(
            Trigger,
            '/robot_task/start',
            self.on_start
        )

        self.create_service(
            Trigger,
            '/robot_task/stop',
            self.on_stop
        )

        self.create_service(
            Trigger,
            '/robot_task/lift_step',
            self.on_lift_step
        )

        self.create_service(
            Trigger,
            '/robot_task/confirm_pick',
            self.on_confirm_pick
        )

        self.create_service(
            Trigger,
            '/robot_task/confirm_drop',
            self.on_confirm_drop
        )

        self.create_service(
            Trigger,
            '/robot_task/confirm_rear_clear',
            self.on_confirm_rear_clear
        )

        self.create_service(
            Trigger,
            '/robot_task/confirm_stock',
            self.on_confirm_stock
        )

        # Reset is safe only in IDLE with motor motion still disabled.
        self.create_service(
            Trigger,
            '/robot_task/reset_virtual_warehouse',
            self.on_reset_virtual_warehouse
        )

        self.create_timer(0.05, self.tick)
        self.create_timer(0.10, self.dock_trial_pose_heartbeat)

        self.get_logger().info(
            'Task manager initialized; automatic session readiness, explicit mission START.'
        )
