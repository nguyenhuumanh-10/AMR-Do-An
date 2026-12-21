"""Task-session inventory reset only.

SLAM owns map/pose graph; IEKF owns odometry. A START never resets their
frames, process, TF or ROS costmaps. This mixin coordinates mission-local
cleanup. The warehouse mixin owns HOME/slots; SLAM and IEKF stay independent.
"""

from robot_core.mission_progress import MissionProgress


class SessionBehaviorMixin:

    def begin_fresh_mission_session(self):
        """Forget mission-local goals, never restart SLAM or reset IEKF.

        A new HOME is captured from current map/TF by WarehouseBehaviorMixin.
        The existing SLAM map and continuous odom frame stay usable by Nav2.
        """

        # Preserve SLAM's live map and map revision; these do NOT belong to a task.
        # New HOME/slots are derived in the current map coordinate frame.
        self.reset_warehouse_coordinates_for_task()
        self.goods = None
        self.slot = None
        self.carrying = False
        self.mission = MissionProgress()
        self.explore_steps = 0
        self.explore_frontier_history = []
        self.explore_map_coverage_before = None
        self.explore_map_wait_started = 0.0
        self.search_steps_completed = 0
        self.search_round = 0
        self.source_search_exhausted = False
        self.survey_acc = None
        self.survey_items = []
        self.survey_current = None
        self.survey_started_at = 0.0
        self.survey_frame_stamp = None
        self.survey_pick_goods = None
        self.survey_road_axis_ready = False
        self.survey_road_axis_samples = []
        self.survey_road_last_scan_ns = 0
        self.survey_road_yaw_map = 0.0
        self.survey_road_yaw_odom = 0.0
        self.survey_lidar_cache.clear()
        self.survey_pairing_stats = {}
        self.raw_pallet_detections = None
        self.raw_pallet_stamp = None
        self.raw_pallet_received_at = 0.0
        self.raw_pallet_received_odom = None
        self.pick_lock2_bearing_odom = None
        self.pick_lidar_face_odom = None
        self.pick_lidar_rear_depth_m = None
        self.pick_lidar_samples = []
        self.pick_lidar_last_scan_ns = 0
        self.pick_lidar_acquire_started = 0.0
        self.pick_lidar_stage_count = 0
        self.pick_lidar_align_count = 0
        self.pick_lidar_stage_active = False
        self.pick_lidar_predock_face_odom = None
        self.pick_predock_goal_map = None
        self.pick_predock_goal_odom = None
        self.pick_predock_retry_scan_ns = None
        self.pick_lidar_direct_stage_target_odom = None
        self.pick_lidar_insert_target_odom = None
        self.pick_lidar_insert_started_odom = None
        self.pick_lidar_insert_distance_m = 0.0
        self.pick_lidar_insert_center_depth_m = 0.0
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
        self.pick_dock_rear_yaw_odom = None
        self.pick_dock_rear_observed_at = 0.0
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
        self.survey_direct_finish_at = 0.0
        self.survey_direct_next = None
        self.survey_direct_angular = 0.0
        self.pick_direct_spin_target_yaw = None
        self.pick_direct_spin_last_diag_at = 0.0
        self.precision_spin_goal_yaw = None
        self.precision_spin_next_state = None
        self.precision_spin_label = None
        self.survey_direct_home_yaw = None
        self.precision_home_sweep_origin_yaw = None
        self.explore_cancel_pending = False
        self.explore_cancel_sent_at = 0.0
        self.scan_tf_ok = False
        self.scan_time = 0.0
        self.survey_lidar_points_base = []
        self.survey_lidar_stamp_ns = 0
        self.survey_lidar_received_at = 0.0
        self.survey_lidar_points_time = 0.0
        self.front_scan_window.reset()
        self.retrace_trails = {'pick': [], 'drop': []}
        self.retrace_origin = None
        self.next_source_preview = None
        self.retrace_distance_m = 0.0
        self.retrace_last_diag_at = 0.0
        self.nav_view_start_map = None
        self.nav_view_cancel_pending = False
        self.nav_view_check_at = 0.0
        self.nav_feedback_logged_at = 0.0
        self.nav_progress_at = 0.0
        self.nav_best_distance_m = float('inf')
        self.nav_last_recovery_count = 0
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
        self.seen_pixel = None
        self.seen_stamp = None
        self.seen_count = 0
        self.home_sweep_finished = False
        self.home_sweep_seen = {'LEFT': False, 'RIGHT': False}
        self.home_sweep_observe_started = 0.0
        self.finish_started_at = 0.0
        self.emit('NEW_TASK_LOCAL_RESET: HOME/slots/inventory/scan/dock cleared; SLAM + IEKF retained')


