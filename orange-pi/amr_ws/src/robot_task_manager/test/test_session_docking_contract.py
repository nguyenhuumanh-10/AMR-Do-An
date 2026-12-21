"""Contract checks that do not require ROS nodes or motors to move.

C++ checks are *structural*, not substitutes for colcon/C++ compilation.
"""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]


class _Clock:
    def now(self):
        return SimpleNamespace(nanoseconds=123)


class _Cache:
    def __init__(self):
        self.cleared = False

    def clear(self):
        self.cleared = True

    def reset(self):
        self.cleared = True


class TestIntegrationContract(unittest.TestCase):
    def test_start_resets_tasks_not_slam_or_iekf(self):
        from robot_session.behaviors import SessionBehaviorMixin

        class Dummy(SessionBehaviorMixin):
            def __init__(self):
                self.latest_map = object()
                self.map_last_seen = 41
                self.map_revision = 7
                self.map_last_check = 0
                self.warehouse_reset_count = 0
                self.warehouse = {
                    'observation_pose_home': {},
                    'slots': {k: {'robot_drop_pose': {}}
                              for k in ('A11', 'A21', 'B11', 'B21')},
                }
                self.survey_lidar_cache = _Cache()
                self.front_scan_window = _Cache()
                self.events = []

            def get_clock(self):
                return _Clock()

            def params(self, name):
                assert name == 'mission_required_deliveries'
                return 4

            def publish_warehouse_markers(self, force=False):
                assert force

            def emit(self, text):
                self.events.append(text)

        source = (ROOT/'robot_warehouse/robot_warehouse/behaviors.py').read_text()
        tree = ast.parse(source)
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                   and n.name == 'WarehouseBehaviorMixin')
        fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef)
                  and n.name == 'reset_warehouse_coordinates_for_task')
        ns = {}
        exec(compile(ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[])),
                     '<warehouse_owned_method>', 'exec'), ns)
        Dummy.reset_warehouse_coordinates_for_task = ns['reset_warehouse_coordinates_for_task']
        d = Dummy()
        last_map = d.latest_map
        d.begin_fresh_mission_session()
        self.assertIs(d.latest_map, last_map)
        self.assertEqual(d.map_revision, 7)
        self.assertEqual(d.map_last_seen, 41)
        self.assertIsNone(d.home_map)
        self.assertIsNone(d.pick_dock_goal_odom)
        self.assertFalse(hasattr(d, 'session_reset_phase'))
        self.assertTrue(d.survey_lidar_cache.cleared)
        self.assertTrue(d.front_scan_window.cleared)
        self.assertEqual(d.warehouse_reset_count, 1)
        self.assertIn('SLAM + IEKF retained', d.events[-1])

    def test_no_task_reset_or_process_kill_ownership(self):
        roots = ['robot_session', 'robot_task_manager', 'robot_warehouse']
        text = '\n'.join('\n'.join(
            p.read_text() for p in (ROOT/pkg).rglob('*.py')
            if 'test' not in p.parts) for pkg in roots)
        for forbidden in ('os.kill(', 'SIGTERM', 'iekf_reset_cli',
                          'fresh_mission_reset_tick(', 'on_new_session_map('):
            self.assertNotIn(forbidden, text, forbidden)
        slam = (ROOT/'robot_slam/config/slam_online.yaml').read_text()
        self.assertIn('mode: mapping', slam)
        self.assertIn('scan_topic: /scan_filtered', slam)

    def test_actual_pallet_depth_method_nominal_and_wall_limit(self):
        source = (ROOT/'robot_pallet/robot_pallet/behaviors.py').read_text()
        tree = ast.parse(source)
        klass = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                     and n.name == 'PalletBehaviorMixin')
        fn = next(n for n in klass.body if isinstance(n, ast.FunctionDef)
                  and n.name == 'pick_rear_gap_center_depth')
        module = ast.Module(body=[fn], type_ignores=[])
        ns = {}
        exec(compile(ast.fix_missing_locations(module), '<pallet_method>', 'exec'), ns)
        method = ns['pick_rear_gap_center_depth']
        robot = SimpleNamespace(
            pick_lidar_rear_depth_m=None,
            params=lambda k: {'pick_lidar_forward_from_base_m': .105,
                              'pick_rear_post_target_lidar_gap_m': 0.0,
                              'front_edge_x_m': .15,
                              'pick_lidar_wall_margin_m': .02}[k])
        depth = method(robot, .30, .15)
        self.assertAlmostEqual(depth, .195)
        self.assertAlmostEqual(.30 - depth - .105, 0.0)
        robot.pick_lidar_rear_depth_m = .60
        self.assertAlmostEqual(method(robot, .30, .15), .195)
        robot.pick_lidar_rear_depth_m = .29
        self.assertIsNone(method(robot, .30, .15))

    def test_publisher_subscriber_one_rear_target(self):
        rt = (ROOT/'robot_task_manager/robot_task_manager/runtime.py').read_text()
        cpp = (ROOT/'opennav_docking/opennav_docking/src/controller.cpp').read_bytes().decode('latin1')
        hdr = (ROOT/'opennav_docking/opennav_docking/include/opennav_docking/controller.hpp').read_bytes().decode('latin1')
        pallet = (ROOT/'robot_pallet/robot_pallet/behaviors.py').read_text()
        cfg = (ROOT/'robot_pallet/config/nav2_pallet_docking.yaml').read_text()
        topic = '/robot_task/pallet_rear_target_gap'
        for s in (rt, cpp, hdr, cfg):
            self.assertIn(topic, s)
        self.assertIn('pick_dock_target_gap_pub.publish(', pallet)
        self.assertIn('onPalletRearTarget(', cpp)
        self.assertIn('std::abs(gap - target_gap)', cpp)
        self.assertIn('remaining = rear_gap - target_gap', cpp)
        self.assertIn('pallet_rear_target_gap_m_ = pallet_rear_initial_target_gap_m_', cpp)
        self.assertIn('fixed_frame_, base_frame_, rclcpp::Time(0)', cpp)
        self.assertIn('Float64', hdr)

    def test_mission_docking_only_one_velocity_owner(self):
        pallet = (ROOT/'robot_pallet/robot_pallet/behaviors.py').read_text()
        mission = (ROOT/'robot_task_manager/robot_task_manager/mission.py').read_text()
        self.assertIn("self.active_action = 'dock_trial'", pallet)
        self.assertIn("self.mode_pub.publish(String(data='DOCK_NAV2'))", pallet)
        self.assertIn("self.state == 'PICK_LIDAR_DOCK_INSIDE'", mission)
        self.assertIn("mode = 'DOCK_NAV2'", mission)
        self.assertNotIn('fresh_mission_reset_tick', mission)


if __name__ == '__main__':
    unittest.main()
