"""Regression for the actual lock2 Spin method without importing ROS2 on CI."""
import ast
import math
import pathlib
import types
import unittest


SOURCE = pathlib.Path(__file__).resolve().parents[2] / 'robot_pallet' / 'robot_pallet' / 'behaviors.py'
module = ast.parse(SOURCE.read_text(encoding='utf-8'))
cls = next(n for n in module.body if isinstance(n, ast.ClassDef) and n.name == 'PalletBehaviorMixin')
method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'begin_second_lock_realign')
extracted = ast.Module(body=[method], type_ignores=[])


class Goal:
    def __init__(self):
        self.target_yaw = 0.0
        self.time_allowance = types.SimpleNamespace(sec=0, nanosec=0)


space = {'math': math, 'Spin': types.SimpleNamespace(Goal=Goal), 'time': __import__('time')}
exec(compile(ast.fix_missing_locations(extracted), str(SOURCE), 'exec'), space)


class FakeTask:
    def __init__(self):
        self.active_action = None
        self.second_lock_realign_count = 0
        self.second_lock_realign_done = False
        self.second_lock_realign_nav2_cancel = False
        self.survey_current = {'source_id': 0}
        self.camera = None
        self.events = []
        self.sent = []
        self.state = 'WAIT_TARGET'

    def second_lock_camera_candidate(self, require_complete=False):
        return self.camera

    def second_lock_expected_source_bearing(self):
        # Nav2 travel yaw +63.85 deg, pallet bearing +20.08 deg.
        return (math.radians(20.08-63.85), 1.32)

    def stop_motion(self):
        pass

    def transition(self, state, message):
        self.state = state

    def emit(self, message):
        self.events.append(message)

    def send_action(self, kind, goal, next_state):
        self.sent.append((kind, goal.target_yaw, next_state))

    begin_second_lock_realign = space['begin_second_lock_realign']


class TestLock2Heading(unittest.TestCase):
    def test_initial_turn_uses_source_bearing_not_lidar_normal(self):
        task = FakeTask()
        self.assertTrue(task.begin_second_lock_realign())
        self.assertAlmostEqual(math.degrees(task.sent[0][1]), -43.77, delta=0.1)
        self.assertTrue(any('ACTIVE_SOURCE_BEARING' in x for x in task.events))

    def test_one_visible_yolo_trim_allowed_after_first_turn(self):
        task = FakeTask()
        self.assertTrue(task.begin_second_lock_realign())
        task.active_action = None
        task.camera = {'observed_bearing_rad': math.radians(-6.4)}
        self.assertTrue(task.begin_second_lock_realign())
        self.assertAlmostEqual(math.degrees(task.sent[1][1]), -6.4, delta=0.1)
        task.active_action = None
        self.assertFalse(task.begin_second_lock_realign())
        self.assertEqual(len(task.sent), 2)

    def test_full_yolo_target_skips_unnecessary_spin(self):
        task = FakeTask()
        task.camera = {'observed_bearing_rad': math.radians(15), 'complete': True}
        self.assertFalse(task.begin_second_lock_realign())
        self.assertEqual(task.sent, [])
        self.assertTrue(any('SECOND_LOCK_TARGET_VISIBLE' in e for e in task.events))

    def test_no_second_blind_spin_without_camera(self):
        task = FakeTask()
        self.assertTrue(task.begin_second_lock_realign())
        task.active_action = None
        self.assertFalse(task.begin_second_lock_realign())
        self.assertEqual(len(task.sent), 1)


if __name__ == '__main__':
    unittest.main()
