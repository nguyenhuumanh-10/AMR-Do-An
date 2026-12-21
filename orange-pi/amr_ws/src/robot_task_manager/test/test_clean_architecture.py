"""Static architecture regression tests: one owner, no task compatibility wrappers."""
import ast
from collections import defaultdict
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]
TASK = ROOT / 'robot_task_manager' / 'robot_task_manager'


class TestCleanArchitecture(unittest.TestCase):
    def test_only_four_files_in_task(self):
        names = {f.name for f in TASK.glob('*.py')}
        self.assertEqual(names, {'__init__.py', 'task_manager.py', 'runtime.py', 'mission.py'})

    def test_entrypoint_has_no_computation_methods(self):
        entry = ast.parse((TASK / 'task_manager.py').read_text(encoding='utf-8'))
        node = next(c for c in entry.body if isinstance(c, ast.ClassDef)
                    and c.name == 'RobotTaskManager')
        self.assertFalse([c for c in node.body if isinstance(c, ast.FunctionDef)])

    def test_method_name_ownership_is_unique(self):
        pathnames = [
            'robot_task_manager/robot_task_manager/runtime.py',
            'robot_task_manager/robot_task_manager/mission.py',
            'robot_nav/robot_nav/task_navigation.py',
            'robot_base_io/robot_base_io/behaviors.py',
            'robot_session/robot_session/behaviors.py',
            'robot_pallet/robot_pallet/task_handoff.py',
            'robot_motion_controller/robot_motion_controller/behaviors.py',
            'robot_warehouse/robot_warehouse/behaviors.py',
            'robot_warehouse/robot_warehouse/warehouse_routes.py',
            'robot_nav/robot_nav/behaviors.py',
            'robot_survey/robot_survey/behaviors.py',
            'robot_pallet/robot_pallet/behaviors.py',
        ]
        methods = defaultdict(list)
        for rel in pathnames:
            for c in ast.parse((ROOT / rel).read_text(encoding='utf-8')).body:
                if isinstance(c, ast.ClassDef):
                    for fn in c.body:
                        if isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
                            methods[fn.name].append(rel)
        duplicates = {name: files for name, files in methods.items() if len(files) > 1}
        self.assertFalse(duplicates, duplicates)
        self.assertIn('precision_spin_tick', methods)
        self.assertIn('nav_to_slot', methods)
        self.assertIn('begin_fresh_mission_session', methods)

    def test_no_duplicate_exploration(self):
        self.assertFalse((ROOT / 'robot_exploration').exists())
        self.assertTrue((ROOT / 'robot_nav' / 'robot_nav' / 'frontier.py').exists())

    def test_ascii_rotation_profile_and_valid_python(self):
        rot = ROOT / 'robot_motion_controller' / 'robot_motion_controller' / 'rotation_profile.py'
        payload = rot.read_bytes()
        self.assertTrue(payload.isascii())
        compile(payload, str(rot), 'exec')


if __name__ == '__main__':
    unittest.main()
