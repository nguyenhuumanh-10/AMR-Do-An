"""Offline contract tests; no ROS graph or robot is simulated here."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor

spec = importlib.util.spec_from_file_location('auto_start', Path(__file__).parents[1] / 'scripts' / 'amr_auto_start.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class TestAutoStart(unittest.TestCase):
    def test_all_nodes(self):
        self.assertFalse(module.missing_nodes([(n, '/') for n in module.EXPECTED_NODES]))

    def test_missing_navigation_component(self):
        self.assertEqual(module.missing_nodes([(n, '/') for n in module.EXPECTED_NODES if n != 'docking_server']), {'docking_server'})

    def test_wrong_namespace(self):
        self.assertIn('robot_task_manager', module.missing_nodes([('robot_task_manager', '/other')]))

    def test_claim_once_across_sessions(self):
        with tempfile.TemporaryDirectory() as folder:
            marker = Path(folder) / 'claim'
            self.assertTrue(module.claim_start(marker))
            self.assertFalse(module.claim_start(marker))
            self.assertEqual(marker.read_text(), 'START_REQUESTED\n')

    def test_concurrent_claim(self):
        with tempfile.TemporaryDirectory() as folder:
            marker = Path(folder) / 'claim'
            with ThreadPoolExecutor(max_workers=8) as executor:
                self.assertEqual(sum(executor.map(lambda _: module.claim_start(marker), range(20))), 1)

if __name__ == '__main__':
    unittest.main()
