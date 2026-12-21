"""Offline checks: exploration is a navigation function, not another mission."""
from pathlib import Path
import ast
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]

class TestIntegratedNavigation(unittest.TestCase):
    def test_no_separate_exploration_package(self):
        self.assertFalse((ROOT / 'robot_exploration').exists())
        self.assertTrue((ROOT / 'robot_nav/robot_nav/frontier.py').is_file())
        self.assertTrue((ROOT / 'robot_nav/robot_nav/behaviors.py').is_file())

    def test_nav_only_owns_frontier_method(self):
        code = (ROOT / 'robot_nav/robot_nav/behaviors.py').read_text()
        self.assertIn('def start_warehouse_explore(self, reason):', code)
        self.assertNotIn('create_publisher(', code)
        self.assertNotIn('class Node', code)
        self.assertIn("self.send_action('nav'", code)

    def test_task_uses_nav_behavior_and_not_exploration_node(self):
        code = (ROOT / 'robot_task_manager/robot_task_manager/task_manager.py').read_text()
        self.assertIn('from robot_nav.behaviors import ExplorationBehaviorMixin', code)
        nav_code=(ROOT / 'robot_nav/robot_nav/behaviors.py').read_text()
        self.assertIn('from robot_nav.frontier import goal_directed_frontier', nav_code)
        self.assertNotIn('robot_exploration.', code)

    def test_nav_python_is_installed_with_ros_package(self):
        cm = (ROOT / 'robot_nav/CMakeLists.txt').read_text()
        self.assertIn('ament_python_install_package(${PROJECT_NAME})', cm)
        pkg = ET.parse(ROOT / 'robot_nav/package.xml').getroot()
        self.assertIn('ament_cmake_python', [d.text for d in pkg.findall('buildtool_depend')])
        self.assertIn('robot_warehouse', [d.text for d in pkg.findall('exec_depend')])

    def test_docking_launch_no_old_workspace(self):
        code = (ROOT / 'robot_nav/launch/navigation.launch.py').read_text()
        ast.parse(code)
        self.assertNotIn('/home/orangepi/robot_ws', code)
        self.assertIn("get_package_prefix('opennav_docking')", code)

if __name__ == '__main__':
    unittest.main()
