"""Offline checks for single ownership of AMR components and ROS command chain."""
import ast
import re
from pathlib import Path
import unittest
import yaml

SRC = Path(__file__).resolve().parents[2]

class TestModuleOwnership(unittest.TestCase):
    def test_all_package_manifests_and_launches_parse(self):
        import xml.etree.ElementTree as ET
        for xml in SRC.glob('*/package.xml'):
            ET.parse(xml)
        for f in SRC.rglob('*.launch.py'):
            ast.parse(f.read_text(),filename=str(f))

    def test_task_has_no_low_level_methods(self):
        source=(SRC/'robot_task_manager/robot_task_manager/task_manager.py').read_text()
        tree=ast.parse(source)
        task=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RobotTaskManager')
        names={n.name for n in task.body if isinstance(n,ast.FunctionDef)}
        self.assertEqual(names, set())
        runtime=(SRC/'robot_task_manager/robot_task_manager/runtime.py').read_text()
        mission=(SRC/'robot_task_manager/robot_task_manager/mission.py').read_text()
        nav=(SRC/'robot_nav/robot_nav/task_navigation.py').read_text()
        self.assertIn('def __init__',runtime)
        self.assertIn('def tick',mission)
        self.assertIn('def on_start',mission)
        self.assertIn('def on_stop',mission)
        self.assertIn('def send_action',nav)
        self.assertTrue({'precision_spin_tick','dock_slot_tick','begin_demo_retrace',
                         'virtual_warehouse_tick','start_warehouse_explore',
                         'pick_lidar_acquire_tick','freeze_source_inventory'}.isdisjoint(names))

    def test_one_owner_for_motion_methods(self):
        expected={
            'robot_motion_controller': ['precision_spin_tick','publish_dock','demo_retrace_tick'],
            'robot_warehouse':['virtual_warehouse_tick','on_reset_virtual_warehouse','dock_slot_tick'],
            'robot_nav':['start_warehouse_explore'],
            'robot_survey':['freeze_source_inventory','search_heading'],
            'robot_pallet':['pick_lidar_acquire_tick','dock_trial_start','on_scan'],
        }
        found={}
        for pkg in expected:
            paths=[SRC/pkg/pkg/'behaviors.py']
            if pkg == 'robot_warehouse':
                paths.append(SRC/pkg/pkg/'warehouse_routes.py')
            for path in paths:
                cls=next(x for x in ast.parse(path.read_text()).body if isinstance(x,ast.ClassDef))
                for func in cls.body:
                    if isinstance(func,ast.FunctionDef):
                        self.assertNotIn(func.name,found,'Duplicate method '+func.name)
                        found[func.name]=pkg
        for pkg, funcs in expected.items():
            for fn in funcs:self.assertEqual(found.get(fn),pkg)

    def test_only_one_velocity_mux_executable(self):
        text=(SRC/'robot_task_manager/setup.py').read_text()
        self.assertNotIn('velocity_mux=',text)
        text=(SRC/'robot_velocity_mux/setup.py').read_text()
        self.assertIn('velocity_mux=robot_velocity_mux.velocity_mux:main',text)
        tasklaunch=(SRC/'robot_task_manager/launch/task.launch.py').read_text()
        self.assertIn("package='robot_velocity_mux'",tasklaunch)
        self.assertEqual(tasklaunch.count("executable='velocity_mux'"),1)

    def test_command_wiring(self):
        mux=(SRC/'robot_velocity_mux/robot_velocity_mux/velocity_mux.py').read_text()
        guard=(SRC/'robot_nav/scripts/scan_guard.py').read_text()
        bridge=(SRC/'robot_esp32_nav2_bridge/robot_esp32_nav2_bridge/bridge_node.py').read_text()
        self.assertIn('"/cmd_vel_nav_raw"',mux)
        self.assertIn('"/robot_task/dock_cmd"',mux)
        self.assertIn('"/robot_task/dock_nav2_cmd"',mux)
        self.assertIn('"/cmd_vel_task_raw"',mux)
        self.assertIn("'/cmd_vel_nav_candidate'",guard)
        self.assertIn("'/cmd_vel'",guard)
        self.assertIn("'/cmd_vel'",bridge)

    def test_config_yamls(self):
        files=list(SRC.rglob('config/*.yaml'))
        self.assertTrue(files)
        for f in files:
            with self.subTest(path=str(f)):yaml.safe_load(f.read_text())
        self.assertTrue((SRC/'robot_warehouse/config/warehouse.yaml').is_file())
        self.assertTrue((SRC/'robot_pallet/config/nav2_pallet_docking.yaml').is_file())
        self.assertFalse((SRC/'robot_task_manager/config/warehouse.yaml').exists())
        self.assertFalse((SRC/'robot_exploration').exists())
        self.assertTrue((SRC/'robot_nav/robot_nav/frontier.py').is_file())

    def test_correct_survey_default(self):
        src=(SRC/'robot_survey/robot_survey/behaviors.py').read_text()
        cfg=yaml.safe_load((SRC/'robot_task_manager/config/task_params.yaml').read_text())
        self.assertEqual(cfg['robot_task_manager']['ros__parameters']['survey_right_deg'],45.0)
        self.assertIn('math.radians(offset_deg)',src)
        self.assertIn('self.survey_direct_home_yaw - pose[2]',src)
        self.assertIn("label == 'SURVEY_RIGHT'",src)

if __name__=='__main__': unittest.main()
