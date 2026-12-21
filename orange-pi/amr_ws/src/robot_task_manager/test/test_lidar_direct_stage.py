"""No ROS2 installation required for numerical path-gate regressions."""
import ast
import math
from pathlib import Path
import unittest

SOURCE=Path(__file__).resolve().parents[2]/'robot_pallet'/'robot_pallet'/'geometry.py'
TREE=ast.parse(SOURCE.read_text())
NODE=next(n for n in TREE.body if isinstance(n, ast.FunctionDef)
          and n.name=='lidar_direct_stage_distance')
SCOPE={'math':math}
exec(compile(ast.fix_missing_locations(ast.Module(body=[NODE],type_ignores=[])),
             str(SOURCE),'exec'),SCOPE)
choose=SCOPE['lidar_direct_stage_distance']

class TestDirectStage(unittest.TestCase):
    def test_measured_pallet_straight_outside_approach(self):
        # Live log: face_x=1.148, face_y=-.009, yaw=-.1deg, standoff=.55.
        d=choose(1.148,-.009,math.radians(-.1),.55,True,.02,0)
        self.assertAlmostEqual(d,.598,places=3)

    def test_unknown_inner_edges_never_straight(self):
        self.assertIsNone(choose(1.148,-.009,0,.55,False,.02,0))

    def test_lateral_or_yaw_misalignment_requires_planner(self):
        self.assertIsNone(choose(1.148,-.021,0,.55,True,.02,0))
        self.assertIsNone(choose(1.148,-.009,math.radians(2),.55,True,.02,0))

    def test_lateral_drift_at_goal_requires_planner(self):
        self.assertIsNone(choose(1.4,.011,math.radians(-.9),.55,True,.02,0))

    def test_too_far_or_inside_stage_rejected(self):
        self.assertIsNone(choose(1.70,0,0,.55,True,.02,0))
        self.assertIsNone(choose(.40,0,0,.55,True,.02,0))

    def test_only_two_stage_attempts(self):
        self.assertIsNone(choose(1.148,0,0,.55,True,.02,2))

    def test_nonfinite_rejected(self):
        self.assertIsNone(choose(float('nan'),0,0,.55,True,.02,0))

    def test_cannot_skip_lidar_after_straight_stage(self):
        main_src=Path(__file__).resolve().parents[1]/'robot_task_manager'/'mission.py'
        main_tree=ast.parse(main_src.read_text())
        cls=next(n for n in main_tree.body if isinstance(n,ast.ClassDef)
                 and n.name=='MissionFlowMixin')
        fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef)
                and n.name=='on_action_result')
        code=ast.get_source_segment(main_src.read_text(),fn)
        self.assertIn("self.state == 'PICK_LIDAR_DIRECT_STAGE'",code)
        self.assertIn("self.transition('PICK_LIDAR_ACQUIRE'",code)
        self.assertIn('PICK_DIRECT_STAGE_ODOM_MISMATCH',code)

if __name__=='__main__': unittest.main()
