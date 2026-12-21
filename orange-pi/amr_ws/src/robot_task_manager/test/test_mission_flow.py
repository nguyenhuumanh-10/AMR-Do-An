"""Offline invariants: quota, return HOME, and camera/marker independence."""
import ast
import pathlib
import unittest
from robot_core.mission_progress import MissionProgress


class MissionFlow(unittest.TestCase):
    def test_next_source_until_final_drop_then_home(self):
        p = MissionProgress(4)
        for idx, slot in enumerate(('A11','B11','A21','B21'),1):
            self.assertEqual(p.record_successful_drop(slot),'HOME' if idx==4 else 'NEXT_SOURCE')
            self.assertEqual(p.delivered,idx)
            self.assertEqual(p.complete,idx==4)

    def test_duplicate_delivery_never_counted(self):
        p=MissionProgress(4)
        p.record_successful_drop('A11')
        with self.assertRaises(ValueError):
            p.record_successful_drop('A11')
        self.assertEqual(p.delivered,1)

    def test_lidar_pickup_does_not_relock_camera_after_confirmation(self):
        root=pathlib.Path(__file__).resolve().parents[1]
        t=(root.parent/'robot_pallet/robot_pallet/behaviors.py').read_text()
        tree=ast.parse(t)
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PalletBehaviorMixin')
        lidar=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='pick_lidar_acquire_tick')
        src=ast.get_source_segment(t,lidar)
        self.assertNotIn('second_lock_camera_candidate',src)
        self.assertNotIn('marker_pair',src)
        self.assertNotIn('NAV2_PAIR_LOST',t)

if __name__=='__main__':
    unittest.main()
