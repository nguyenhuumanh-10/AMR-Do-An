"""Fast left-first pickup handoff regressions; runs without a ROS2 install."""
import ast
import math
import pathlib
import types
import unittest
from robot_pallet.pallet_nav2_pose import (
    source_home_bearing, source_left_to_right_key, observation_view_goal)

HERE=pathlib.Path(__file__).resolve().parents[1]
SRC=HERE/'robot_task_manager'/'task_manager.py'
SOURCES = [SRC, HERE.parent/'robot_pallet'/'robot_pallet'/'behaviors.py',
           HERE.parent/'robot_survey'/'robot_survey'/'behaviors.py',
           HERE.parent/'robot_nav'/'robot_nav'/'task_navigation.py']

def method(name, scope):
    for source in SOURCES:
        tree=ast.parse(source.read_text())
        for cls in (n for n in tree.body if isinstance(n,ast.ClassDef)):
            for node in cls.body:
                if isinstance(node,ast.FunctionDef) and node.name==name:
                    ns=dict(scope)
                    exec(compile(ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[])), str(source), 'exec'), ns)
                    return ns[name]
    raise AssertionError('Missing extracted method: '+name)

class FastSourceAndLock2(unittest.TestCase):
    def test_right_first_camera_detection_does_not_define_p1(self):
        # The one-time -45 to +45 sweep encounters right-hand stock FIRST.
        src=[{'label':'hang_b','projection':{'x_home_m':1.4,'y_home_m':-0.72}},
             {'label':'hang_a','projection':{'x_home_m':1.6,'y_home_m':-0.03}},
             {'label':'hang_a','projection':{'x_home_m':1.8,'y_home_m':+0.76}}]
        src.sort(key=source_left_to_right_key)
        self.assertEqual([p['projection']['y_home_m'] for p in src],[.76,-.03,-.72])
        self.assertGreater(source_home_bearing(src[0]),source_home_bearing(src[1]))

    def test_source_order_uses_bearing_when_distance_varies(self):
        # A long-range left source and a close right source may not have a
        # constant depth. Left = higher HOME azimuth, not higher first-seen ID.
        src=[{'projection':{'x_home_m':1.0,'y_home_m':-0.2}},
             {'projection':{'x_home_m':3.5,'y_home_m':1.1}},
             {'projection':{'x_home_m':1.0,'y_home_m':.1}}]
        src.sort(key=source_left_to_right_key)
        self.assertGreater(source_home_bearing(src[0]),source_home_bearing(src[1]))
        self.assertGreater(source_home_bearing(src[1]),source_home_bearing(src[2]))

    def test_goal_finishes_facing_p1_and_has_outside_gap(self):
        pose=(0.0,0.0,math.radians(45))
        face=(1.679,.087,math.radians(20.96))
        goal,info=observation_view_goal(pose,face,view_distance_m=1.10)
        self.assertAlmostEqual(goal[2],face[2],places=6)
        self.assertAlmostEqual(info['axial_clearance_m'],1.10,places=5)
        self.assertAlmostEqual(goal[0],face[0]-1.10*math.cos(face[2]),places=5)
        self.assertAlmostEqual(goal[1],face[1]-1.10*math.sin(face[2]),places=5)

    def test_clipped_unique_goods_can_steer_but_not_lock(self):
        fake_time=types.SimpleNamespace(monotonic=lambda:100.0)
        obs={'label':'hang_a','confirmed_target':False, 'near_edge':True,
             'goods_count':1,'bbox':(0,120,180,280),'cx':90.,'cy':200.}
        space={'math':math,'time':fake_time,
               'wrap':lambda x:math.atan2(math.sin(x),math.cos(x)),
               'pallet_observations':lambda dets,image_width:[obs],
               'frame_to_map':lambda *args:(0.,0.,0.),
               'finite_pose':lambda x:True}
        fn=method('second_lock_camera_candidate',space)
        fake=types.SimpleNamespace(
            raw_pallet_detections={'image_width':640,'image_stamp':{'sec':1,'nanosec':0},'detections':[]},
            raw_pallet_received_at=99.9,
            survey_pick_goods='hang_a',occupied={'A11':False},warehouse={'slots':{}},
            home_map=(0,0,0),
            params=lambda p:{'vision_timeout_s':.75,'initial_survey_camera_fx_px':764.583,
                              'initial_survey_camera_cx_px':292.832}[p],
            second_lock_source_is_active_leftmost=lambda:True,
            second_lock_expected_source_bearing=lambda:(math.radians(12),1.1),
            current_map_pose=lambda:(0,0,0))
        candidate=fn(fake)
        self.assertIsNotNone(candidate)
        self.assertFalse(candidate['complete'])
        self.assertTrue(candidate['near_edge'])
        self.assertIsNone(fn(fake,require_complete=True))
        # No uniquely associated goods => cannot even use bbox for re-aim.
        obs['goods_count']=0
        self.assertIsNone(fn(fake))

    def test_goods_only_identity_is_not_geometry_and_requires_unique_source(self):
        from robot_survey.initial_survey import _bbox, pallet_observations
        fake_time=types.SimpleNamespace(monotonic=lambda:100.0)
        scope={'math':math,'time':fake_time,'_bbox':_bbox,
               'wrap':lambda x:math.atan2(math.sin(x),math.cos(x)),
               'pallet_observations':pallet_observations,
               'frame_to_map':lambda *args:(0.,0.,0.), 'finite_pose':lambda x:True}
        fn=method('second_lock_camera_candidate',scope)
        other=[]
        det={'label':'hang_a','bbox_xyxy':[250,100,335,200],'confidence':.8}
        fake=types.SimpleNamespace(raw_pallet_detections={
            'image_width':640,'image_stamp':{'sec':1,'nanosec':0},'detections':[det]},
            raw_pallet_received_at=99.9,survey_pick_goods='hang_a',occupied={},
            warehouse={'slots':{}},home_map=(0,0,0),
            params=lambda p:{'vision_timeout_s':.75,'initial_survey_camera_fx_px':764.583,
                             'initial_survey_camera_cx_px':292.832}[p],
            second_lock_source_is_active_leftmost=lambda:True,
            second_lock_expected_source_bearing=lambda:(0.,1.1),
            current_map_pose=lambda:(0,0,0),
            other_frozen_pallet_centers_map=lambda:other)
        result=fn(fake,require_complete=True)
        self.assertIsNotNone(result)
        self.assertTrue(result['complete'])
        self.assertFalse(result['geometry_bbox'])
        other.append((1.5,0.0))
        self.assertIsNone(fn(fake,require_complete=True))
        other.clear()
        det['label']='hang_b'
        self.assertIsNone(fn(fake,require_complete=True))

    def test_nav2_feedback_exposes_stall_but_does_not_take_over_motion(self):
        fake_time=types.SimpleNamespace(monotonic=lambda:40.0)
        fn=method('on_nav_feedback',{'math':math,'time':fake_time})
        seen=[]
        fake=types.SimpleNamespace(active_action='nav',state='NAV_TO_PICK_STANDOFF',
            maybe_handoff_initial_roi_view=lambda _now: None, nav_initial_goal_distance_m=1.2,
            action_started=0.,nav_feedback_logged_at=0.,nav_progress_at=0.,
            nav_best_distance_m=float('inf'),nav_last_recovery_count=0,
            emit=lambda s:seen.append(s))
        fb=types.SimpleNamespace(feedback=types.SimpleNamespace(
            distance_remaining=.867,number_of_recoveries=3))
        fn(fake,fb)
        self.assertIn('NAV2_ROUTE_PROGRESS',seen[0])
        self.assertIn('recoveries=3',seen[0])
        self.assertFalse(any('NAV2_ROUTE_SLOW' in item for item in seen))
        # As long as Nav2 is making progress, no stall report is emitted.
        fake_time.monotonic=lambda:50.0
        fb.feedback.distance_remaining=.5
        fn(fake,fb)
        self.assertIn('remaining_m=0.500',seen[-1])
        self.assertEqual(len(seen),2)

    def test_false_initial_remaining_distance_is_not_progress_reference(self):
        fake_time=types.SimpleNamespace(monotonic=lambda:0.3)
        fn=method('on_nav_feedback',{'math':math,'time':fake_time})
        seen=[]
        odom=[(0.,0.,0.)]
        fake=types.SimpleNamespace(active_action='nav',state='DOCK_SLOT',
            maybe_handoff_initial_roi_view=lambda _now: None,
            current_fresh_docking_odom_pose=lambda: odom[0],
            action_started=0.,nav_feedback_logged_at=-5.,nav_progress_at=0.,
            emit=lambda s:seen.append(s))
        fb=types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=.029,number_of_recoveries=0))
        fn(fake,fb)
        for t,d,remaining in [(5.3,.10,.304),(10.3,.24,.166),(15.3,.34,.064)]:
            fake_time.monotonic=lambda t=t:t
            odom[0]=(d,0.,0.)
            fb.feedback.distance_remaining=remaining
            fn(fake,fb)
        self.assertEqual(fake.nav_progress_at,15.3)
        self.assertFalse(any('NAV2_ROUTE_SLOW' in item for item in seen))
        fake_time.monotonic=lambda:20.3
        odom[0]=(.34,0.,.10)
        fn(fake,fb)
        self.assertEqual(fake.nav_progress_at,20.3)


if __name__=='__main__': unittest.main()
