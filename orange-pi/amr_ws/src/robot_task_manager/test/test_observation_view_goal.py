"""Target-specific pallet-face observation goals, without a robot->pallet LOS shortcut."""
import math
import unittest
from robot_pallet.pallet_nav2_pose import observation_view_goal


class ViewpointGeometry(unittest.TestCase):
    def assert_on_normal(self, goal, face, expected_gap):
        nx, ny = math.cos(face[2]), math.sin(face[2])
        dx, dy = face[0] - goal[0], face[1] - goal[1]
        self.assertAlmostEqual(dx*nx + dy*ny, expected_gap, places=5)
        self.assertAlmostEqual(-dx*ny + dy*nx, 0.0, places=5)
        # Nav2 must finish looking into the chosen entrance, not merely along
        # the travel direction to the outside observation point.
        self.assertAlmostEqual(goal[2],face[2],places=6)

    def test_actual_log_p1_axis_2026_11_07(self):
        robot = (0.0, 0.0, math.radians(18.8))
        face = (1.238, 0.904, math.radians(13.17))
        goal, info = observation_view_goal(robot, face, 0.90, 0.55)
        self.assertEqual(info['mode'], 'NAV_TO_SELECTED_FACE_AXIS')
        self.assert_on_normal(goal, face, 0.90)
        self.assertAlmostEqual(goal[0], 1.238 - .9*math.cos(face[2]), places=5)
        self.assertAlmostEqual(goal[1], 0.904 - .9*math.sin(face[2]), places=5)
        self.assertGreater(goal[1], 0.65)  # Old wrong-P1 sightline goal had y=0.374
        self.assertLess(math.hypot(face[0]-goal[0], face[1]-goal[1]),
                        math.hypot(face[0]-robot[0], face[1]-robot[1]))

    def test_goal_faces_active_pallet_at_arrival(self):
        # Latest P1 log: normal 16.16deg, viewpoint (0.575,0.701).
        robot = (0.0, 0.0, math.radians(60))
        face = (1.439, 0.951, math.radians(16.16))
        goal, info = observation_view_goal(robot, face)
        expected = math.atan2(goal[1] - robot[1], goal[0] - robot[0])
        self.assertAlmostEqual(goal[2], face[2], places=6)
        self.assertAlmostEqual(info['travel_yaw_rad'], expected, places=6)
        self.assertLess(abs(math.degrees(expected - robot[2])), 15.0)
        self.assertGreater(abs(math.degrees(face[2] - robot[2])), 40.0)

    def test_independent_axis_for_neighbouring_pallets(self):
        robot=(0.0, 0.0, 0.3)
        p1=(1.6,0.75,math.radians(12))
        p2=(1.6,0.29,math.radians(-4))
        g1,_=observation_view_goal(robot,p1)
        g2,_=observation_view_goal(robot,p2)
        self.assert_on_normal(g1,p1,0.90)
        self.assert_on_normal(g2,p2,0.90)
        # The selected centers are distinguishable from the FIRST viewpoint.
        # A second pallet can have a different tilt, so waypoint XY distance
        # alone is not a reliable identity criterion.
        first_yaw = math.atan2(p1[1]-g1[1],p1[0]-g1[0])
        neighbor_yaw = math.atan2(p2[1]-g1[1],p2[0]-g1[0])
        self.assertGreater(abs(math.degrees(first_yaw-neighbor_yaw)), 20.0)
        self.assertGreater(math.hypot(g1[0]-g2[0],g1[1]-g2[1]), 0.15)

    def test_quadrants(self):
        for face in ((1.8,.3,.05),(1.4,-.7,-.2),(1.3,.6,.3)):
            goal,info=observation_view_goal((0,0,0),face)
            self.assertEqual(info['mode'],'NAV_TO_SELECTED_FACE_AXIS')
            self.assert_on_normal(goal,face,.90)

    def test_lateral_correction_not_failed_as_lack_forward_progress(self):
        robot=(.70,.45,math.radians(150))
        face=(1.26,.88,math.radians(14))
        goal,info=observation_view_goal(robot,face)
        self.assertEqual(info['mode'],'NAV_TO_SELECTED_FACE_AXIS')
        self.assertAlmostEqual(info['axial_advance_m'],0.0,places=5)
        self.assertGreater(abs(info['lateral_correction_m']),.18)
        self.assert_on_normal(goal,face,info['axial_clearance_m'])

    def test_near_correct_viewpoint_only_turn(self):
        face=(1.3,.8,.15)
        robot=(face[0]-.85*math.cos(.15),face[1]-.85*math.sin(.15),2.0)
        goal,info=observation_view_goal(robot,face)
        self.assertEqual(info['mode'],'ROTATE_ONLY')
        self.assertEqual(goal,robot)

    def test_large_lateral_offset_remains_target_specific(self):
        face=(.63,1.50,0.0)
        goal, info = observation_view_goal((0,0,0),face)
        self.assertEqual(info['mode'],'NAV_TO_SELECTED_FACE_AXIS')
        self.assert_on_normal(goal,face,info['axial_clearance_m'])

    def test_reject_wrong_side(self):
        with self.assertRaisesRegex(ValueError,'NOT_OUTSIDE'):
            observation_view_goal((1,0,0),(.5,0,0))

    def test_nonfinite_and_bad_settings(self):
        with self.assertRaises(ValueError):
            observation_view_goal((0,0,0),(float('nan'),1,0))
        with self.assertRaises(ValueError):
            observation_view_goal((0,0,0),(1.5,.1,0),view_distance_m=.20)


if __name__=='__main__':
    unittest.main()
