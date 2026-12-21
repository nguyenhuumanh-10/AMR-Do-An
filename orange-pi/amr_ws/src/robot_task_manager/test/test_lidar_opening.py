"""Offline geometry regressions; real LD14 scans still need validation."""
import math
import unittest
from robot_pallet.lidar_opening import (detect_pallet_opening,
                                             wall_limited_center_depth)
from robot_survey.initial_survey import (
    pallet_observations, camera_coarse_projection, lidar_fused_projection,
    SurveyAccumulator,
)


def legs(x=1.1, center_y=0.0, yaw=0.0, outer=0.46, inner=0.36,
         back_wall_depth=None):
    """Synthetic two leg fronts, each spanning inner->outer edge, in base xy."""
    points = []
    for side in (-1, 1):
        for i in range(8):
            lateral = side * (inner/2 + (outer-inner)/2 * i/7)
            front = x + 0.0025*((i % 3)-1)
            points.append((front*math.cos(yaw)-lateral*math.sin(yaw),
                           center_y+front*math.sin(yaw)+lateral*math.cos(yaw)))
    if back_wall_depth is not None:
        for i in range(-8,9):
            lateral=i*0.017
            front=x+back_wall_depth
            points.append((front*math.cos(yaw)-lateral*math.sin(yaw),
                           center_y+front*math.sin(yaw)+lateral*math.cos(yaw)))
    return points


class TestPalletInnerOpening(unittest.TestCase):
    def test_measures_two_different_widths(self):
        found=detect_pallet_opening(legs(),expected_bearing_rad=0.0)
        self.assertIsNotNone(found)
        self.assertAlmostEqual(found['outer_width_m'],0.46,places=2)
        self.assertAlmostEqual(found['opening_clear_m'],0.36,places=2)
        self.assertAlmostEqual(found['side_separation_m'],0.41,places=2)
        self.assertAlmostEqual(found['face_x_m'],1.1,places=2)

    def test_11deg_side_yaw(self):
        found=detect_pallet_opening(legs(yaw=math.radians(11)),
                                    expected_bearing_rad=0.0)
        self.assertIsNotNone(found)
        self.assertAlmostEqual(math.degrees(found['entry_yaw_base_rad']),11,delta=2)
        self.assertAlmostEqual(found['opening_clear_m'],0.36,places=2)

    def test_wrong_51cm_475cm_previous_log_rejected(self):
        self.assertIsNone(detect_pallet_opening(legs(outer=0.51, inner=0.475),
                                                expected_bearing_rad=0.0))

    def test_wrong_47cm_aperture_rejected_even_with_right_outer(self):
        self.assertIsNone(detect_pallet_opening(legs(outer=0.46, inner=0.45),
                                                expected_bearing_rad=0.0))

    def test_outer_edges_only_not_inferred_as_inner(self):
        two_traces=[(1.1+p*0.005,sign*(0.23+p*0.001))
                    for sign in (-1,1) for p in (-2,-1,0,1,2)]
        self.assertIsNone(detect_pallet_opening(two_traces,expected_bearing_rad=0))

    def test_survey_uses_coarse_two_sides_until_near_pallet(self):
        two_traces=[(2.0+p*0.004,sign*(0.23+p*0.001))
                    for sign in (-1,1) for p in (-2,-1,0,1,2)]
        self.assertIsNone(detect_pallet_opening(two_traces,
                              expected_bearing_rad=0,require_inner_edges=True))
        survey=detect_pallet_opening(two_traces,expected_bearing_rad=0,
                                      require_inner_edges=False)
        self.assertIsNotNone(survey)
        self.assertFalse(survey['opening_verified'])
        self.assertIsNone(survey['opening_clear_m'])

    def test_single_leg_rejected(self):
        self.assertIsNone(detect_pallet_opening(legs()[:8],expected_bearing_rad=0.0))

    def test_wrong_source_bearing_rejected(self):
        self.assertIsNone(detect_pallet_opening(legs(),expected_bearing_rad=0.38))

    def test_solid_face_rejected(self):
        data=legs()+[(1.1,0.0),(1.1,-0.02),(1.1,0.02)]
        self.assertIsNone(detect_pallet_opening(data,expected_bearing_rad=0.0))

    def test_wall_behind_does_not_change_inner_width(self):
        face=detect_pallet_opening(legs(back_wall_depth=0.30),
                                   expected_bearing_rad=0.0)
        self.assertIsNotNone(face)
        self.assertAlmostEqual(face['opening_clear_m'],0.36,places=2)
        self.assertAlmostEqual(face['rear_obstacle_distance_m'],0.30,places=2)

    def test_close_wall_shallower_than_robot_rejected(self):
        self.assertIsNone(detect_pallet_opening(legs(back_wall_depth=0.05),
                                                expected_bearing_rad=0.0))

    def test_wall_at_rear_edge_limits_base_center_by_2cm(self):
        value=wall_limited_center_depth(pallet_depth_m=.30,front_edge_x_m=.15,
                                        rear_obstacle_distance_m=.30,margin_m=.02)
        self.assertAlmostEqual(value,.13,places=3)

    def test_wall_too_close_for_lift_center(self):
        value=wall_limited_center_depth(pallet_depth_m=.30,front_edge_x_m=.15,
                                        rear_obstacle_distance_m=.20,margin_m=.02)
        self.assertIsNone(value)

    def test_distant_wall_does_not_limit(self):
        self.assertAlmostEqual(wall_limited_center_depth(
            pallet_depth_m=.30,front_edge_x_m=.15,
            rear_obstacle_distance_m=.58,margin_m=.02), .15,places=3)

    def test_unknown_wall_is_not_measured_clearance(self):
        face=detect_pallet_opening(legs(),expected_bearing_rad=0.0)
        self.assertIsNone(face['rear_obstacle_distance_m'])

    def test_survey_no_red_marker_required(self):
        detections=[
            {'label':'pallet','bbox_xyxy':[150,80,490,410],'confidence':0.9},
            {'label':'hang_a','bbox_xyxy':[270,180,365,270],'confidence':0.9},
        ]
        obs=pallet_observations(detections)
        self.assertTrue(obs[0]['confirmed_target'])
        self.assertNotIn('marker_pair',obs[0])
        camera=camera_coarse_projection(obs[0],fx=764.583,cx=292.832,
                                        pose_home={'x':0,'y':0,'yaw':0})
        fused=lidar_fused_projection(obs[0],fx=764.583,cx=292.832,
                                     pose_home={'x':0,'y':0,'yaw':0},
                                     lidar_points_base=legs(),coarse=camera)
        self.assertEqual(fused['method'],'LIDAR_OPENING_FUSED')
        acc=SurveyAccumulator()
        for _ in range(4):
            acc.update(detections,pose_home={'x':0,'y':0,'yaw':0},
                       lidar_points_base=legs(),
                       lidar_pose_home={'x':0,'y':0,'yaw':0},road_yaw_home=0)
        # Repeating the exact same frame without independent LiDAR samples
        # must not create a falsely verified 3-scan projection.
        projection=acc.inventory()[0]['projection']
        self.assertTrue(projection is None or projection.get('movement_authorized') is False)

    def test_survey_coarse_can_navigate_to_view_but_not_verify_insert(self):
        detections=[
            {'label':'pallet','bbox_xyxy':[150,80,490,410],'confidence':0.9},
            {'label':'hang_a','bbox_xyxy':[270,180,365,270],'confidence':0.9},
        ]
        acc=SurveyAccumulator()
        for _ in range(4):
            acc.update(detections,pose_home={'x':0,'y':0,'yaw':0},
                       lidar_points_base=legs(outer=.51,inner=.475),
                       lidar_pose_home={'x':0,'y':0,'yaw':0},road_yaw_home=0)
        proj=acc.inventory()[0]['projection']
        # Coarse stock observations are not an authorized physical entry.
        self.assertTrue(proj is None or not proj.get('opening_verified',False))


if __name__=='__main__':
    unittest.main()
