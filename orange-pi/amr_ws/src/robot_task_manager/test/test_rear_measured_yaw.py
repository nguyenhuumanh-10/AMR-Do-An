"""Rear centroid chord is diagnostic; common FRONT normal owns steering/depth."""
import math
import pytest
from robot_pallet.geometry import measure_rear_pallet_legs
from robot_core.geometry import wrap


def to_base(points, robot):
    x,y,yaw = robot
    c,s = math.cos(yaw),math.sin(yaw)
    return [(c*(px-x)+s*(py-y), -s*(px-x)+c*(py-y)) for px,py in points]


@pytest.mark.parametrize('angle_deg', [-8, -4, 0, 4, 8])
def test_chord_angle_remains_diagnostic(angle_deg):
    theta = math.radians(angle_deg)
    depth, half = .30, .18
    front = [(0., half), (0., -half)]
    rear = [(depth*math.cos(theta)-y*math.sin(theta),
             depth*math.sin(theta)+y*math.cos(theta)) for _,y in front]
    robot = (.10, -.02, .09)
    scan = to_base(rear, robot)
    result = measure_rear_pallet_legs(scan, robot, front, 0., depth)
    assert result is not None
    assert abs(wrap(result['rear_raw_pair_yaw_odom']-theta)) < 1e-9
    assert result['rear_yaw_odom'] == result['front_odom'][2] == 0.
    assert result['rear_from_lidar_axis_m'] == pytest.approx(depth*math.cos(theta)-robot[0]-.105*math.cos(robot[2]))
    assert measure_rear_pallet_legs(scan[:1], robot, front, 0., depth) is None


@pytest.mark.parametrize('asymmetry', [-.05,-.04,-.02,0.,.02,.04,.05])
@pytest.mark.parametrize('front_yaw', [-.25,0.,.25])
@pytest.mark.parametrize('center', [-.02,0.,.02])
def test_inner_edges_project_to_same_front_axis(asymmetry, front_yaw, center):
    c,s=math.cos(front_yaw),math.sin(front_yaw)
    def rot(x,y): return (c*x-s*y,s*x+c*y)
    front=[rot(0,.20),rot(0,-.20)]
    # Both inner boundaries are known, but visible surfaces differ in depth.
    points=[rot(.30+side*asymmetry/2,center+side*(.18+k*.01))
            for side in (1,-1) for k in range(4)]
    rx,ry=rot(.12, -.01); robot=(rx,ry,front_yaw+.07)
    m=measure_rear_pallet_legs(to_base(points,robot),robot,front,front_yaw,.30,pallet_inner_width_m=.36)
    assert m is not None
    assert m['rear_inner_width_m']==pytest.approx(.36)
    ax,ay,h=m['rear_inner_axis_odom']
    assert h==front_yaw
    assert -s*ax+c*ay==pytest.approx(center)
    assert m['rear_from_lidar_axis_m']==pytest.approx(.30-.12-.105*math.cos(.07))
    if abs(asymmetry)>.035:
        assert abs(wrap(m['rear_raw_pair_yaw_odom']-h))>math.radians(4)


def test_partial_pair_can_measure_depth_without_inventing_inner_edges():
    front=[(0,.20),(0,-.20)]; robot=(.12,0,0)
    points=[(.30,.20),(.30,-.20),(.31,-.18)]
    m=measure_rear_pallet_legs(to_base(points,robot),robot,front,0,.30,pallet_inner_width_m=.36)
    assert m is not None
    assert m['rear_inner_axis_odom'] is None
    assert m['rear_from_lidar_axis_m']>0
