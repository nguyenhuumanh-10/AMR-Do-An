"""Offline survey-only regressions for different physical viewing angles."""
import math
import pytest
from robot_survey.initial_survey import _multiview_sparse_two_legs, SurveyAccumulator


def scans(angle, *, background=False, alternating=False, wall=False, single=False):
    h=math.radians(angle); c,s=math.cos(h),math.sin(h)
    center=(1.5,0.0)
    def pt(d,t):
        return (center[0]+c*d-s*t,center[1]+s*d+c*t)
    rows=[]
    for i in range(8):
        sides=([-1] if single else ([-1 if i%2 else 1] if alternating else [-1,1]))
        xy=[pt(.001*((i%3)-1), side*(.205+e)) for side in sides for e in (-.008,.008)]
        if background:
            xy += [pt(.55,t) for t in (-.04,0,.04)]
        if wall:
            xy += [pt(0,t*.02) for t in range(-15,16)]
        rows.append({'stamp':i+1,'xy':xy,'pose':(0.,0.,math.radians(i*4-14))})
    return rows


@pytest.mark.parametrize('angle',[-60,-45,-37.4,-30,-20,0,20,30,37.4,45,60])
@pytest.mark.parametrize('alternating',[False,True])
def test_two_sparse_feet_yaw_independent(angle,alternating):
    p=_multiview_sparse_two_legs(scans(angle,alternating=alternating),0.,width=.46,inner_width=.36)
    assert p is not None
    assert math.dist((p['x_home_m'],p['y_home_m']),(1.5,0))<.025
    assert abs(p['leg_separation_m']-.41)<.035
    assert p['gap_scans']==0
    assert p['background_axial_home_m'] is None


@pytest.mark.parametrize('angle',[-45,0,45])
def test_wall_or_one_leg_cannot_authorize(angle):
    for kwargs in ({'wall':True},{'single':True}):
        assert _multiview_sparse_two_legs(scans(angle,**kwargs),0.,width=.46,inner_width=.36) is None


def test_background_is_detected_when_present():
    p=_multiview_sparse_two_legs(scans(37.4,background=True),0.,width=.46,inner_width=.36)
    assert p is not None and p['gap_scans']>0


def track(rows, sparse=()):
    return dict(bearings=[0.]*8,cx=[292.]*8,width=[180.]*8,labels=['hang_a']*8,
                coordinates=rows,sparse_scans=list(sparse),hits=8,last_frame=8,
                sparse_width=.46,sparse_inner_width=.36)


def pair_row(i, depth, method='LIDAR_SURVEY_FACE'):
    return dict(method=method,scan_stamp_ns=i,x_home_m=1.5,y_home_m=-1.2,
                depth_approx_m=depth,slant_range_approx_m=1.92,x_forward_m=depth,
                y_lateral_m=-.5,entry_yaw_home_rad=0.,side_x_delta_m=0.,
                side_separation_m=.41,opening_verified=method=='LIDAR_OPENING_FUSED')


def test_coarse_pair_consensus_home_only():
    acc=SurveyAccumulator(); acc.tracks=[track([pair_row(i,d) for i,d in enumerate([.7,1.2,1.7],1)])]
    p=acc.inventory()[0]['projection']
    assert p['movement_authorized'] and p['view_only']
    assert not p['face_geometry_verified'] and not p['opening_verified']
    assert 'entry_yaw_home_rad' not in p
    assert 'OK_HOME_PAIRED_XY_VIEW_ONLY' in '\n'.join(acc.projection_diagnostics())


def test_verified_pair_consensus_home_only():
    acc=SurveyAccumulator(); acc.tracks=[track([pair_row(i,d,'LIDAR_OPENING_FUSED') for i,d in enumerate([.7,1.2,1.7],1)])]
    p=acc.inventory()[0]['projection']
    assert p['movement_authorized'] and p['opening_verified']


def test_repeat_stamp_not_independent_and_one_cluster_not_authorized():
    for rows in ([pair_row(1,1.2)]*5,[pair_row(i,1.2,'CAMERA_LIDAR_FUSED') for i in range(1,8)]):
        acc=SurveyAccumulator(); acc.tracks=[track(rows)]
        p=acc.inventory()[0]['projection']
        assert p is None or not p['movement_authorized']


def test_sparse_inventory_without_background_is_view_only():
    acc=SurveyAccumulator(); acc.tracks=[track([],scans(45))]
    p=acc.inventory()[0]['projection']
    assert p['movement_authorized'] and p['view_only'] and not p['opening_verified']
    assert p['background_axial_home_m'] is None
    assert 'UNOBSERVED' in '\n'.join(acc.projection_diagnostics())


def test_three_distinct_sources_survive_inventory():
    acc=SurveyAccumulator()
    for i,(y,angle,label) in enumerate([(0.,0.,'hang_a'),(-.55,20.,'hang_b'),(-1.1,45.,'hang_a')]):
        # Build physical feet on a fixed HOME plane, then place the pallet
        # in a different bearing sector without changing its geometry.
        rows=scans(angle, alternating=True)
        for row in rows:
            row['xy']=[(x,y0+y) for x,y0 in row['xy']]
        t=track([],rows)
        t['bearings']=[math.atan2(y,1.5)]*8
        t['labels']=[label]*8
        acc.tracks.append(t)
    inventory=acc.inventory()
    assert len(inventory)==3
    assert all(p['projection']['movement_authorized'] and p['projection']['view_only'] for p in inventory)
    assert [p['label'] for p in inventory]==['hang_a','hang_b','hang_a']
