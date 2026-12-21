"""Offline geometry and differential-drive regression; no live ROS required."""
import ast
import copy
import math
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import pytest
from robot_warehouse.storage_axis import (
    XY_TOL_M, YAW_TOL_RAD, STOP_V_MPS, STOP_W_RADPS, STORAGE_RETRY_LIMIT,
    clamp, errors, forward_command, goal_in_odom, reverse_axis_command,
    reverse_recovery_standoff, within_goal)
from robot_warehouse.warehouse_routes import WarehouseRouteMixin

ROOT=Path(__file__).resolve().parents[2]
TREE=ast.parse((ROOT/'robot_nav/scripts/scan_guard.py').read_text())
NAMES=('wrap','remove_verified_chassis_returns','remove_carried_pallet_returns',
       'carried_pose_from_face','forward_ray_scan')
SCOPE={'math':math,'copy':copy}
exec(compile(ast.fix_missing_locations(ast.Module(body=[n for n in TREE.body
    if isinstance(n,ast.FunctionDef) and n.name in NAMES],type_ignores=[])),
    '<scan_geometry>','exec'),SCOPE)
remove=SCOPE['remove_carried_pallet_returns']
carried_pose=SCOPE['carried_pose_from_face']


def beam(point, cargo=(-.045,0.,0.)):
    x,y=point
    cx,cy,h=cargo
    bx=cx+math.cos(h)*x-math.sin(h)*y
    by=cy+math.sin(h)*x+math.cos(h)*y
    a=math.atan2(by,bx-.105)-math.pi
    r=math.hypot(bx-.105,by)
    return SimpleNamespace(header=SimpleNamespace(frame_id='laser_frame',
        stamp=SimpleNamespace(sec=1,nanosec=0)),angle_min=a,angle_increment=.01,
        range_min=.02,range_max=12.,ranges=[r],intensities=[20.])


@pytest.mark.parametrize('cargo',[(-.045,0.,0.),(-.040,.005,math.radians(3))])
@pytest.mark.parametrize('point',[(.125,.205),(.125,-.205),(-.125,.205),(-.125,-.205)])
def test_four_carried_posts_are_unknown_not_free(point,cargo):
    msg=beam(point,cargo)
    out,n=remove(msg,.105,0.,math.pi,cargo)
    assert n==1 and math.isnan(out.ranges[0]) and math.isnan(out.intensities[0])
    assert math.isfinite(msg.ranges[0]) and msg.intensities==[20.]
    assert out.header.frame_id==msg.header.frame_id and out.angle_min==msg.angle_min


@pytest.mark.parametrize('point',[(.15,.27),(.21,.205),(.0,.205),(.13,.13),(.50,0.),(-.25,-.205)])
def test_external_returns_and_opening_retained(point):
    msg=beam(point)
    out,n=remove(msg,.105,0.,math.pi)
    assert not n and out.ranges==msg.ranges


def test_carried_pose_freeze_and_nominal_fallback():
    assert carried_pose(None,None)==(-.045,0.,0.)
    x,y,h=carried_pose((1.,2.,0.,.36),(1.19,2.004,.02))
    assert abs(x+.04)<.001 and abs(y+.0032)<.001 and abs(h+.02)<1e-8
    assert carried_pose((3.,2.,0.,.36),(1.19,2.,0.))==(-.045,0.,0.)


def test_scan_history_and_topics_change_only_when_carry_confirmed():
    cls=next(n for n in TREE.body if isinstance(n,ast.ClassDef) and n.name=='ScanGuard')
    node=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='on_scan')
    exec(compile(ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[])),
        '<scan_callback>','exec'),SCOPE)
    raw,nav=[],[]
    pose=(-.045,0.,0.)
    state=SimpleNamespace(scan_stamp=None,now=lambda:1.,scan_received_count=0,
        recent_scans=deque(maxlen=8),bridge_cargo='EMPTY',bridge_lift_pos='BOTTOM_CONFIRMED',
        cargo_filter_active=False,carried_pallet_pose=pose,
        scan_filtered_published_count=0,filtered_scan_pub=SimpleNamespace(publish=raw.append),
        nav_front_scan_pub=SimpleNamespace(publish=nav.append),
        p=lambda k:{'geometry_verified':True,'laser_x_m':.105,'laser_y_m':0.,
                    'laser_yaw_rad':math.pi,'physical_length_m':.30,'physical_width_m':.278}[k])
    # Frontward ray (positive x in base), to ensure both filtered topics are tested.
    msg=beam((.15,.205))
    for i,(cargo,lift,expected) in enumerate([
        ('EMPTY','BOTTOM_CONFIRMED',False),('EMPTY','TOP_CONFIRMED',False),
        ('CARRY','TOP_CONFIRMED',True),('CARRY','UNKNOWN',False),
        ('EMPTY','BOTTOM_CONFIRMED',False)],1):
        state.bridge_cargo=cargo;state.bridge_lift_pos=lift
        msg.header.stamp.sec=i
        SCOPE['on_scan'](state,msg)
        assert state.cargo_filter_active==expected
        assert math.isnan(raw[-1].ranges[0])==expected
        assert math.isnan(nav[-1].ranges[0])==expected
        assert math.isnan(state.scan.ranges[0])==expected
        assert math.isfinite(msg.ranges[0])
        assert state.mapping_cargo_hits_last==int(expected)
    assert state.scan_filtered_published_count==5


def test_staging_extends_without_changing_slot():
    assert STORAGE_RETRY_LIMIT==4
    assert [round(reverse_recovery_standoff(.01,.40,r),2) for r in range(1,5)]==[.40,.45,.50,.55]
    assert reverse_recovery_standoff(.42,.40,1)==pytest.approx(.52)
    assert reverse_recovery_standoff(.50,.40,4)==pytest.approx(.55)
    assert goal_in_odom((1.,2.,0.),(10.,20.,math.pi/2),(2.,2.,0.))==pytest.approx((10.,21.,math.pi/2))


class AxisMock(WarehouseRouteMixin):
    def __init__(self,pose):
        self.pose=pose;self.slot='A11';self.state='DOCK_SLOT';self.warehouse={'storage_standoff_m':.40}
        self.storage_axis_phase='FORWARD';self.storage_axis_path=[];self.storage_axis_retries=0
        self.storage_axis_last_diag=0.;self.wheel_odom_v=0.;self.wheel_odom_w=0.
        self.wheel_odom_seen_at=time.monotonic();self.cmd=(0.,0.);self.events=[]
    def current_map_pose(self):return self.pose
    def current_fresh_docking_odom_pose(self):return self.pose
    def publish_dock(self,v,w):self.cmd=(v,w)
    def check_motion_health(self,docking=False):return True
    def stop_motion(self):self.cmd=(0.,0.)
    def request_nav_disable(self):pass
    def transition(self,state,reason):self.state=state
    def emit(self,msg):self.events.append(msg)
    def params(self,key):return {'dock_max_v':.035,'dock_max_w':.2}[key]
    def fail(self,msg):pytest.fail(msg)


@pytest.mark.parametrize('y,angle',[(.048,-22.49),(-.048,22.49),(.05,22),(-.05,-22),
    (.10,35),(.10,-35),(.0,45),(.07,0),(-.07,0),(.10,60),(.0,-45)])
def test_full_axis_retry_converges_in_kinematic_model(y,angle):
    r=AxisMock((-.191,y,math.radians(angle)))
    v=w=0.;goal=(0.,0.,0.);dt=.05
    for k in range(4000):
        r.wheel_odom_v=v;r.wheel_odom_w=w;r.wheel_odom_seen_at=time.monotonic()
        r.storage_axis_tick(goal)
        u,z=r.cmd
        assert abs(u)<=.035 and abs(z)<=.2
        if u==0.:assert z==0.
        if r.state=='WAIT_LIFT_DOWN_ARM':break
        v+=clamp(u-v,-.16*dt,.16*dt)
        w+=clamp(z-w,-.30*dt,.28*dt)
        x,y,h=r.pose;r.pose=(x+v*math.cos(h)*dt,y+v*math.sin(h)*dt,h+w*dt)
    else:pytest.fail('no convergence: '+str(r.pose))
    assert within_goal(r.pose,goal)
    assert 1<=r.storage_axis_retries<=STORAGE_RETRY_LIMIT
    assert any('STORAGE_AXIS_REVERSE_BEGIN' in e for e in r.events)
    assert any('STORAGE_AXIS_REAPPROACH' in e for e in r.events)
