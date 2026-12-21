"""Offline regressions for new placement/reacquisition flow (no ROS installed)."""
import ast
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import math
import time
import pytest
from robot_core.geometry import wrap
from robot_motion_controller.servo import body_goal_to_map
from robot_pallet.geometry import lidar_direct_stage_distance
from robot_pallet.lidar_opening import detect_pallet_opening, select_frozen_source_front_points
from robot_warehouse.storage_axis import (errors, within_goal, forward_command,
    reverse_path_command, clamp, STOP_V_MPS, STOP_W_RADPS)
from robot_warehouse.warehouse_routes import WarehouseRouteMixin

ROOT = Path(__file__).resolve().parents[2]


def test_axis_overshoot_never_spins_or_reports_false_goal():
    v, w, phase = forward_command((.035, .001, .0), (0., 0., 0.), .035, .2)
    assert v < 0 and abs(w) <= .12 and phase == 'OVERSHOOT'
    assert not within_goal((.022, .020, .0068), (0.,0.,0.))
    v,w,phase = forward_command((-.022, .020, .0068), (0.,0.,0.), .035,.2)
    assert v > 0 and w < 0 and phase == 'FORWARD'
    v,w,phase = forward_command((.02,.035,.10), (0.,0.,0.), .035,.2)
    assert (v,w,phase) == (0.,0.,'RETRY')
    assert not within_goal((.0,.0,.05),(0.,0.,0.))
    assert within_goal((.015,.005,.01),(0.,0.,0.))


@pytest.mark.parametrize('lateral', [-.07,-.05,-.02,0.,.02,.05,.07])
@pytest.mark.parametrize('yaw', [-.035,.035])
def test_metric_axis_converges_with_smoother(lateral,yaw):
    # Kinematic model, with configured smoother acceleration, not a robot experiment.
    pose=[-.40,lateral,yaw]
    v=w=0.; phase='FORWARD'; path=[]; retries=0; idx=0
    target=(0.,0.,0.)
    for k in range(2400):
        if within_goal(pose,target):
            u=z=0.
            if abs(v)<=STOP_V_MPS and abs(w)<=STOP_W_RADPS:
                break
        elif phase=='REVERSE_PATH':
            u,z,idx,done=reverse_path_command(pose,path,idx,.035,.12)
            if done and abs(v)<=STOP_V_MPS and abs(w)<=STOP_W_RADPS:
                phase='FORWARD';path=[tuple(pose)]
            elif not done:
                assert u < 0
        else:
            u,z,kind=forward_command(pose,target,.035,.2)
            if not path or math.dist(path[-1][:2],pose[:2])>=.012:
                path.append(tuple(pose))
            if kind=='RETRY' and abs(v)<=STOP_V_MPS and abs(w)<=STOP_W_RADPS:
                retries+=1
                assert retries<=2 and len(path)>1
                idx=len(path)-1;phase='REVERSE_PATH'
        if u==0.:
            assert z==0., 'No pivot at slot'
        assert abs(u)<=.035 and abs(z)<=.2
        dt=.05
        v+=clamp(u-v,-.16*dt,.16*dt)
        w+=clamp(z-w,-.30*dt,.28*dt)
        pose[0]+=v*math.cos(pose[2])*dt
        pose[1]+=v*math.sin(pose[2])*dt
        pose[2]+=w*dt
    else:
        pytest.fail(f'Axis did not converge: {pose}')
    assert math.hypot(*pose[:2]) <= .020
    assert abs(pose[2]) <= .035


class AxisMock(WarehouseRouteMixin):
    def __init__(self):
        self.slot = 'A11'; self.state='DOCK_SLOT'; self.events=[];self.commands=[]
        self.storage_axis_phase='FORWARD';self.storage_axis_path=[];self.storage_axis_retries=0
        self.storage_axis_last_diag=0.;self.wheel_odom_seen_at=time.monotonic()
        self.wheel_odom_v=.035;self.wheel_odom_w=0.;self.pose=(-.015,.003,.005)
    def current_map_pose(self):return self.pose
    def current_fresh_docking_odom_pose(self):return self.pose
    def publish_dock(self,v,w):self.commands.append((v,w))
    def check_motion_health(self,docking=False):return True
    def stop_motion(self):self.commands.append((0.,0.))
    def request_nav_disable(self):self.events.append('NAV_OFF')
    def transition(self,state,reason):self.state=state
    def emit(self,msg):self.events.append(msg)
    def params(self,key):return {'dock_max_v':.035,'dock_max_w':.2}[key]
    def fail(self,msg):raise AssertionError(msg)


def test_only_physical_pose_and_stop_authorize_lift():
    robot=AxisMock();drop=(0.,0.,0.)
    robot.storage_axis_tick(drop)
    assert robot.commands[-1]==(0.,0.) and robot.state=='DOCK_SLOT' and 'NAV_OFF' not in robot.events
    robot.wheel_odom_v=0.;robot.wheel_odom_seen_at=time.monotonic()
    robot.storage_axis_tick(drop)
    assert robot.state=='WAIT_LIFT_DOWN_ARM' and 'NAV_OFF' in robot.events


def test_p2_uncropped_front_obstacle_is_not_ignored():
    legs=[(1.10, side*(.18+i*.01)) for side in (-1,1) for i in range(6)]
    assert detect_pallet_opening(legs,expected_bearing_rad=0.) is not None
    assert detect_pallet_opening(legs,expected_bearing_rad=0.,
        rear_obstacle_points_base=legs+[(1.1,.01),(1.1,-.01)]) is None


def test_sparse_legs_authorize_only_external_staging():
    sparse=[(1.1,side*y) for side in (-1,1) for y in (.200,.213)]
    assert detect_pallet_opening(sparse,expected_bearing_rad=0.) is None
    assert detect_pallet_opening(sparse,expected_bearing_rad=0.,require_inner_edges=False) is None
    face=detect_pallet_opening(sparse,expected_bearing_rad=0.,require_inner_edges=False,coarse_min_points=2)
    assert face is not None and not face['opening_verified'] and face['opening_clear_m'] is None


def load_acquire():
    file=ROOT/'robot_pallet/robot_pallet/behaviors.py'
    cls=next(n for n in ast.parse(file.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='PalletBehaviorMixin')
    nodes=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in ('pick_lidar_acquire_tick','pick_lidar_stationary_scan_poses','recover_locked_lidar_view')]
    scope=dict(math=math,time=time,wrap=wrap,body_goal_to_map=body_goal_to_map,
        detect_pallet_opening=detect_pallet_opening,
        select_frozen_source_front_points=select_frozen_source_front_points,
        lidar_direct_stage_distance=lidar_direct_stage_distance,
        Time=lambda: None, TransformException=LookupError)
    exec(compile(ast.fix_missing_locations(ast.Module(body=nodes,type_ignores=[])),str(file),'exec'),scope)
    return scope['pick_lidar_acquire_tick'],scope['pick_lidar_stationary_scan_poses'],scope['recover_locked_lidar_view']


class PalletMock:
    tick,pick_lidar_stationary_scan_poses,recover_locked_lidar_view=load_acquire()
    def __init__(self,points):
        self.state='PICK_LIDAR_ACQUIRE'; self.reason='';self.active_action=None
        self.survey_current={'source_id':1,'label':'hang_b','status':'ACTIVE','projection':{
            'map_x_m':1.1,'map_y_m':.12,'map_entry_yaw_rad':0.,'face_geometry_verified':True}}
        self.home_map=(0.,0.,0.);self.events=[];self.goals=[];self.docks=[]
        self.pick_lidar_acquire_started=time.monotonic();self.scan_tf_ok=True;self.scan_time=time.monotonic()
        self.survey_lidar_cache=deque(maxlen=40);self.survey_lidar_stamp_ns=0
        self.pick_lidar_last_scan_ns=0;self.pick_lidar_face_odom=None;self.pick_lock2_bearing_odom=0.
        self.pick_lidar_samples=[];self.pick_lidar_stage_count=0;self.points=tuple(points)
        self.virtual_settings={'pallet_width_m':.46,'pallet_inner_width_m':.36,'pallet_depth_m':.30}
        self.tf_available=True; self.view_pose=(0.,0.,0.); self.backoff_count=0; self.backoff_reasons=[]
    def check_motion_health(self,docking=False):return True
    def current_fresh_docking_odom_pose(self):return (0.,0.,0.)
    def current_map_pose(self):return self.view_pose
    def source_view_axis_hint(self,source):return source['projection']['map_entry_yaw_rad']
    def stop_motion(self):pass
    def begin_second_lock_backoff(self,reason):
        self.backoff_reasons.append(reason)
        if self.backoff_count: return False
        self.backoff_count+=1; self.state='SECOND_LOCK_BACKOFF'; return True
    def dock_trial_odom_at_scan(self,stamp):
        # Latest scan has no historical TF yet. Older cached scan is valid.
        return (0.,0.,0.) if self.tf_available and stamp<self.survey_lidar_stamp_ns else None
    def current_locked_source_map_pose_at(self,stamp):return (0.,0.,0.) if self.tf_available else None
    def other_frozen_pallet_centers_map(self):return [(1.10,.62),(1.10,-.60)]
    def source_is_in_warehouse_zone(self,x,y):return False
    def params(self,k):return {'body_half_width_m':.139,'pick_lidar_acquire_timeout_s':6.,
        'nav2_pick_docking_trial_enabled':True,'pick_lidar_standoff_m':.60,
        'nav_speed_pick_approach_mps':.12,'pick_local_hop_m':.23,'initial_pick_view_standoff_m':1.10,
        'front_edge_x_m':.15,'rear_edge_x_m':-.15}[k]
    def emit(self,msg):self.events.append(msg)
    def begin_pick_predock(self,face,mp):self.docks.append(('PREDOCK',face,mp));self.state='NAV_TO_PICK_STANDOFF'
    def dock_trial_start(self,face):self.docks.append(('DIRECT',face));self.state='PICK_LIDAR_DOCK_INSIDE'
    def make_goal(self,pose):return pose
    def transition(self,state,reason):self.state=state
    def send_action(self,kind,goal,next_state):self.goals.append((kind,goal,next_state));self.active_action=kind
    def fail(self,msg):raise AssertionError(msg)
    def advance_source_view(self,*args):raise AssertionError('LiDAR must never change viewpoint blindly')
    def scan(self,stamp,observe_only=False):
        now=time.monotonic();self.scan_time=now;self.survey_lidar_stamp_ns=stamp
        self.survey_lidar_cache.append((stamp,now,self.points))
        return self.tick(observe_only=observe_only)


def test_p2_cached_scan_recovers_after_latest_tf_miss_and_shifted_prior():
    points=[(1.1,side*(.18+i*.01)) for side in (-1,1) for i in range(6)]
    robot=PalletMock(points)
    robot.tf_available=False
    robot.scan(100)
    assert robot.state=='PICK_LIDAR_ACQUIRE' and robot.pick_lidar_last_scan_ns==0
    assert not robot.goals and not robot.docks
    robot.tf_available=True
    for stamp in (101,102,103):robot.scan(stamp)
    assert robot.pick_lidar_last_scan_ns==102
    assert robot.pick_locked_front_leg_source_id==1 and len(robot.docks)==1
    assert robot.docks[0][0]=='DIRECT' and not robot.goals
    assert abs(robot.docks[0][1][1])<.005


def test_p2_sparse_geometry_observes_then_recovers_without_forward_standoff():
    robot=PalletMock([(1.1,side*y) for side in (-1,1) for y in (.200,.213)])
    for stamp in (100,101,102,103):robot.scan(stamp)
    assert robot.state=='PICK_LIDAR_ACQUIRE' and not robot.goals and not robot.docks
    robot.pick_lidar_acquire_started=time.monotonic()-7
    robot.scan(104)
    assert robot.state=='SECOND_LOCK_BACKOFF' and not robot.goals and not robot.docks
    assert robot.backoff_count==1 and robot.survey_current['source_id']==1


def test_oblique_recovery_does_not_close_range_or_repeat_nav_goal():
    robot=PalletMock([]); robot.view_pose=(0.,-.65,0.)
    face=(1.1,.12,0.)
    robot.recover_locked_lidar_view('COARSE_VIEW_ONLY',face)
    assert len(robot.goals)==1 and not robot.docks
    _,g,_=robot.goals[0]
    assert math.hypot(g[0]-face[0],g[1]-face[1])>=math.hypot(robot.view_pose[0]-face[0],robot.view_pose[1]-face[1])-1e-9
    robot.active_action=None; robot.recover_locked_lidar_view('OPENING_UNRESOLVED')
    assert len(robot.goals)==1 and robot.backoff_count==1
    robot.recover_locked_lidar_view('OPENING_UNRESOLVED')
    assert len(robot.goals)==1 and robot.backoff_count==1


@pytest.mark.parametrize('obstacle',[False,True])
def test_live_aperture_consensus_only_requests_handoff_when_approach_clear(obstacle):
    pts=[(1.1,side*(.18+i*.01)) for side in (-1,1) for i in range(6)]
    if obstacle: pts.append((.60,0.))
    robot=PalletMock(pts)
    answers=[robot.scan(stamp,observe_only=True) for stamp in (100,101,102,103)]
    assert bool(answers[-1]) is (not obstacle)
    assert not robot.goals and not robot.docks and not hasattr(robot,'pick_locked_front_leg_source_id')


class StationaryTfBuffer:
    def __init__(self, robot):
        self.robot=robot
        self.odom=(0.,0.,0.)
        self.map_odom=(0.,0.,0.)
        self.odom_age=.06
        self.map_available=True
    def lookup_transform(self, parent, child, stamp):
        if (parent,child)==('odom','base_link'):
            x,y,a=self.odom
        elif (parent,child)==('map','odom') and self.map_available:
            x,y,a=self.map_odom
        else:
            raise LookupError('missing transform')
        ns=self.robot.get_clock().now().nanoseconds-int(self.odom_age*1e9)
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
            sec=ns//1000000000,nanosec=ns%1000000000)),transform=SimpleNamespace(
                translation=SimpleNamespace(x=x,y=y),rotation=SimpleNamespace(
                    x=0.,y=0.,z=math.sin(a/2),w=math.cos(a/2))))


class StationaryPalletMock(PalletMock):
    def __init__(self,points):
        super().__init__(points)
        self.tf_available=False  # all historical TFs unavailable, as in P2 wait
        self.wheel_odom_stopped_since=time.monotonic()-1.
        self.wheel_odom_seen_at=time.monotonic()
        self.tf_buffer=StationaryTfBuffer(self)
    def get_clock(self):
        return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=time.monotonic_ns()))
    def params(self,k):
        return 'map' if k=='fixed_map_frame' else super().params(k)
    def fresh_scan(self):
        self.wheel_odom_seen_at=time.monotonic()
        self.scan(time.monotonic_ns())


def stationary_robot():
    return StationaryPalletMock([(1.1,side*(.18+i*.01))
                               for side in (-1,1) for i in range(6)])


@pytest.mark.parametrize('source_id',[0,1,2,3])
def test_stationary_missing_historical_tf_preserves_source_and_docks_after_three_scans(source_id):
    robot=stationary_robot()
    robot.survey_current['source_id']=source_id
    for _ in range(2):
        robot.fresh_scan()
        assert not robot.docks and not robot.goals
    robot.fresh_scan()
    assert robot.state=='PICK_LIDAR_DOCK_INSIDE'
    assert robot.pick_locked_front_leg_source_id==source_id
    assert robot.survey_current['source_id']==source_id
    assert len(robot.docks)==1 and robot.docks[0][0]=='DIRECT' and not robot.goals
    assert any('PICK_LIDAR_SYNC_STATIONARY: P%d' % (source_id+1) in e for e in robot.events)


@pytest.mark.parametrize('condition',['moving','active_action','stale_feedback','recent_stop',
    'stale_header','future_header','stale_receipt','stale_odom','odom_before_stop','missing_map','wrong_state'])
def test_stationary_fallback_refuses_wrong_pose(condition):
    robot=stationary_robot(); now=time.monotonic(); stamp=time.monotonic_ns(); receipt=now
    if condition=='moving':robot.wheel_odom_stopped_since=None
    if condition=='active_action':robot.active_action='nav'
    if condition=='stale_feedback':robot.wheel_odom_seen_at=now-.5
    if condition=='recent_stop':robot.wheel_odom_stopped_since=now-.1
    if condition=='stale_header':stamp-=500_000_000
    if condition=='future_header':stamp+=500_000_000
    if condition=='stale_receipt':receipt-=.5
    if condition=='stale_odom':robot.tf_buffer.odom_age=.8
    if condition=='odom_before_stop':
        robot.wheel_odom_stopped_since=now-.40;robot.tf_buffer.odom_age=.6
    if condition=='missing_map':robot.tf_buffer.map_available=False
    if condition=='wrong_state':robot.state='PICK_LIDAR_DOCK_INSIDE'
    assert robot.pick_lidar_stationary_scan_poses(stamp,receipt,now) is None


def test_stationary_pose_pair_uses_same_robot_pose_and_map_transform():
    robot=stationary_robot();robot.tf_buffer.odom=(.4,-.1,.3)
    robot.tf_buffer.map_odom=(.1,.2,math.pi/2)
    now=time.monotonic()
    odom,map_pose=robot.pick_lidar_stationary_scan_poses(time.monotonic_ns(),now,now)
    assert odom==pytest.approx((.4,-.1,.3))
    assert map_pose==pytest.approx((.2,.6,math.pi/2+.3))


def test_exact_scan_is_preferred_even_if_stationary_fallback_available():
    robot=stationary_robot();robot.tf_available=True
    robot.fresh_scan() # first newest-scan historical lookup misses, fallback may run
    robot.events=[]
    # Create two untouched cache entries; older exact match must win over newest fallback.
    for _ in range(2):
        stamp=time.monotonic_ns(); now=time.monotonic()
        robot.survey_lidar_cache.append((stamp,now,robot.points))
        robot.survey_lidar_stamp_ns=stamp
    older=robot.survey_lidar_cache[-2][0]
    robot.tick()
    assert robot.pick_lidar_last_scan_ns==older
    assert not any('PICK_LIDAR_SYNC_STATIONARY' in e for e in robot.events)


def test_stationary_fallback_does_not_reuse_scan_or_dispatch_without_geometry():
    robot=stationary_robot();robot.fresh_scan(); stamp=robot.pick_lidar_last_scan_ns
    for _ in range(5):robot.tick()
    assert robot.pick_lidar_last_scan_ns==stamp and len(robot.pick_lidar_samples)==1
    assert not robot.docks and not robot.goals
    empty=StationaryPalletMock([])
    for _ in range(3):empty.fresh_scan()
    assert not empty.docks and not empty.goals


def test_wheel_stop_interval_resets_after_motion_invalid_sample_and_feedback_gap():
    file=ROOT/'robot_base_io/robot_base_io/behaviors.py'
    node=next(n for n in ast.walk(ast.parse(file.read_text()))
              if isinstance(n,ast.FunctionDef) and n.name=='on_wheel_odom')
    clock=SimpleNamespace(t=10.)
    scope=dict(math=math,time=SimpleNamespace(monotonic=lambda:clock.t))
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(file),'exec'),scope)
    robot=SimpleNamespace(wheel_odom_seen_at=0.)
    def sample(v,w):
        msg=SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
            orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))),twist=SimpleNamespace(
            twist=SimpleNamespace(linear=SimpleNamespace(x=v),angular=SimpleNamespace(z=w))))
        scope['on_wheel_odom'](robot,msg)
    sample(0.,0.);assert robot.wheel_odom_stopped_since==10.
    clock.t=10.06;sample(.002,.003);assert robot.wheel_odom_stopped_since==10.
    clock.t=10.12;sample(0.,.03);assert robot.wheel_odom_stopped_since is None
    clock.t=10.18;sample(0.,0.);assert robot.wheel_odom_stopped_since==10.18
    clock.t=10.24;sample(float('nan'),0.);assert robot.wheel_odom_stopped_since is None
    clock.t=10.30;sample(0.,0.);assert robot.wheel_odom_stopped_since==10.30
    clock.t=10.90;sample(0.,0.);assert robot.wheel_odom_stopped_since==10.90
