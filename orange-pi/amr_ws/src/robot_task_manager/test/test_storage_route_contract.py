"""Offline checks of storage geometry, action ownership, and integration config."""
import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET
import yaml

from robot_warehouse.storage_geometry import storage_goal_obstruction
from robot_warehouse.virtual_warehouse import (
    propose_virtual_warehouse, backoff_unoccupied_slots, validate_slot_group,
)
from robot_warehouse.warehouse_routes import WarehouseRouteMixin
from robot_warehouse.storage_axis import XY_TOL_M,YAW_TOL_RAD,STOP_V_MPS,STOP_W_RADPS
from robot_motion_controller.servo import body_goal_to_map

ROOT = Path(__file__).resolve().parents[2]
SETTINGS = yaml.safe_load((ROOT/'robot_warehouse/config/warehouse.yaml').read_text())['virtual_warehouse']


def test_loaded_dimensions_and_layout():
    assert SETTINGS['robot_width_m'] == SETTINGS['pallet_width_m'] == .46
    assert SETTINGS['robot_length_m'] == .38
    slots = propose_virtual_warehouse((0,0,0), SETTINGS)
    assert math.isclose(slots['A11']['map_pose'][0], .55)
    assert math.isclose(slots['A11']['map_pose'][1], 1.19)
    assert math.isclose(slots['B11']['map_pose'][0], 1.21)
    assert math.isclose(slots['A11']['map_pose'][2], math.pi/2)


def test_empty_slot_group_not_rejected_by_old_five_cm_gate():
    class EmptyGrid:
        res = .025
        w = 100
        def safe_box(self, *args): return True
        def cell(self, *args): return (0,0)
    assert validate_slot_group(EmptyGrid(), (0,0,0), (.55,.81), SETTINGS) is not None


def test_adjacent_pallet_in_other_column_no_backoff():
    assert storage_goal_obstruction([(0.4,.66-.23)], (0,0,0), (.4,0,0), SETTINGS) is None


def test_already_placed_pallet_in_front_does_not_trigger_wall_gap():
    # Near edge of nominal prior pallet relative to the new drop pose is .23.
    assert storage_goal_obstruction([(.63,.20), (.63,-.20)], (0,0,0), (.4,0,0), SETTINGS,
                                    [('A11',(.78,0,0))]) is None


def test_path_obstacle_is_not_drop_occupancy():
    assert storage_goal_obstruction([(.25,0)], (0,0,0), (.60,0,0), SETTINGS) is None


def test_true_goal_overlap_detected():
    hit = storage_goal_obstruction([(.42,.05)], (0,0,0), (.40,0,0), SETTINGS)
    assert hit['kind'] == 'MEASURED_GOAL_FOOTPRINT_HIT'
    hit = storage_goal_obstruction([(.42,.05)], (0,0,0), (.40,0,0), SETTINGS,
                                   [('A11',(.42,0,0))])
    assert hit['kind'] == 'OCCUPIED_PALLET_OVERLAP'


def test_pose_rotation_and_self_returns():
    yaw = .73
    b = (1.0,2.0,yaw)
    goal = body_goal_to_map(*b,.4,0,0)
    assert storage_goal_obstruction([(.42,0)], b, goal, SETTINGS) is not None
    assert storage_goal_obstruction([(.10,.2),(-.2,0)], b, goal, SETTINGS) is None
    assert storage_goal_obstruction([(.42,0)], None, goal, SETTINGS) is None


def test_backoff_preserves_home_axis_and_occupied():
    home = (2.0,-1.0,.7)
    slots = propose_virtual_warehouse(home, SETTINGS)
    shifted = backoff_unoccupied_slots(home, SETTINGS, slots, {'A11': True}, 'A21')
    assert shifted['A11'] == slots['A11'] and shifted['B11'] == slots['B11']
    assert math.isclose(shifted['A21']['home_pose']['y'], slots['A21']['home_pose']['y']-.1)
    assert math.isclose(shifted['A21']['home_pose']['x'], slots['A21']['home_pose']['x'])
    assert backoff_unoccupied_slots(home, SETTINGS, shifted, {'A11':True}, 'A21') is None


class MockStorage(WarehouseRouteMixin):
    def __init__(self):
        self.slot = 'A11'
        self.home_map = (1,2,.7)
        self.warehouse = {'slots': {'A11': {'robot_drop_pose': {'x':.55,'y':1.19,'yaw':0}}}}
        self.virtual_settings = SETTINGS
        self.nav_client = SimpleNamespace(server_is_ready=lambda: True)
        self.state = 'NAV_SLOT'
        self.retrace_trails = {'drop': []}
        self.speed_updates = 0
        self.robot_pose = (0.,0.,0.)
        self.active_action = None
        self.goal_handle = None
        self.survey_lidar_stamp_ns = 1
        self.survey_lidar_received_at = time.monotonic()
        self.events = []
        self.sent = []
    def map_pose_from_home(self, p): return body_goal_to_map(*self.home_map,p['x'],p['y'],p['yaw'])
    def current_map_pose_at(self, stamp): return None
    def current_locked_source_map_pose_at(self, stamp): return None
    def params(self, key): return .6
    def emit(self, msg): self.events.append(msg)
    def current_map_pose(self): return self.robot_pose
    def storage_nav_goal(self, p): return self.storage_entry_pose(p)
    def transition(self, state, reason): self.state = state
    def publish_nav_speed_limit(self): self.speed_updates += 1
    def send_action(self, *args): self.sent.append(args); self.active_action = 'nav'
    def fail(self, msg): raise AssertionError(msg)
    def stop_motion(self): self.events.append('STOP')


def test_missing_scan_time_tf_does_not_block_navigation_or_shift_goal():
    robot = MockStorage()
    robot.dock_slot_tick()
    assert len(robot.sent) == 1
    kind, entry, next_state = robot.sent[0]
    assert kind == 'nav' and next_state == 'DOCK_SLOT'
    drop=robot.storage_drop_pose()
    assert math.isclose(entry[2], .7+math.pi/2)
    assert math.isclose(math.dist(entry[:2], drop[:2]), .40)
    robot.robot_pose = entry
    robot.dock_slot_tick()
    # No local command while action is still active at the entry.
    assert robot.state == 'NAV_SLOT' and robot.speed_updates == 0
    assert len(robot.sent) == 1


def test_wait_if_cancel_pending_not_second_action():
    robot = MockStorage()
    robot.active_action = 'nav'
    robot.storage_cancel_for_backoff = True
    robot.storage_cancel_request_pending = True
    robot.dock_slot_tick()
    assert not robot.sent


def test_blockage_wait_not_cleared_by_missing_transform():
    robot = MockStorage()
    robot.storage_wait_blocked = True
    robot.storage_backoff_scan_ns = 0
    robot.dock_slot_tick()
    assert not robot.sent and robot.storage_wait_blocked


def test_nav2_plugins_and_bts_explicit_selection():
    cfg = yaml.safe_load((ROOT/'robot_nav/config/nav2_params.yaml').read_text())
    c = cfg['controller_server']['ros__parameters']
    assert c['controller_plugins'] == ['FollowPath']
    assert c['FollowPath']['plugin'] == 'dwb_core::DWBLocalPlanner'
    assert 'ObstacleFootprint' in c['FollowPath']['critics']
    assert c['FollowPath']['min_vel_y'] == c['FollowPath']['max_vel_y'] == 0.0
    assert c['FollowPath']['vy_samples'] == 1
    assert c['FollowPath']['xy_goal_tolerance'] == c['general_goal_checker']['xy_goal_tolerance']
    bt = ET.parse(ROOT/'robot_nav/behavior_trees/nav_slot_entry.xml')
    assert bt.find('.//FollowPath').attrib['goal_checker_id'] == 'general_goal_checker'
    assert len(list(bt.iter('FollowPath'))) == 1
    assert len(list(bt.iter('ComputePathToPose'))) == 1
    assert XY_TOL_M == .02 and YAW_TOL_RAD == .035
    assert STOP_V_MPS == .010 and STOP_W_RADPS == .020
    p = cfg['planner_server']['ros__parameters']
    assert p['planner_plugins'] == ['GridBased']
    assert p['GridBased']['tolerance'] == 0.0
    assert p['GridBased']['use_astar'] is True
    for file in (ROOT/'robot_nav/behavior_trees').glob('*.xml'):
        tree = ET.parse(file)
        for node in tree.iter('FollowPath'):
            assert node.attrib['goal_checker_id'] in c['goal_checker_plugins']
            assert node.attrib['controller_id'] in c['controller_plugins']
        for tag in ('ComputePathToPose','ComputePathThroughPoses'):
            for node in tree.iter(tag):
                assert node.attrib['planner_id'] in p['planner_plugins']
    assert not (ROOT/'robot_nav/src/axis_path_controller.cpp').exists()
    assert 'GoalDist.class' not in c['FollowPath']
    assert c['FollowPath']['linear_granularity'] == .025
    assert not (ROOT/'robot_nav/src/precision_goal_critic.cpp').exists()
    for file in (ROOT/'robot_nav/behavior_trees').glob('*.xml'):
        assert not list(ET.parse(file).iter('Spin'))
    assert not (ROOT/'robot_nav/axis_controller_plugin.xml').exists()


def test_no_legacy_servo_or_docking_timeout_in_storage_dispatch():
    source = (ROOT/'robot_warehouse/robot_warehouse/warehouse_routes.py').read_text()
    tree = ast.parse(source)
    assert not any(isinstance(n, ast.Name) and n.id=='servo_to_target' for n in ast.walk(tree))
    mission = (ROOT/'robot_task_manager/robot_task_manager/mission.py').read_text()
    assert 'Docking timeout' not in mission
    assert 'self.begin_storage_axis()' in mission
    assert 'STORAGE_PLACE_AXIS_DONE' in source


def _guard_functions():
    tree = ast.parse((ROOT/'robot_nav/scripts/scan_guard.py').read_text())
    funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in
             ('point_in_rotated_footprint','collides_on_path','nav_nearest_front_gap')]
    cls = next(n for n in tree.body if isinstance(n,ast.ClassDef) and any(
        isinstance(f,ast.FunctionDef) and f.name=='storage_nav_guard' for f in n.body))
    funcs.extend(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='storage_nav_guard')
    def twist(): return SimpleNamespace(linear=SimpleNamespace(x=0.), angular=SimpleNamespace(z=0.))
    ns = {'math':math, 'Twist':twist, 'nav_front_points':lambda s,c:s}
    exec(compile(ast.fix_missing_locations(ast.Module(body=funcs,type_ignores=[])), '<guard>', 'exec'),ns)
    return ns,twist


def test_storage_braking_guard_preserves_clear_command_and_neighbour():
    ns,twist = _guard_functions()
    params = {'scan_timeout_s':.6,'nav_front_slow_m':.1,'nav_front_avoid_margin_m':.015,
              'storage_linear_decel_mps2':.16,'storage_angular_decel_radps2':.30,'command_timeout_s':.35}
    robot = SimpleNamespace(scan=[(.23,-.20)],scan_at=1.,scan_stamp=1,nav_front_cache_key=None,nav_front_cache_points=None,p=lambda k:params[k])
    cmd=twist();cmd.linear.x=.035
    out,reason=ns['storage_nav_guard'](robot,1.01,cmd,{'footprint_half_x':.19,'footprint_half_y':.23,'laser_x':0.,'laser_y':0.,'laser_yaw':0.},{})
    assert reason=='STORAGE_NAV2_PATH_CLEAR' and out.linear.x==.035
    robot.scan=[(.21,0.)]
    robot.scan_stamp=2
    out,reason=ns['storage_nav_guard'](robot,1.01,cmd,{'footprint_half_x':.19,'footprint_half_y':.23,'laser_x':0.,'laser_y':0.,'laser_yaw':0.},{})
    assert out.linear.x < .035
    out,reason=ns['storage_nav_guard'](robot,2.,cmd,{'footprint_half_x':.19,'footprint_half_y':.23,'laser_x':0.,'laser_y':0.,'laser_yaw':0.},{})
    assert out.linear.x==0 and reason=='STORAGE_LIVE_SCAN_STALE'


def test_physical_body_and_offset_cargo_goal():
    assert SETTINGS['body_length_m'] == .30 and SETTINGS['body_width_m'] == .278
    # Actual reported point is outside body and ahead of rear-offset cargo.
    assert storage_goal_obstruction([(.55,-.223)],(0,0,0),(.40,0,0),SETTINGS,
                                    cargo_offset_x_m=-.045) is None
    assert storage_goal_obstruction([(.49,-.223)],(0,0,0),(.40,0,0),SETTINGS,
                                    cargo_offset_x_m=-.045) is not None
    assert storage_goal_obstruction([(.54,0.)],(0,0,0),(.40,0,0),SETTINGS,
                                    cargo_offset_x_m=-.045) is not None


def test_five_cm_candidate_preserves_occupied_and_pitch():
    home=(0.,0.,0.); slots=propose_virtual_warehouse(home, SETTINGS)
    shifted=backoff_unoccupied_slots(home,SETTINGS,slots,{'A11':True},'A21',step_m=.05)
    assert shifted['A11']==slots['A11'] and shifted['B11']==slots['B11']
    assert math.isclose(shifted['A21']['home_pose']['y'],.76)


def test_local_backoff_chooses_minimum_and_never_dispatches_nav():
    # Use HOME-aligned coordinates; robot is at entry, facing +Y.
    for front, expected in ((.14,.05),(.07,.10),(.01,None)):
        r=MockStorage(); r.home_map=(0.,0.,0.); r.slot='A21'; r.state='DOCK_SLOT'
        r.virtual_slots=propose_virtual_warehouse(r.home_map,SETTINGS); r.occupied={'A11':True}
        r.warehouse={'slots':{'A21':{'robot_drop_pose':r.virtual_slots['A21']['home_pose']}}}
        r.storage_axis_path=[]; r.publish_dock=lambda v,w: None
        goal=r.storage_drop_pose(); scan=r.storage_entry_pose(goal)
        r.storage_obstacle_snapshot=(((.40+front,0.),),scan,SETTINGS,[],0.)
        def commit(candidate):
            r.virtual_slots=candidate
            r.warehouse['slots']['A21']['robot_drop_pose']=candidate['A21']['home_pose']
            return True
        r.shift_warehouse_for_front_obstacle=commit
        r.storage_backoff_after_release()
        if expected is None:
            assert r.storage_wait_blocked and r.storage_drop_pose()==goal and not r.sent
        else:
            assert math.isclose(goal[1]-r.storage_drop_pose()[1],expected)
            assert not r.sent and r.storage_axis_phase=='BACKOFF_REVERSE'


def test_storage_backoff_reverse_uses_odom_and_returns_to_forward():
    r=MockStorage(); r.state='DOCK_SLOT'; r.storage_axis_phase='BACKOFF_REVERSE'
    r.storage_backoff_target=(-.05,0.,0.); r.storage_backoff_origin=None
    r.pose=(0.,0.,0.); r.current_map_pose=lambda:r.pose
    r.current_fresh_docking_odom_pose=lambda:r.pose
    r.check_motion_health=lambda **kwargs:True
    r.params=lambda k:{'dock_max_v':.035,'dock_max_w':.2,'demo_retrace_lookahead_m':.16,
        'demo_retrace_angular_max_rad_s':.12,'demo_retrace_accel_mps2':.10}[k]
    commands=[]; r.publish_dock=lambda v,w:commands.append((v,w))
    r.storage_backoff_reverse_tick()
    for _ in range(200):
        r.storage_backoff_tick_at-=.05
        r.storage_backoff_reverse_tick()
        v,w=commands[-1]
        assert -.035 <= v <= 0. and abs(w) <= .12
        r.pose=(r.pose[0]+v*.05,0.,0.)
        if r.storage_axis_phase=='FORWARD': break
    assert r.storage_axis_phase=='FORWARD' and -.06 <= r.pose[0] <= -.039
    assert not r.sent
    # A revised drop still ahead needs no reverse at all.
    r.storage_axis_phase='BACKOFF_REVERSE'; r.storage_backoff_target=(.3,0.,0.)
    r.storage_backoff_origin=None; r.storage_backoff_reverse_tick()
    assert r.storage_axis_phase=='FORWARD' and commands[-1]==(0.,0.)
