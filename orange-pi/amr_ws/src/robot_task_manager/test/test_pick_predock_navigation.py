"""Offline regressions for the actual pre-dock methods and action handoff."""
import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET
import yaml

ROOT = Path(__file__).resolve().parents[2]


def load_method(rel, cls, name, scope=None):
    path = ROOT / rel
    tree = ast.parse(path.read_text())
    owner = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls)
    method = next(n for n in owner.body if isinstance(n, ast.FunctionDef) and n.name == name)
    ns = dict(scope or {})
    exec(compile(ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[])),
                 str(path), 'exec'), ns)
    return ns[name]


class GoalStatus:
    STATUS_SUCCEEDED = 4
    STATUS_CANCELED = 5
    STATUS_ABORTED = 6


class Dummy:
    begin_pick_predock = load_method('robot_pallet/robot_pallet/behaviors.py',
                                     'PalletBehaviorMixin', 'begin_pick_predock', {'math': math})
    retry_pick_predock_nav = load_method('robot_pallet/robot_pallet/behaviors.py',
                                     'PalletBehaviorMixin', 'retry_pick_predock_nav')
    on_action_result = load_method('robot_task_manager/robot_task_manager/mission.py',
                                   'MissionFlowMixin', 'on_action_result',
                                   {'GoalStatus': GoalStatus, 'time': time})

    def __init__(self):
        self.state = 'PICK_LIDAR_ACQUIRE'
        self.survey_current = {'source_id': 1}
        self.pick_lidar_stage_count = 0
        self.pick_lidar_stage_active = False
        self.pick_lidar_predock_face_odom = None
        self.survey_lidar_stamp_ns = 100
        self.nav_client = SimpleNamespace(server_is_ready=lambda: True)
        self.nav_view_cancel_pending = False
        self.active_action = None
        self.goal_handle = None
        self.action_started = time.monotonic()
        self.events = []
        self.calls = []
        self.docks = []

    def params(self, name):
        assert name == 'pick_lidar_standoff_m'
        return .60

    def pick_predock_nav_goal(self, pose):
        return SimpleNamespace(pose=SimpleNamespace(header=SimpleNamespace(frame_id="map")), coordinates=pose)
    def emit(self, event): self.events.append(event)
    def transition(self, state, reason): self.state = state
    def send_action(self, kind, goal, next_state):
        assert self.active_action is None
        self.active_action = kind
        self.goal_handle = object()
        self.calls.append((kind, goal, next_state))
    def stop_motion(self): pass
    def dock_trial_start(self, face):
        assert self.active_action is None and self.goal_handle is None
        self.docks.append(face)
        self.active_action = 'dock_trial'
        self.state = 'PICK_LIDAR_DOCK_INSIDE'
    def fail(self, reason): self.state = 'FAULT'; self.events.append(reason)


def finish(status):
    return SimpleNamespace(result=lambda: SimpleNamespace(status=status))


class TestPickPredock(unittest.TestCase):
    def test_p2_standoff_on_rotated_axis(self):
        d = Dummy()
        face_map = (1.80, -.46, math.radians(20))
        face_odom = (1.79, -.47, .35)
        d.begin_pick_predock(face_odom, face_map)
        self.assertEqual(d.state, 'NAV_TO_PICK_STANDOFF')
        self.assertEqual(len(d.calls), 1)
        self.assertEqual(d.docks, [])
        self.assertEqual(d.calls[0][1].pose.header.frame_id, "odom")
        x, y, theta = d.calls[0][1].coordinates
        self.assertAlmostEqual(math.hypot(x-face_odom[0], y-face_odom[1]), .60)
        self.assertAlmostEqual(x, face_odom[0] - .60*math.cos(theta))
        self.assertAlmostEqual(y, face_odom[1] - .60*math.sin(theta))
        self.assertEqual(theta, face_odom[2])
        self.assertEqual(d.pick_lidar_predock_face_odom, face_odom)

    def test_legacy_predock_success_reacquires_instead_of_using_stale_axis(self):
        d = Dummy(); f = (1.79, -.47, .01)
        d.begin_pick_predock(f, (1.80, -.46, .01))
        d.on_action_result(finish(4), 'nav', 'PICK_LIDAR_ACQUIRE')
        self.assertEqual(d.docks, [])
        self.assertIsNone(d.pick_lidar_predock_face_odom)
        self.assertEqual(d.state, 'PICK_LIDAR_ACQUIRE')
        self.assertEqual(d.pick_lidar_last_scan_ns, 100)
        self.assertEqual(d.pick_lidar_samples, [])

    def test_abort_and_cancel_do_not_start_docking(self):
        for status in (5, 6):
            with self.subTest(status=status):
                d = Dummy(); d.begin_pick_predock((1., 0., 0.), (1., 0., 0.))
                d.on_action_result(finish(status), 'nav', 'PICK_LIDAR_ACQUIRE')
                self.assertEqual(d.docks, [])
                if status == 5:
                    self.assertEqual(d.state, 'FAULT')
                else:
                    self.assertEqual(d.state, 'NAV_TO_PICK_STANDOFF')
                    self.assertIsNone(d.active_action)
                    self.assertEqual(d.pick_predock_retry_scan_ns, 100)
                    d.retry_pick_predock_nav()
                    self.assertEqual(len(d.calls), 1)
                    d.survey_lidar_stamp_ns = 101
                    d.retry_pick_predock_nav()
                    self.assertEqual(len(d.calls), 2)
                    self.assertEqual(d.calls[0], d.calls[1])
                    self.assertEqual(d.docks, [])
                    d.on_action_result(finish(4), 'nav', 'PICK_LIDAR_ACQUIRE')
                    self.assertEqual(d.docks, [])
                    self.assertEqual(d.state, 'PICK_LIDAR_ACQUIRE')
                    self.assertEqual(d.pick_lidar_last_scan_ns, 101)

    def test_existing_precise_plugins_and_speed_profile(self):
        cfg = yaml.safe_load((ROOT/'robot_nav/config/nav2_params.yaml').read_text())
        ctrl = cfg['controller_server']['ros__parameters']
        planner = cfg['planner_server']['ros__parameters']
        tree = ET.parse(ROOT/'robot_nav/behavior_trees/nav_pick_predock.xml')
        path = tree.find('.//FollowPath').attrib
        self.assertIn(path['controller_id'], ctrl['controller_plugins'])
        self.assertIn(path['goal_checker_id'], ctrl['goal_checker_plugins'])
        self.assertIn(tree.find('.//ComputePathToPose').attrib['planner_id'], planner['planner_plugins'])
        self.assertEqual(ctrl[path['goal_checker_id']]['xy_goal_tolerance'], .070)  # outside only; OpenNav still owns physical docking
        self.assertEqual(ctrl['controller_plugins'], ['FollowPath'])
        self.assertEqual(ctrl[path['controller_id']]['max_vel_x'], .16)
        self.assertEqual(path['controller_id'], 'FollowPath')
        task = yaml.safe_load((ROOT/'robot_task_manager/config/task_params.yaml').read_text())
        task_params = next(v['ros__parameters'] for v in task.values() if 'ros__parameters' in v)
        self.assertEqual(task_params['pick_lidar_standoff_m'], .60)
        self.assertEqual(task_params['nav_speed_pick_approach_mps'], .12)

    def test_live_observation_and_no_stale_predock(self):
        mission = (ROOT/'robot_task_manager/robot_task_manager/mission.py').read_text()
        pallet = (ROOT/'robot_pallet/robot_pallet/behaviors.py').read_text()
        handoff = (ROOT/'robot_pallet/robot_pallet/task_handoff.py').read_text()
        self.assertNotIn('request_lidar_stage_dock_handoff', pallet + handoff)
        self.assertNotIn('pick_lidar_stage_cancel_pending', mission)
        self.assertIn('self.observe_active_source_during_nav(now)', mission)
        self.assertIn('self.pick_lidar_acquire_tick(observe_only=True)', handoff)
        self.assertIn('self.dock_trial_start(measured)', pallet)
        self.assertNotIn('self.begin_pick_predock(measured, face_map)', pallet)
        self.assertNotIn('self.dock_trial_start(predock_face)', mission)


if __name__ == '__main__': unittest.main()


class LiveDummy(Dummy):
    observe_active_source_during_nav = load_method('robot_pallet/robot_pallet/task_handoff.py','PalletNavHandoffMixin','observe_active_source_during_nav')
    on_sensor_handoff_cancel_response = load_method('robot_pallet/robot_pallet/task_handoff.py','PalletNavHandoffMixin','on_sensor_handoff_cancel_response')
    def __init__(self):
        super().__init__()
        self.state = 'NAV_TO_PICK_STANDOFF'
        self.active_action = 'nav'
        self.pick_view_identity_confirmed = False
        self.nav_view_check_at = 0
        self.pick_lidar_samples = []
        self.ready = False
        self.reacquired = 0
        self.callbacks = []
        self.goal_handle = SimpleNamespace(cancel_goal_async=lambda: SimpleNamespace(add_done_callback=self.callbacks.append))
    def check_motion_health(self, **kw): return True
    def track_active_lock2(self, now, moving=False):
        assert moving
        self.pick_view_identity_confirmed = True
        return True
    def refresh_active_moving_bearing(self): pass
    def pick_lidar_acquire_tick(self, observe_only=False):
        assert observe_only
        return self.ready
    def resume_locked_lidar_view(self):
        assert self.active_action is None and self.goal_handle is None
        self.reacquired += 1
        self.state = 'PICK_LIDAR_ACQUIRE'


def test_live_lock_cancel_requires_terminal_result():
    d = LiveDummy()
    d.observe_active_source_during_nav(1.)
    assert d.pick_view_identity_confirmed and not d.callbacks
    d.ready = True
    d.observe_active_source_during_nav(2.)
    assert d.nav_view_cancel_pending and len(d.callbacks) == 1
    d.callbacks[0](SimpleNamespace(result=lambda: SimpleNamespace(goals_canceling=[1])))
    assert d.active_action == 'nav' and d.reacquired == 0 and not d.docks
    d.on_action_result(finish(5), 'nav', 'WAIT_TARGET')
    assert d.reacquired == 1 and d.state == 'PICK_LIDAR_ACQUIRE' and not d.docks


def test_rejected_cancel_does_not_transfer_owner():
    d = LiveDummy(); d.ready = True
    d.observe_active_source_during_nav(1.)
    d.callbacks[0](SimpleNamespace(result=lambda: SimpleNamespace(goals_canceling=[])))
    assert not d.nav_view_cancel_pending and d.active_action == 'nav' and d.reacquired == 0
    d.on_action_result(finish(4), 'nav', 'WAIT_TARGET')
    assert d.reacquired == 1 and not d.docks


def test_storage_destination_confirmation_is_read_only():
    rel = 'robot_nav/robot_nav/task_navigation.py'
    confirm = load_method(rel, 'NavigationTaskMixin', 'confirm_storage_destination', {'math':math})
    events = []
    p = SimpleNamespace(emit=events.append, survey_current={'source_id':1}, slot='A11',
                        storage_drop_pose=lambda: (3.,4.,math.pi/2),
                        storage_entry_pose=lambda drop: (3.,3.6,math.pi/2),
                        state='NAV_TO_PICK_STANDOFF', active_action='nav', occupied={})
    before = dict(vars(p))
    confirm(p)
    assert vars(p) == before
    assert events == ['PICK_STORAGE_DESTINATION_READY: P2 slot=A11 entry=(3.000,3.600,+90.0deg) drop=(3.000,4.000)']
    p.storage_drop_pose = lambda: None
    confirm(p)
    assert len(events) == 1


def test_no_advisory_planner_during_docking_or_lock2():
    files = ('robot_nav/robot_nav/task_navigation.py',
             'robot_pallet/robot_pallet/behaviors.py',
             'robot_survey/robot_survey/behaviors.py',
             'robot_task_manager/robot_task_manager/mission.py')
    for rel in files:
        source = (ROOT / rel).read_text()
        assert 'storage_path_preview' not in source
        assert 'storage_preview_' not in source
        assert 'maybe_plan_storage_preview' not in source
        assert 'PICK_STORAGE_PLAN_' not in source
        assert 'ComputePathToPose' not in source
    mission = (ROOT / files[-1]).read_text()
    assert 'self.confirm_storage_destination()' in mission
    assert 'self.dock_trial_publish_tracked_pose()' in mission
    assert 'PICK_STORAGE_CONFIRMED' in mission


def test_post_drop_heading_can_turn_right_and_not_fixed_180():
    f = load_method('robot_motion_controller/robot_motion_controller/behaviors.py','MotionBehaviorMixin','begin_route_exit_spin',{'math':math,'wrap':lambda a:math.atan2(math.sin(a),math.cos(a))})
    calls=[]
    d=SimpleNamespace(mission=SimpleNamespace(complete=False,delivered=1),survey_items=[{},{}],current_map_pose=lambda:(0.,0.,0.),source_view_candidates=lambda s,p:[(1.,-1.,0.)],params=lambda k:{'return_spin_rad':math.pi,'pick_local_hop_m':.2,'mission_spin_early_accept_deg':4.,'pick_fast_spin_rad_s':.2}[k],check_motion_health=lambda **kw:True,demo_spin_permitted=lambda:True,begin_precision_spin=lambda angle,*a,**kw:calls.append(angle) or True,emit=lambda x:None)
    assert f(d,False) and abs(calls[0]+math.pi/4)<1e-9
