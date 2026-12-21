"""Offline tests of the actual docking synchronization helpers (no ROS)."""
import ast
from pathlib import Path
from types import SimpleNamespace

SOURCE = Path(__file__).resolve().parents[2] / 'robot_pallet/robot_pallet/behaviors.py'


def methods():
    parsed = ast.parse(SOURCE.read_text())
    names = {'dock_trial_next_synced_scan', 'dock_trial_reference_stamp_ns'}
    functions = [node for node in ast.walk(parsed)
                 if isinstance(node, ast.FunctionDef) and node.name in names]
    scope = {}
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), 'exec'), scope)
    return scope


def test_newest_scan_waits_for_tf_older_scan_is_processed_once():
    f = methods()['dock_trial_next_synced_scan']
    robot = SimpleNamespace(survey_lidar_cache=[(100,9.80,'old'),(200,9.95,'new')],
                            pick_dock_last_scan_ns=0,
                            dock_trial_odom_at_scan=lambda stamp: (1.,2.,3.) if stamp==100 else None)
    assert f(robot,10.) == (100,9.80,'old',(1.,2.,3.),True)
    robot.pick_dock_last_scan_ns=100
    assert f(robot,10.) == (0,None,None,None,True)
    robot.dock_trial_odom_at_scan=lambda stamp: (2.,3.,4.)
    assert f(robot,10.) == (200,9.95,'new',(2.,3.,4.),True)
    robot.pick_dock_last_scan_ns=200
    assert f(robot,10.) == (0,None,None,None,False)


def test_old_scan_does_not_renew_reference():
    f = methods()['dock_trial_next_synced_scan']
    robot = SimpleNamespace(survey_lidar_cache=[(100,9.,'old')],pick_dock_last_scan_ns=0,
                            dock_trial_odom_at_scan=lambda stamp: (1.,2.,3.))
    assert f(robot,10.) == (0,None,None,None,False)


def test_heartbeat_reference_timestamp_does_not_advance_without_scan():
    f=methods()['dock_trial_reference_stamp_ns']
    clock=SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_000_000_000))
    robot=SimpleNamespace(get_clock=lambda:clock,pick_dock_last_scan_ns=9_700_000_000,
                          pick_dock_last_measurement_at=9.7)
    assert f(robot,10.) == 9_700_000_000
    clock.now=lambda:SimpleNamespace(nanoseconds=11_000_000_000)
    assert f(robot,11.) == 9_700_000_000
    robot.pick_dock_last_scan_ns=10_950_000_000
    assert f(robot,11.) == 10_950_000_000
    robot.pick_dock_last_scan_ns=0
    robot.pick_dock_last_measurement_at=10.75
    assert f(robot,11.) == 10_750_000_000
