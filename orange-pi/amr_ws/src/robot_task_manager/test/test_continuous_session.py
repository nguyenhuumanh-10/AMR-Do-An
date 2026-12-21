"""Offline regression for the latest continuous mission changes."""
import math
import random
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from robot_core.mission_progress import MissionProgress
from robot_pallet.pallet_nav2_pose import single_observation_goal
from robot_motion_controller.retrace import straight_reverse_command, reverse_metrics


class ContinuousSession(unittest.TestCase):
    def test_inventory_sizes(self):
        for n in (0, 1, 2, 3, 4, 7):
            with self.subTest(n=n):
                p=MissionProgress()
                self.assertFalse(p.complete)
                p.freeze(n)
                self.assertEqual(p.complete,n==0)
                for i in range(n):
                    self.assertEqual(p.record_successful_drop('S%d'%i), 'HOME' if i==n-1 else 'NEXT_SOURCE')
                self.assertTrue(p.complete)
                with self.assertRaises(ValueError): p.freeze(n+1)

    def test_actual_after_drop_dispatch(self):
        source=Path(__file__).resolve().parents[1]/'robot_task_manager'/'mission.py'
        tree=ast.parse(source.read_text())
        node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='continue_session_after_drop')
        ns={}
        exec(compile(ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[])),str(source),'exec'),ns)
        for count in (1,2,3,4,7):
            p=MissionProgress();p.freeze(count);events=[]
            fake=SimpleNamespace(mission=p,survey_items=list(range(count)),home_map=(0,0,0),
                emit=lambda msg:None, select_next_frozen_source=lambda:events.append('NEXT'),
                transition=lambda state,reason:events.append(state),make_goal=lambda pose:pose,
                send_action=lambda kind,goal,state:events.append(state),fail=lambda reason:self.fail(reason))
            for i in range(count):
                p.record_successful_drop('S%d'%i)
                ns['continue_session_after_drop'](fake)
            self.assertEqual(events,['NEXT']*(count-1)+['RETURN_HOME','AFTER_RETURN_HOME'])

    def test_single_frontal_goal_from_home_and_verified_face(self):
        for yaw in (None,0,math.pi/4,-math.pi/2):
            x,y,t=single_observation_goal((0,0,0),(1.65,-1.03),yaw,1.1)
            self.assertAlmostEqual(math.hypot(x-1.65,y+1.03),1.1)
            self.assertAlmostEqual(math.sin(t),(-1.03-y)/1.1)
            self.assertAlmostEqual(math.cos(t),(1.65-x)/1.1)
            if yaw is not None:
                self.assertAlmostEqual(t,yaw)

    def test_reverse_straight_randomized(self):
        rng = random.Random(20261118)
        for distance in (.40, .50):
            for case in range(150):
                theta = rng.uniform(-math.pi, math.pi)
                origin = (rng.uniform(-2,2), rng.uniform(-2,2), theta)
                offset = rng.uniform(-.006,.006)
                pose = [origin[0]-math.sin(theta)*offset,
                        origin[1]+math.cos(theta)*offset,
                        theta+rng.uniform(-.025,.025)]
                last = 0.
                actual_v = actual_w = 0.
                for tick in range(800):
                    dt = rng.uniform(.035,.065)
                    v,w,progress,cross,yaw_err,done = straight_reverse_command(
                        origin, tuple(pose), distance, last, dt,
                        speed=.08,lookahead=.16,w_max=.12,accel=.10,tolerance=.027)
                    self.assertLessEqual(v,0.)
                    self.assertLessEqual(abs(v),.08+1e-9)
                    self.assertLessEqual(abs(w),.12+1e-9)
                    if v == 0.: self.assertEqual(w,0.)
                    last = abs(v)
                    actual_v += max(-.10*dt,min(.10*dt,v-actual_v))
                    actual_w += max(-.28*dt,min(.28*dt,w-actual_w))
                    pose[0]+=dt*actual_v*math.cos(pose[2]);pose[1]+=dt*actual_v*math.sin(pose[2]);pose[2]+=dt*actual_w
                    if done: break
                self.assertTrue(done, (distance,case,pose))
                progress,cross,yaw_err = reverse_metrics(origin,pose)
                self.assertGreaterEqual(progress,distance-.027-1e-6)
                self.assertLess(abs(cross),.012)
                self.assertLess(abs(yaw_err),.05)

    def test_no_turn_on_stop(self):
        for yaw in (0, .05, -.2, math.pi):
            out=straight_reverse_command((0,0,0),(-.50,.01,yaw),.50,.08,.05,
                      speed=.08,lookahead=.16,w_max=.12,accel=.10,tolerance=.027)
            self.assertEqual(out[:2],(0.,0.))
            self.assertTrue(out[-1])

if __name__=='__main__': unittest.main()
