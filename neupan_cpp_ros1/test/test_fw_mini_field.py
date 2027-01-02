#!/usr/bin/env python3
"""No ROS, actuators, or world truth required."""
import math
from pathlib import Path
import sys
import unittest
import hashlib

import numpy as np
import yaml

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG/'scripts'))
from fw_mini_field import FieldSupervisor, BodyYawRate
from dual_ackermann_hardware import DualHardwareLimiter
from fw_mini_2861 import FIELD_CONFIG_HASH, CONFIG_HASH, Backend

FIELD=PKG/'config/fw_mini_2861_field.yaml'
CLEAR=np.array([[3.,.4],[-1.,0.]])
ROUTE=((0.,0.,0.),(2.,0.,0.))


class FieldTest(unittest.TestCase):
    def setUp(self):
        self.cfg=yaml.safe_load(FIELD.read_bytes())
        self.guard=FieldSupervisor(self.cfg,True)
        self.t=3.

    def tick(self,x=0.,y=0.,heading=0.,points=CLEAR,cmd=(.3,.06),rev=1,
             path=ROUTE,done=False,measured=(0.,0.),held=False):
        self.t+=.1
        self.path=self.guard.prepare(rev,path,(x,y,heading),measured,points,self.t,self.t+.15)
        self.status={"reason":"clear"}
        self.cmd,self.hold,self.done=self.guard.apply(cmd,held,done,self.status)

    def test_separate_field_and_baseline_configs(self):
        self.assertEqual(hashlib.sha256(FIELD.read_bytes()).hexdigest(),FIELD_CONFIG_HASH)
        sim=PKG/'sim/2861/2861.yaml'
        self.assertEqual(hashlib.sha256(sim.read_bytes()).hexdigest(),CONFIG_HASH)
        baseline=yaml.safe_load(sim.read_bytes())
        for key in ('robot','ref_speed','step_time','receding','pan','dynamic_avoidance','ipath'):
            self.assertEqual(baseline[key],self.cfg[key])
        self.assertTrue(self.cfg['dual_ackermann']['use_map_pose'])

    def test_field_rolling_limit_matches_2861_planning_in_both_directions(self):
        dual=self.cfg['dual_ackermann']
        baseline=yaml.safe_load((PKG/'sim/2861/2861.yaml').read_bytes())
        limit=baseline['adjust']['planning_steer']
        self.assertAlmostEqual(math.degrees(limit),64.)
        self.assertEqual(self.cfg['adjust']['planning_steer'],limit)
        self.assertEqual(dual['rolling_steering_limit'],limit)
        self.assertLess(limit,dual['steering_limit'])
        for sign in (-1.,1.):
            drive=DualHardwareLimiter(dict(self.cfg['robot'],dual_ackermann=dual))
            self.assertAlmostEqual(self.guard.curvature,drive.curvature)
            for _ in range(50):
                v,w=drive.apply((.15,sign*.95),0.,.02)
            inner=math.atan2(dual['axle_distance']*w,
                             2*v-dual['track_width']*abs(w))
            self.assertAlmostEqual(v,.15)
            self.assertAlmostEqual(inner,sign*limit)
            self.assertEqual(drive.apply((.15,w),0.,.02,emergency=True),(0.,0.))
            self.assertEqual(drive.apply((0.,w),0.,.02),(0.,0.))

    def test_arrived_with_no_qp_is_not_a_fault(self):
        core=object.__new__(Backend)
        reply="0 0 0 0 1 "+"0 "*14
        core.call=lambda line,*unused: ('{"proximity_stop":false}' if line=='STATUS' else
                                        '[]' if line=='PLAN' else reply)
        cmd,held,arrived,_,_=core.step((0.,0.,0.),[],(0.,0.),.1,.2)
        self.assertTrue(arrived)
        self.assertFalse(held)
        self.assertEqual(cmd,(0.,0.))

    def test_map_jump_or_wrong_arrival_holds_for_new_goal(self):
        self.tick()
        self.tick(x=.7)
        self.assertTrue(self.hold)
        self.assertEqual(self.status['reason'],'localization_jump_hold')
        self.tick(x=.7,rev=2)
        self.assertFalse(self.hold)
        self.tick(x=.7,rev=2,done=True)
        self.assertTrue(self.hold)
        self.assertFalse(self.done)

    def test_terminal_miss_latches_until_new_goal_if_behind(self):
        for x in (1.8,2.,2.1,2.2,2.26):
            self.tick(x,.25)
        self.assertTrue(self.hold)
        for i in range(10):
            self.tick(2.26,.25)
            self.assertEqual(self.cmd,(0.,0.))
            self.assertEqual(self.status['reason'],'goal_missed_hold')
            self.assertFalse(self.done)
        self.tick(2.26,.25,rev=2,path=((2.26,.25,0.),(3.4,.25,0.)))
        self.assertFalse(self.hold)

    def test_lateral_pass_with_a_forward_return_path_retries_once(self):
        for i in range(7):
            self.tick(2.31,.9,-1.9)
            if self.path:
                break
        self.assertTrue(self.path)
        self.assertEqual(self.path[-1],ROUTE[-1])
        self.assertTrue(self.guard.retried)

    def test_saved_path_early_crossing_does_not_replan(self):
        self.guard=FieldSupervisor(self.cfg,False)
        path=((0.,0.,0.),(2.5,0.,0.),(3.,1.,0.),(0.,1.,0.),(2.,1.,0.))
        self.tick(2.5,.05,path=path)
        self.assertIsNone(self.path)
        self.assertFalse(self.hold)

    def test_core_stop_is_not_overridden_or_latched_twice(self):
        for d in [.098,.131,.101,.002,.085,.117,.117,.122,.127]:
            self.tick(points=np.array([[.2475+d,.08]]),held=True)
            self.assertTrue(self.hold)
            self.assertEqual(self.cmd,(0.,0.))
        # A fresh core release must not wait for a second history to expire.
        self.tick()
        self.assertFalse(self.hold)
        self.assertAlmostEqual(self.cmd[0],self.cfg["field"]["restart_speed"])
        self.assertAlmostEqual(self.cmd[1]/self.cmd[0],.2)
        self.tick(held=True)
        self.assertTrue(self.hold)
        self.assertEqual(self.cmd,(0.,0.))

    def test_receding_rear_point_does_not_mask_valid_departure(self):
        self.tick(points=np.array([[-.3275,0.]]),cmd=(.18,0.))
        self.assertFalse(self.hold)
        self.assertEqual(self.cmd,(.18,0.))

    def test_core_authorized_turn_has_no_field_sweep_or_approach_cap(self):
        for direct in (True,False):
            self.guard=FieldSupervisor(self.cfg,direct)
            # 13 cm beside the front corner, outside the 12 cm core trigger.
            self.tick(points=np.array([[.22,.31]]),cmd=(.15,.1))
            self.assertFalse(self.hold)
            self.assertEqual(self.cmd,(.15,.1))
            self.tick(points=np.array([[.66,0.]]),cmd=(.7,.0))
            self.assertEqual(self.cmd,(.7,.0))
            self.assertNotIn("front_hold",self.status)

    def test_replanned_approach_retains_goal_and_rejects_a_blocked_wall(self):
        path=((0.,0.,0.),(3.6,0.,0.))
        for i in range(8):
            self.tick(path=path,points=np.column_stack([np.full(33,1.9),np.linspace(-.12,.12,33)]))
            if self.path:break
        self.assertTrue(self.path)
        self.assertEqual(self.path[-1],path[-1])
        for i in range(12):
            self.tick(path=path,rev=2,points=np.column_stack([np.full(201,1.9),np.linspace(-2.,2.,201)]))
            self.assertIsNone(self.path)

    def test_reselect_on_real_drift_without_changing_the_goal(self):
        path = ((0.,0.,0.),(4.,0.,0.))
        obstacle = np.column_stack([np.full(29,2.5),np.linspace(-.1,.1,29)])
        for _ in range(8):
            self.tick(path=path,points=obstacle)
        self.assertEqual(self.guard.detour_count,1)
        self.assertGreater(self.guard.detour_offset,0.)
        # Drift below a left detour. A new left obstruction makes a right
        # candidate preferable and persists across multiple scans.
        points = np.vstack([obstacle,np.column_stack([np.full(40,2.5),np.linspace(.1,1.4,40)])])
        chosen = []
        for j in range(29):
            self.tick(x=.035*j,y=-.014*j,heading=-.08,path=path,points=points)
            if self.path:
                chosen.append(self.path)
        self.assertEqual(len(chosen),1)
        self.assertEqual(chosen[0][-1],path[-1])
        self.assertLess(self.guard.detour_offset,0.)
        self.assertEqual(self.guard.detour_count,2)
        # Same goal, no one-shot flag. One isolated bad scan cannot flip it.
        self.tick(x=1.,y=-.39,path=path,points=obstacle)
        self.assertIsNone(self.path)
        self.tick(x=1.,y=-.39,path=path,points=obstacle,rev=2)
        self.assertEqual(self.guard.detour_count,0)

    def test_no_repeated_side_swaps_at_rest_or_while_held(self):
        path=((0.,0.,0.),(4.,0.,0.))
        points=np.column_stack([np.full(29,2.5),np.linspace(-.1,.1,29)])
        for j in range(120):
            self.tick(path=path,points=points)
        self.assertLessEqual(self.guard.detour_count,2)
        count=self.guard.detour_count
        for _ in range(50):
            self.tick(path=path,points=np.vstack([points,[.34,0.]]),held=True)
            self.assertTrue(self.hold)
        self.assertEqual(count,self.guard.detour_count)


class GyroTest(unittest.TestCase):
    def setUp(self):
        self.g=BodyYawRate(yaml.safe_load(FIELD.read_bytes())["field"]["yaw_feedback"])
        self.g.mount((.020379563,-.264301054,0.,.964224884))
        self.axis=np.array(self.g.axis)
        self.t=10.

    def feed(self,rate,n,parked=False,frame='livox_frame'):
        for _ in range(n):
            self.t+=.005
            self.g.observe(self.t,self.t+.001,frame,self.axis*(rate+.004),self.axis,parked)

    def test_correct_mount_bias_chassis_zero_and_stale_fallback(self):
        np.testing.assert_allclose(self.axis,[-.50969,-.03930,.85946],atol=1.e-5)
        self.feed(0.,230,True)
        self.assertAlmostEqual(self.g.bias,.004)
        for rate in (-.095,.095):
            self.feed(rate,12)
            v,f=self.g.resolve(self.t,.12,0.)
            self.assertAlmostEqual(v,rate)
            self.assertEqual(f["yaw_source"],"livox_imu")
        self.assertEqual(self.g.resolve(self.t+.2,.12,-.07)[0],-.07)
        self.feed(0.,1,frame='unexpected')
        self.assertEqual(self.g.resolve(self.t,.12,.04)[0],.04)

    def test_no_learning_while_driving_or_ignoring_chassis_motion(self):
        self.feed(.005,300)
        self.assertIsNone(self.g.bias)
        self.feed(0.,230,True)
        self.assertEqual(self.g.resolve(self.t,0.,.03)[0],.03)
        self.g.observe(self.t,self.t,'livox_frame',self.axis,self.axis,False)
        self.assertEqual(self.g.resolve(self.t,.1,.06)[0],.06)
        self.feed(0.,15)
        self.g.observe(self.t+.005,self.t+.005,'livox_frame',[math.nan]*3,self.axis,False)
        self.assertEqual(self.g.resolve(self.t+.005,.1,.08)[0],.08)


if __name__=='__main__':
    unittest.main()
