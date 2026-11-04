#!/usr/bin/env python3
"""Real hardware-interface invariants, with no ROS or CAN operations."""
import math
from pathlib import Path
import sys
import unittest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hardware_command_guard import HardwareCommandGuard, ChassisHealth, driver_fields


class HardwareGuardTests(unittest.TestCase):
    def robot(self):
        path=Path(__file__).resolve().parents[1]/'config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml'
        return yaml.safe_load(path.read_text())['robot']

    def test_disabled_and_requires_post_enable_command(self):
        g=HardwareCommandGuard(self.robot());g.receive(0,.1,0,0)
        self.assertEqual(g.tick(.01,.02),(0,0))
        self.assertTrue(g.enable(True,.1));self.assertEqual(g.tick(.11,.02),(0,0))
        g.receive(0,.1,0,.12);self.assertNotEqual(g.tick(.12,.02),(0,0))

    def test_vector_cap_and_polar_rates_through_turns_and_reversal(self):
        robot=self.robot();g=HardwareCommandGuard(robot,speed_limit=.05);g.enable(True,0.)
        previous=g.plant.control
        for step in range(600):
            target=[(.1,.1),(-.1,.1),(-.1,-.1),(.1,-.1),(0.,0.),(0.,.1)][step//100]
            now=step*.02;g.receive(*target,0.,now);out=g.tick(now,.02);current=g.plant.control
            self.assertLessEqual(math.hypot(*out),.05+1e-9)
            self.assertLessEqual(abs(current[0]-previous[0])/.02,.2+1e-9)
            self.assertLessEqual(abs(math.atan2(math.sin(current[1]-previous[1]),math.cos(current[1]-previous[1])))/.02,.8+1e-9)
            previous=current
        self.assertEqual(robot,self.robot())  # commissioning cap does not change YAML/model

    def test_timeout_latches_zero_and_never_resumes_cached_command(self):
        g=HardwareCommandGuard(self.robot());g.enable(True,0.)
        for i in range(30):g.receive(.1,.1,0.,i*.02);g.tick(i*.02,.02)
        self.assertNotEqual(g.applied,(0.,0.))
        self.assertEqual(g.tick(1.,.02),(0.,0.));self.assertFalse(g.enabled)
        g.receive(.1,.1,0.,1.01);self.assertEqual(g.tick(1.02,.02),(0.,0.))
        g.enable(True,1.03);self.assertEqual(g.tick(1.04,.02),(0.,0.))
        self.assertEqual(g.tick(1.5,.4),(0.,0.));self.assertFalse(g.enabled)

    def test_invalid_axis_and_emergency_require_manual_enable(self):
        for command in [(0.,.1,.01),(.1,float('nan'),0.),(.1,0.,float('inf'))]:
            g=HardwareCommandGuard(self.robot());g.enable(True,0.)
            self.assertFalse(g.receive(*command,0.));self.assertFalse(g.enabled)
        g=HardwareCommandGuard(self.robot());g.enable(True,0.);g.set_emergency(True)
        self.assertFalse(g.enable(True,.1));g.set_emergency(False)
        self.assertFalse(g.enabled);self.assertTrue(g.enable(True,.2))

    def test_fields_are_cartesian_body_velocity_not_side_slip_degrees(self):
        self.assertEqual(driver_fields((.03,-.04),7,'omni'),(7,.03,0.,-.04))
        self.assertEqual(driver_fields((-.03,.04),8,'omni'),(8,-.03,0.,.04))
        self.assertEqual(driver_fields((.1,math.pi/2),6,'diff'),(6,.1,90.,0.))
        for gear in [None,True,16,'7']:
            with self.assertRaises(ValueError):driver_fields((0.,0.),gear,'omni')

    def test_feedback_mode_gear_timeout_and_estop(self):
        h=ChassisHealth();self.assertTrue(h.check(0.,7))
        h.ctrl(7,.01,-.02,90.,0.);h.io(False,0.)
        self.assertEqual(h.check(.1,7),'');self.assertAlmostEqual(h.velocity[2],math.pi/2)
        self.assertEqual(h.check(.1,8),'gear_mismatch')
        h.io(False,.1,True);self.assertEqual(h.check(.1,7),'manual_control_active')
        h.io(True,.1);self.assertEqual(h.check(.1,7),'chassis_estop')
        h.io(False,.1);self.assertEqual(h.check(.5,7),'chassis_feedback_stale_or_invalid')
        h.ctrl(7,0.,0.,0.,.5);self.assertEqual(h.check(.5,7),'io_feedback_stale')


if __name__=='__main__':unittest.main()
