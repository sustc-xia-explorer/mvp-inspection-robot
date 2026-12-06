#!/usr/bin/env python3
"""Gear-6 command constraints and permission lifetimes; never uses ROS/CAN."""
import math
from pathlib import Path
import sys
import unittest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hardware_command_guard import HardwareCommandGuard, driver_fields
from dual_ackermann_hardware import DualHardwareLimiter, RotationLease


def robot():
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/fw_mini_dual_ackermann.yaml').read_text())
    body=dict(cfg['robot']);body['dual_ackermann']=cfg['dual_ackermann'];return body


class DualHardwareTests(unittest.TestCase):
    def test_gear6_and_radians_to_driver_degrees(self):
        self.assertEqual(driver_fields((.04,.2),6,'dual_ackermann'),(6,.04,math.degrees(.2),0.))
        for action,gear in [((.01,.2),8),((-.01,0.),6)]:
            with self.assertRaises(ValueError):driver_fields(action,gear,'dual_ackermann')

    def test_lateral_and_reverse_commands_disable(self):
        for x,y,w in [(0.,.01,0.),(-.01,0.,0.),(float('nan'),0.,0.)]:
            g=HardwareCommandGuard(robot(),speed_limit=.05);g.enable(True,0.)
            self.assertFalse(g.receive(x,y,w,0.));self.assertFalse(g.enabled)
            self.assertEqual(g.tick(.01,.02),(0.,0.))

    def test_coupled_speed_curvature_wheel_and_acceleration(self):
        original=robot()
        g=HardwareCommandGuard(robot(),speed_limit=.05);g.enable(True,0.)
        self.assertIsInstance(g.plant,DualHardwareLimiter)
        old=(0.,0.)
        for i in range(600):
            w=[.35,-.35,0.][(i//100)%3];g.receive(.18,0.,w,i*.02);u=g.tick(i*.02,.02)
            self.assertGreaterEqual(u[0],0.);self.assertLessEqual(u[0],.05+1e-10)
            self.assertLessEqual(abs(u[1]),g.plant.curvature*u[0]+1e-10)
            self.assertLessEqual(u[0]+g.plant.orbit*abs(u[1]),robot()['dual_ackermann']['wheel_speed_limit']+1e-10)
            for a,b,limit in zip(u,old,robot()['max_acce']):self.assertLessEqual(abs(a-b)/.02,limit+1e-10)
            old=u
        self.assertEqual(robot(),original)

    def test_requested_straight_and_spin_limits_are_reachable(self):
        # Catch a hidden wheel-speed cap that would silently reduce either
        # requested chassis rate. Separate straight/spin maneuvers, no CAN.
        v,w=robot()['max_speed']
        for target, expected in [((v,0.),(v,0.)),((0.,w),(0.,w))]:
            g=HardwareCommandGuard(robot());g.enable(True,0.)
            g.set_rotation_clearance(True)
            old=(0.,0.)
            for i in range(200):
                now=i*.02;g.receive(target[0],0.,target[1],now);u=g.tick(now,.02)
                for a,b,limit in zip(u,old,robot()['max_acce']):
                    self.assertLessEqual(abs(a-b)/.02,limit+1e-9)
                self.assertLessEqual(u[0]+g.plant.orbit*abs(u[1]),robot()['dual_ackermann']['wheel_speed_limit']+1e-9)
                old=u
            self.assertAlmostEqual(u[0],expected[0],places=8)
            self.assertAlmostEqual(u[1],expected[1],places=8)

    def test_no_fake_alignment_delay_or_measured_feedback(self):
        g=HardwareCommandGuard(robot(),speed_limit=.05);g.enable(True,0.)
        g.receive(.04,0.,.02,0.);self.assertGreater(g.tick(.01,.02)[0],0.)
        self.assertFalse(hasattr(g.plant,'steering'))

    def test_spin_requires_permission_and_switches_at_zero(self):
        g=HardwareCommandGuard(robot(),speed_limit=.05);g.enable(True,0.)
        for i in range(30):g.receive(0.,0.,.3,i*.02);self.assertEqual(g.tick(i*.02,.02),(0.,0.))
        self.assertEqual(g.reason,'await_rotation_clearance')
        g.set_rotation_clearance(True)
        for i in range(30,60):g.receive(0.,0.,.3,i*.02);u=g.tick(i*.02,.02);self.assertEqual(u[0],0.)
        self.assertGreater(u[1],.1)
        for i in range(60,130):
            g.receive(.04,0.,0.,i*.02);u=g.tick(i*.02,.02)
            self.assertFalse(u[0]>.001 and abs(u[1])>.001)
        self.assertGreater(u[0],0.)

    def test_rotation_loss_during_spin_latches_zero(self):
        g=HardwareCommandGuard(robot());g.enable(True,0.);g.set_rotation_clearance(True)
        for i in range(30):g.receive(0.,0.,.2,i*.02);g.tick(i*.02,.02)
        g.set_rotation_clearance(False)
        self.assertFalse(g.enabled);self.assertEqual(g.applied,(0.,0.));self.assertEqual(g.reason,'rotation_clearance_lost')

    def test_lease_expires_and_invalidates_after_translation_or_fault(self):
        for enabled,healthy,velocity in [(False,True,(0,0,0)),(True,False,(0,0,0)),(True,True,(.01,0,0)),(True,True,(0,.01,0))]:
            lease=RotationLease(2.);lease.grant(10.)
            self.assertFalse(lease.valid(10.1,enabled,healthy,velocity));self.assertEqual(lease.until,0.)
        lease=RotationLease(2.);lease.grant(10.)
        self.assertTrue(lease.valid(11.,True,True,(0,0,.2)))
        self.assertFalse(lease.valid(12.,True,True,(0,0,0)))


if __name__=='__main__':unittest.main()
