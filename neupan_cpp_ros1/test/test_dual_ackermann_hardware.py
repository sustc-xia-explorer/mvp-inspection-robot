#!/usr/bin/env python3
"""Gear-6 command constraints and permission lifetimes; never uses ROS/CAN."""
import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hardware_command_guard import HardwareCommandGuard, driver_fields
from fw_mini_hardware_bridge import FusionInterlock
from dual_ackermann_hardware import DualHardwareLimiter, RotationLease


def robot():
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/fw_mini_dual_ackermann.yaml').read_text())
    body=dict(cfg['robot']);body['dual_ackermann']=cfg['dual_ackermann'];return body


class DualHardwareTests(unittest.TestCase):
    def test_only_a22_interference_can_wait_until_the_last_good_deadline(self):
        raw, fused = "FW-mini ultrasonic", "FW-mini fusion"
        def send(name, t, level=0, reason="invalid echo", **fields):
            header = SimpleNamespace(frame_id="base_link", stamp=SimpleNamespace(to_sec=lambda: t))
            status = SimpleNamespace(name=name, level=level, message=reason,
                                     values=[SimpleNamespace(key=k, value=v) for k,v in fields.items()])
            gate.receive(name, SimpleNamespace(header=header, status=[status]), t, t)

        for side, other in (('front', 'rear'), ('rear', 'front')):
            gate = FusionInterlock("base_link", .7)
            fields = {side+'_state':'invalid', side+'_raw':'65534',
                      other+'_state':'outside_window', other+'_raw':'998'}
            send(raw, .9, 1, **fields)
            send(fused, .91)
            self.assertEqual(gate.check(.92), 'ultrasonic_not_ready')
            send(raw, 1.)
            send(fused, 1.1)
            send(raw, 1.2, 1, **fields)
            self.assertEqual(gate.check(1.25), '')
            send(raw, 1.4, 1, **fields)
            send(fused, 1.5)
            send(raw, 1.6, 1, **fields)
            self.assertEqual(gate.check(1.69), '')
            self.assertEqual(gate.check(1.71), 'ultrasonic_not_ready')
            send(raw, 1.8)
            self.assertEqual(gate.check(1.81), 'fusion_not_ready')
            send(fused, 1.9)
            self.assertEqual(gate.check(1.91), '')
            fields.update({other+'_state':'invalid', other+'_raw':'65535'})
            send(raw, 2., 1, **fields)
            self.assertEqual(gate.check(2.), 'ultrasonic_not_ready')

    def test_fusion_interlock_blocks_stale_or_interfered_commands(self):
        gate = FusionInterlock("base_link", .7)
        raw, fused = "FW-mini ultrasonic", "FW-mini fusion"
        def send(name, stamp, now, level=0):
            header = SimpleNamespace(frame_id="base_link", stamp=SimpleNamespace(to_sec=lambda: stamp))
            msg = SimpleNamespace(header=header, status=[SimpleNamespace(level=level, name=name)])
            gate.receive(name, msg, now, now)
        self.assertTrue(gate.check(1.))
        send(raw, 1., 1.)
        send(fused, 1.1, 1.2)
        self.assertFalse(gate.check(1.2))
        send(raw, 1.25, 1.25, 1)
        send(fused, 1.24, 1.3)
        self.assertTrue(gate.check(1.3))
        send(raw, 1.4, 1.4)
        send(fused, 1.34, 1.45)
        self.assertTrue(gate.check(1.45))
        send(fused, 1.5, 1.55)
        self.assertFalse(gate.check(1.55))
        self.assertTrue(gate.check(1.81))
        send(fused, 1.5, 1.9)
        self.assertTrue(gate.check(1.9))
        send(fused, 2.11, 2.12)
        self.assertTrue(gate.check(2.12))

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

    def test_straight_limit_is_reachable_and_spin_is_blocked(self):
        # Catch a hidden wheel-speed cap that would silently reduce either
        # requested chassis rate. Separate straight/spin maneuvers, no CAN.
        v,w=robot()['max_speed']
        for target, expected in [((v,0.),(v,0.)),((0.,w),(0.,0.))]:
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

    def test_spin_rejected_with_or_without_permission(self):
        g=HardwareCommandGuard(robot(),speed_limit=.05);g.enable(True,0.)
        for i in range(30):g.receive(0.,0.,.3,i*.02);self.assertEqual(g.tick(i*.02,.02),(0.,0.))
        self.assertEqual(g.reason,'stationary_turn_disabled')
        g.set_rotation_clearance(True)
        for i in range(30,60):g.receive(0.,0.,.3,i*.02);u=g.tick(i*.02,.02);self.assertEqual(u[0],0.)
        self.assertEqual(u[1],0.)
        for i in range(60,130):
            g.receive(.04,0.,0.,i*.02);u=g.tick(i*.02,.02)
            self.assertFalse(u[0]>.001 and abs(u[1])>.001)
        self.assertGreater(u[0],0.)

    def test_legacy_rotation_toggle_never_enables_spin(self):
        g=HardwareCommandGuard(robot());g.enable(True,0.);g.set_rotation_clearance(True)
        for i in range(30):g.receive(0.,0.,.2,i*.02);g.tick(i*.02,.02)
        g.set_rotation_clearance(False)
        self.assertEqual(g.applied,(0.,0.))
        self.assertEqual(driver_fields((0., .2),6,'dual_ackermann'),(6,0.,0.,0.))

    def test_lease_expires_and_invalidates_after_translation_or_fault(self):
        for enabled,healthy,velocity in [(False,True,(0,0,0)),(True,False,(0,0,0)),(True,True,(.01,0,0)),(True,True,(0,.01,0))]:
            lease=RotationLease(2.);lease.grant(10.)
            self.assertFalse(lease.valid(10.1,enabled,healthy,velocity));self.assertEqual(lease.until,0.)
        lease=RotationLease(2.);lease.grant(10.)
        self.assertTrue(lease.valid(11.,True,True,(0,0,.2)))
        self.assertFalse(lease.valid(12.,True,True,(0,0,0)))


if __name__=='__main__':unittest.main()
