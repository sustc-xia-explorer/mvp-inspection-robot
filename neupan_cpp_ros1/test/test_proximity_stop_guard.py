"""No ROS/CAN: recoverable proximity stops versus latched disable/faults."""
import unittest
import sys
from pathlib import Path
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from hardware_command_guard import HardwareCommandGuard


class ProximityGuardTests(unittest.TestCase):
    def guard(self):
        cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/fw_mini_dual_ackermann.yaml').read_text())
        robot=dict(cfg['robot'],dual_ackermann=cfg['dual_ackermann'])
        g=HardwareCommandGuard(robot,proximity_required=True)
        g.receive_proximity(False,0.)
        self.assertTrue(g.enable(True,0.))
        return g

    def drive(self,g,t):
        g.receive_proximity(False,t);g.receive(.12,0.,0.,t)
        return g.tick(t,.02)

    def test_hold_is_immediate_and_keeps_operator_enable(self):
        g=self.guard()
        for i in range(10):self.drive(g,i*.02)
        self.assertGreater(g.applied[0],0.)
        g.receive_proximity(True,.2)
        self.assertEqual(g.applied,(0.,0.));self.assertTrue(g.enabled)
        self.assertEqual(g.reason,'proximity_stop')

    def test_release_discards_cached_commands_and_requires_fresh_command(self):
        g=self.guard();self.drive(g,.02)
        g.receive_proximity(True,.04);g.receive(.12,0.,0.,.05)
        g.receive_proximity(False,.06)
        self.assertEqual(g.tick(.06,.02),(0.,0.))
        self.assertIsNone(g.receipt);self.assertTrue(g.enabled)
        self.assertGreater(self.drive(g,.08)[0],0.)

    def test_operator_disable_and_real_emergency_never_auto_enable(self):
        for reason in ('operator','emergency','feedback_fault'):
            g=self.guard();self.drive(g,.02);g.receive_proximity(True,.04)
            if reason=='operator':g.enable(False,.05)
            elif reason=='emergency':g.set_emergency(True);g.set_emergency(False)
            else:g.stop('feedback_fault')
            g.receive_proximity(False,.06);g.receive(.1,0.,0.,.07)
            self.assertEqual(g.tick(.08,.02),(0.,0.));self.assertFalse(g.enabled)

    def test_missing_proximity_heartbeat_latches_stop(self):
        g=self.guard();self.drive(g,.02)
        g.receive(.12,0.,0.,.4)
        self.assertEqual(g.tick(.4,.02),(0.,0.));self.assertFalse(g.enabled)
        self.assertEqual(g.reason,'proximity_state_unavailable')
        g.receive_proximity(False,.41);g.receive(.12,0.,0.,.42)
        self.assertEqual(g.tick(.42,.02),(0.,0.));self.assertFalse(g.enabled)

    def test_command_timeout_still_applies_during_hold(self):
        g=self.guard();self.drive(g,.02)
        g.receive_proximity(True,.04);g.receive_proximity(True,.4)
        self.assertEqual(g.tick(.4,.02),(0.,0.));self.assertFalse(g.enabled)
        self.assertEqual(g.reason,'command_timeout')

    def test_repeated_noise_release_uses_existing_acceleration_limit(self):
        g=self.guard();last=0.
        for k in range(100):
            t=k*.02
            if k%20<4:
                g.receive_proximity(True,t);g.receive(0.,0.,0.,t);g.tick(t,.02)
            else:
                out=self.drive(g,t)
                self.assertLessEqual(out[0]-last,.2*.02+1e-9)
            self.assertTrue(g.enabled);last=g.applied[0]


if __name__=='__main__':unittest.main()
