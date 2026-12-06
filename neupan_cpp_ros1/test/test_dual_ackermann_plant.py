import math
from pathlib import Path
import sys
import unittest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from dual_ackermann_plant import DualAckermannPlant,wheel_commands
from planar_kinematics import PlanarPlant


class FourWheelSimulationTest(unittest.TestCase):
    def robot(self):
        cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/fw_mini_dual_ackermann.yaml').read_text())
        robot=cfg['robot'];robot['dual_ackermann']=cfg['dual_ackermann'];return robot

    def test_no_motion_before_large_steering_change_settles_and_spin_center_is_fixed(self):
        p=PlanarPlant(self.robot());s=[.3,-.2,0.];first=None;last=[0.]*4
        for i in range(350):
            u=p.apply((0.,.4),s[2],.02);s=p.integrate(s,u,.02)
            if abs(u[1])>.01 and first is None:first=i*.02
            for a,b in zip(p.dual.steering,last):self.assertLessEqual(abs(a-b)/.02,.8+1e-10)
            last=p.dual.steering[:]
        self.assertGreater(first,1.0);self.assertGreater(s[2],1.)
        self.assertAlmostEqual(s[0],.3);self.assertAlmostEqual(s[1],-.2)

    def test_zero_command_holds_steering_without_endpoint_flip(self):
        p=DualAckermannPlant(self.robot())
        for _ in range(250):p.apply((0.,.2),0.,.02)
        before=p.steering[:]
        for _ in range(150):p.apply((0.,0.),0.,.02)
        self.assertEqual(before,p.steering);self.assertAlmostEqual(p.control[1],0.,places=3)

    def test_each_wheel_velocity_reconstructs_center_twist(self):
        l=self.robot()['dual_ackermann']
        for v,w in [(0.,.4),(.15,.15),(.1,-.2)]:
            for i,(a,speed) in enumerate(wheel_commands((v,w),l)):
                x=(1 if i<2 else -1)*.175;y=(1 if i%2==0 else -1)*.125
                self.assertAlmostEqual(speed*math.cos(a),v-w*y)
                self.assertAlmostEqual(speed*math.sin(a),w*x)

    def test_negative_body_velocity_is_never_executed(self):
        p=DualAckermannPlant(self.robot())
        for _ in range(150):self.assertGreaterEqual(p.apply((-.15,0.),0.,.02)[0],0.)

if __name__=='__main__':unittest.main()
