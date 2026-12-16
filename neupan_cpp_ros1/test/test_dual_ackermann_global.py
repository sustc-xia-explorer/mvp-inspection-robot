import math
from pathlib import Path
import sys
import tempfile
import unittest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from rviz_sim import World


class OrientationSearchTest(unittest.TestCase):
    def world(self,tmp):
        def wall(y):return dict(shape=dict(type='rectangle',length=6.,width=.1),pose=dict(x=0.,y=y,yaw=0.))
        mp=Path(tmp)/'map.yaml';sp=Path(tmp)/'scenario.yaml'
        mp.write_text(yaml.safe_dump(dict(world=dict(width=6.,height=3.),obstacles=[wall(-.425),wall(.425)])))
        sp.write_text(yaml.safe_dump(dict(map_file=mp.name,initial_pose=[-2.,0.,0.],default_goal=[2.,0.],resolution=.1,
            safety_margin=.14,sensor=dict(offset=[.225,0.,0.],beams=181,range_min=.05,range_max=8.,angle_min=-math.pi/2,angle_max=math.pi/2))))
        return World(sp,Path(__file__).resolve().parents[1]/'config/fw_mini_dual_ackermann.yaml')

    def test_oriented_rectangle_can_cross_straight_gap_rejected_by_circle(self):
        with tempfile.TemporaryDirectory() as tmp:
            w=self.world(tmp);self.assertFalse(w.free(w.cell([-2.,0.])))
            p=w.route([-2.,0.,0.],[2.,0.]);self.assertGreaterEqual(len(p),2)
            self.assertEqual(w.route_backend,'orientation_grid_forward_rolling')
            self.assertGreater(w.route_expanded_states,0)
            self.assertLess(max(abs(q[1]) for q in p),.06)

    def test_front_scan_does_not_synthesize_rear_returns(self):
        with tempfile.TemporaryDirectory() as tmp:
            w=self.world(tmp);_,points=w.scan([0.,0.,0.]);self.assertTrue(points)
            self.assertTrue(all(p[0]>=.225-1e-8 for p in points))

    def open_world(self,tmp,obstacles=None):
        mp=Path(tmp)/'map.yaml';sp=Path(tmp)/'scenario.yaml'
        mp.write_text(yaml.safe_dump(dict(world=dict(width=8.,height=8.),obstacles=obstacles or [])))
        sp.write_text(yaml.safe_dump(dict(map_file=mp.name,initial_pose=[0.,0.,0.],default_goal=[0.,1.5],
            resolution=.1,safety_margin=.14,
            sensor=dict(offset=[.225,0.,0.],beams=181,range_min=.05,range_max=8.,angle_min=-math.pi/2,angle_max=math.pi/2))))
        return World(sp,Path(__file__).resolve().parents[1]/'config/fw_mini_dual_ackermann_smooth.yaml')

    def test_open_side_goal_gets_a_forward_tangent_not_an_artificial_uturn(self):
        with tempfile.TemporaryDirectory() as tmp:
            w=self.open_world(tmp);p=w.route([0.,0.,0.],[0.,1.5])
            self.assertLess(abs(math.atan2(p[1][1],p[1][0])),math.radians(5.))
            self.assertEqual(p[-1],(0.,1.5))
            self.assertTrue(all(w.segment_free(a,b) for a,b in zip(p,p[1:])))

    def test_blocked_sideways_start_uses_only_a_large_reorientation(self):
        with tempfile.TemporaryDirectory() as tmp:
            obstacle=dict(shape=dict(type='rectangle',length=.24,width=2.2),pose=dict(x=0.,y=0.,yaw=0.))
            w=self.open_world(tmp,[obstacle]);s=[-.75,.1,0.];p=w.route(s,[.75,.1])
            angle=math.atan2(p[1][1]-s[1],p[1][0]-s[0])
            self.assertGreater(abs(angle),math.radians(100.))
            # This connector checks the actual oriented rectangle. An all-yaw
            # circle is intentionally more conservative than rolling motion.
            for i,q in enumerate(p):
                a,b=p[max(0,i-1)],p[min(len(p)-1,i+1)]
                yaw=math.atan2(b[1]-a[1],b[0]-a[0])
                self.assertGreaterEqual(w.clearance([*q,yaw]),w.margin-.01)

if __name__=='__main__':unittest.main()
