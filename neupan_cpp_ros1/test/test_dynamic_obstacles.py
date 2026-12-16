"""Motion invariants and static/global versus live/sensor separation."""
from pathlib import Path
import math
import sys
import unittest

SCRIPTS=Path(__file__).resolve().parents[1]/'scripts'
sys.path.insert(0,str(SCRIPTS))
from dynamic_obstacles import DynamicObstacles
from rviz_sim import World


class MovingObstacleTests(unittest.TestCase):
    options={'seed':7,'objects':[dict(bounds=[-1,1,-1,1],start=[0,0],radius=.2,max_speed=.17)]}

    def test_motion_is_bounded_smooth_and_reproducible_across_step_sizes(self):
        a,b=DynamicObstacles(self.options),DynamicObstacles(self.options)
        previous=a.discs[0].position
        for k in range(1,10001):
            t=k*.01;a.update(t)
            d=a.discs[0]
            self.assertTrue(d.contains(d.position))
            self.assertLessEqual(math.hypot(*d.velocity),.17+1e-10)
            self.assertLessEqual(math.dist(previous,d.position),.17*.01+1e-8)
            previous=d.position
            if k%100==0:
                b.update(t)
                self.assertAlmostEqual(math.dist(d.position,b.discs[0].position),0.,places=10)

    def test_time_cannot_rewind(self):
        d=DynamicObstacles(self.options);d.update(2.)
        with self.assertRaises(ValueError):d.update(1.)

    def test_scripted_crossing_dwell_reversal_and_speed_cap(self):
        spec=dict(bounds=[-.1,.1,-1.,1.],radius=.18,max_speed=.75,
                  keyframes=[[0,0,-1],[5,0,1],[7,0,1],[12,0,-1]])
        d=DynamicObstacles({'objects':[spec]})
        mover=d.discs[0]
        for t,y,v in [(0,-1,0),(2.5,0,.75),(6,1,0),(9.5,0,-.75),(21,-1,0)]:
            d.update(t)
            self.assertAlmostEqual(mover.position[1],y)
            self.assertAlmostEqual(mover.velocity[1],v)
        for bad in ([[0,0,0],[1,0,1]],[[0,0,0],[0,0,0]],[[0,0,0],[6,0,2]]):
            with self.assertRaises(ValueError):
                DynamicObstacles({'objects':[dict(spec,keyframes=bad)]})

    def test_different_seeds_change_motion(self):
        a=DynamicObstacles(self.options);b=DynamicObstacles({**self.options,'seed':19})
        a.update(10.);b.update(10.)
        self.assertGreater(math.dist(a.discs[0].position,b.discs[0].position),.01)

    def test_moving_obstacles_only_change_scans_and_true_clearance(self):
        root=SCRIPTS.parent
        world=World(root/'config/scenario_dynamic_corridor.yaml',root/'config/fw_mini_dual_ackermann.yaml')
        grid=world.occupied[:];scene={k:v[:] for k,v in world.scene.items()}
        path=world.route(world.config['initial_pose'],world.config['default_goal'])
        ranges,_=world.scan(world.config['initial_pose']);world.set_dynamic_time(12.)
        changed,_=world.scan(world.config['initial_pose'])
        self.assertNotEqual(ranges,changed)
        self.assertEqual(grid,world.occupied);self.assertEqual(scene,world.scene)
        self.assertEqual(path,world.route(world.config['initial_pose'],world.config['default_goal']))
        disc=world.dynamic.discs[0]
        self.assertLessEqual(world.clearance([*disc.position,0.]),0.)


if __name__=='__main__':unittest.main()
