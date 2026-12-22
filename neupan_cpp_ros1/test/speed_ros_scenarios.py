#!/usr/bin/env python3
"""Generate ROS speed fixtures from the same pedestrian trajectories as validate_speed."""
import argparse
import math
from pathlib import Path

import yaml
from validate_speed import make_scene, PACKAGE


def generate(output):
    output.mkdir(parents=True, exist_ok=True)
    for name in ('cross80', 'opposing', 'block', 'stay'):
        for seed in (7, 19, 42):
            start, path, walls, circles, actors = make_scene(name, seed)
            scenario = yaml.safe_load((PACKAGE/'config/scenario_dynamic_crossing.yaml').read_text())
            scenario.update(initial_pose=list(start), default_goal=list(path[-1]),
                            dynamic_obstacles=dict(objects=actors, seed=seed),
                            map_file=f'{name}_{seed}_map.yaml')
            env = dict(world=dict(width=10., height=10.), obstacles=[])
            for x, y, u, v in walls:
                # Place wall inner faces on the analytical segments.
                env['obstacles'].append(dict(
                    shape=dict(type='rectangle', length=math.hypot(u-x,v-y)+.2, width=.2),
                    pose=dict(x=(x+u)/2+(.1*math.copysign(1,x) if x==u else 0.),
                              y=(y+v)/2+(.1*math.copysign(1,y) if y==v else 0.),
                              yaw=math.atan2(v-y,u-x))))
            for x,y,r in circles:
                env['obstacles'].append(dict(shape=dict(type='circle',radius=r),pose=dict(x=x,y=y,yaw=0.)))
            (output/scenario['map_file']).write_text(yaml.safe_dump(env))
            (output/f'{name}_{seed}.yaml').write_text(yaml.safe_dump(scenario))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    generate(parser.parse_args().output)
