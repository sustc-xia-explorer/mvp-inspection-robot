"""Longer, open-loop actor schedules for the FW-mini point navigation demo.

The reference is a straight start/goal pair in all cases. No intermediate
waypoints or simulator actor labels reach the controller.
"""
import math
import random

SCENES = ('weave', 'promenade', 'atrium')


def scene(name, seed):
    if name not in SCENES:
        raise ValueError(name)
    rng = random.Random(seed)
    start = (-6., rng.uniform(-.04, .04), 0.)
    walls = [(-7., -3.4, 7., -3.4), (7., -3.4, 7., 3.4),
             (7., 3.4, -7., 3.4), (-7., 3.4, -7., -3.4)]
    fixed, actors = [], []

    def walker(x, y, u, v, start_time, duration, radius=.18):
        begin = start_time + rng.uniform(-.22, .22)
        actors.append(dict(name='pedestrian_%d' % len(actors),
                           radius=radius, bounds=[-6.7, 6.7, -3.1, 3.1],
                           max_speed=1.875*math.hypot(x-u, y-v)/duration,
                           keyframes=[(0., x, y), (begin, x, y),
                                      (begin+duration, u, v)]))

    if name == 'weave':
        fixed = [(-3.5, .31, .20), (-.1, -.30, .21), (3.3, .29, .18),
                 (-3.5, -1.75, .23), (-.1, 1.8, .23), (3.3, -1.7, .21),
                 (-5.1, 1.9, .22), (-1.6, -1.9, .24), (1.5, 2., .20), (5., 1.6, .19)]
    elif name == 'promenade':
        fixed = [(-4.1, .42, .21), (-4.1, -1.6, .20), (-1.15, 1.7, .21),
                 (.6, -.47, .22), (.6, 1.5, .20), (2.2, -1.9, .21),
                 (4.55, .50, .19), (4.55, -1.62, .24)]
        walker(-2.48, -1.7, -2.48, 1.75, .55, 8.8)
        walker(3.22, 1.9, 3.22, -1.9, 7.7, 10.3)
        walker(2.3, .93, -1.35, .93, 2., 13.)
        walker(-.6, -2.56, 4.7, -2.56, .4, 14.)
    else:
        fixed = [(-4.75, -1.4, .2), (-4.75, 1.2, .21), (-3.3, 2.1, .23),
                 (-3.1, -.42, .2), (-3., 1.35, .18), (-1.9, -1.85, .23),
                 (.33, .36, .2), (.4, -1.67, .19), (2.6, 2.46, .21),
                 (2.5, -.36, .2), (2.6, 1.57, .25), (5.1, -.82, .2), (5.1, .99, .25)]
        walker(-1.12, 1.91, -1.12, -1.80, 2.0, 9.4)
        walker(4.1, -2., 4.1, 1.9, 9.1, 9.8)
        walker(-5.8, 2.8, -.3, 2.8, .3, 14.2)
        walker(3.5, -2.68, -3., -2.68, 1., 18.)
        walker(1.52, -.96, 1.52, 1.78, 1.6, 10.2)
    fixed = [(x+rng.uniform(-.06, .06), y+rng.uniform(-.035, .035), r) for x,y,r in fixed]
    return start, [start[:2], (6., 0.)], walls, fixed, actors
