#!/usr/bin/env python3
"""Offline audit of indoor ROS replays. Truth data never feeds the planner."""
import argparse
import bisect
import collections
import csv
import json
import math
from pathlib import Path
import sys
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from simulation_test import ray_range, sensor_pose


def walls_from_rectangles(world):
    walls = []
    for item in world['obstacles']:
        shape, pose = item['shape'], item['pose']
        if shape['type'] != 'rectangle':
            raise ValueError('The shelf fixture must have rectangular walls')
        c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
        a, b = shape['length']/2., shape['width']/2.
        corners = [(pose['x']+c*x-s*y, pose['y']+s*x+c*y)
                   for x,y in [(a,b),(-a,b),(-a,-b),(a,-b)]]
        walls.extend((*u,*v) for u,v in zip(corners,corners[1:]+corners[:1]))
    return walls


def visible_returns(pose, sensor, walls, discs, target):
    # Count ideal line-of-sight returns. ROS projection/confirmation may
    # still lose them. Never count an occluded walker as a missed detection.
    x, y, yaw = sensor_pose(pose, sensor['offset'])
    scene = dict(walls=walls, circles=[r[:3] for r in discs])
    lower, upper = sensor['angle_min'], sensor['angle_max']
    matches = 0
    for i in range(sensor['beams']):
        a = yaw + lower + (upper-lower)*i/(sensor['beams']-1)
        d = (math.cos(a), math.sin(a))
        r = ray_range((x,y), d, scene['circles'], walls, sensor['range_max'])
        if not math.isfinite(r) or r < sensor['range_min']:
            continue
        if abs(math.hypot(x+r*d[0]-target[0],y+r*d[1]-target[1])-target[2]) < 1e-5:
            matches += 1
    return matches


def nearest(seq, value):
    n = bisect.bisect_left(seq, value)
    return min((max(0,n-1),min(n,len(seq)-1)),key=lambda i:abs(seq[i]-value))


def audit(folder):
    world = folder/'world'
    verification = json.loads((folder/'verification.json').read_text())
    run = json.loads((world/'run.json').read_text())
    config = yaml.safe_load((world/'planner.yaml').read_text())
    if verification.get('profile_sha256',run['config_sha256']) != run['config_sha256']:
        raise ValueError('Profile mismatch')
    scene = yaml.safe_load((world/'scenario.yaml').read_text())
    walls = walls_from_rectangles(yaml.safe_load((world/'map.yaml').read_text()))
    diag = json.loads((folder/'diagnostics.json').read_text())
    forecasts = dict(json.loads((folder/'replay.json').read_text())['forecasts'])
    times = sorted(forecasts)
    goal = verification['world']['goals'][0]
    with (world/'trajectory.csv').open() as stream:
        trace = list(csv.DictReader(stream))
    wall = [float(r['wall_seconds'])-goal['wall_seconds'] for r in trace]
    stamps = [int(r['ros_stamp_ns']) for r in trace]
    samples = collections.defaultdict(list)
    with (world/'dynamic_obstacles.csv').open() as stream:
        for r in csv.DictReader(stream):
            samples[float(r['time'])].append(tuple(float(r[k]) for k in ('x','y','radius','vx','vy')))
    first_motion = min((t for t,discs in samples.items()
                        if any(math.hypot(*d[3:])>.001 for d in discs)),default=math.inf)
    static_phase = [d for d in diag if d['time'] < stamps[0]*1e-9+goal['wall_seconds']+first_motion]
    false_motion = [d for d in static_phase if int(d.get('dynamic_tracks',0)) > 0]
    blocked = [r for r in diag if r.get('local_avoidance_blocked')=='true']
    visible, aligned, matched = [], [], []
    for t, discs in samples.items():
        for d in discs:
            if math.hypot(*d[3:]) < config['dynamic_avoidance']['moving_speed']:
                continue
            j = nearest(wall, t)
            pose = [float(trace[j][k]) for k in ('x','y','yaw')]
            if visible_returns(pose, scene['sensor'], walls, discs, d)<4:
                continue
            visible.append(t)
            if not times:
                continue
            stamp = times[nearest(times, stamps[j])]
            if abs(stamp-stamps[j])>40000000:
                continue
            aligned.append(t)
            for x,y,px,py in forecasts[stamp]:
                # Match a surface point and require a positive projection
                # along the observed direction of travel.
                if abs(math.hypot(x-d[0],y-d[1])-d[2])<.06 and (px-x)*d[3]+(py-y)*d[4]>0.:
                    matched.append(t)
                    break
    return dict(profile=verification['profile'], config_sha256=run['config_sha256'],
                passed=verification['passed'], arrived=verification['world']['arrived'],
                duration_s=round(wall[-1],2), gap_m=verification['world']['min_true_clearance'],
                collisions=verification['world']['collision_count'], qp_failures=verification['qp_failures'],
                scan_hz=verification['scan_hz'], planner_p95_ms=verification['planner_p95_ms'],
                deadline_misses=verification['deadline_misses'], diagnostics=len(diag),
                cmd_topics_isolated=verification['physical_control_publishers_absent'],
                before_motion_diagnostics=len(static_phase), false_motion_frames=len(false_motion),
                false_motion_and_blocked=sum(r['local_avoidance_blocked']=='true' for r in false_motion),
                blocked_frames=len(blocked), blocked_reasons=dict(collections.Counter(
                    r['local_avoidance_reason'] for r in blocked)), visible_moving_samples=len(visible),
                aligned_forecasts=len(aligned), matched_displacements=len(matched),
                first_visible_s=visible[0] if visible else None, first_match_s=matched[0] if matched else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    results = {str(folder):audit(folder) for folder in args.runs}
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False)+'\n')
