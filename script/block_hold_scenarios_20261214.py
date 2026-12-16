#!/usr/bin/env python3
"""Generate the phase-1 block-hold scenario (3 seeds) for V5S baseline.

Scene: corridor with 3.0 m clear width and 4 side chairs; a scripted pedestrian
starts beside the path, walks promptly into the road centre (not initially on
the path, not far away), stops on the original path when the nominal vehicle
front is about 1.0-1.5 m away, and remains stationary until the end.  Bypass
space is clear on both sides.  No control/config/C++ is modified here.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path

import yaml

ROOM_W, ROOM_H = 7.0, 5.0
AISLE_HALF_CLEAR = 1.50
WALL_T = 0.08
OUTER_T = 0.12
START_X, GOAL_X = -2.8, 2.8
ROBOT = dict(length=0.495, width=0.36)
SENSOR = dict(offset=[0.334172864, 0.009609330, 0.0],
              angle_min=-math.pi / 2, angle_max=math.pi / 2, beams=361,
              rate=10.0, range_min=0.02, range_max=8.0)
GLOBAL = dict(footprint='circle', safety_margin=0.14, clearance_weight=6.0,
              preferred_clearance=0.28, corner_cut=0.6, path_spacing=0.03)
SEEDS = (7, 19, 42)
# Reasonable per-seed perturbations; pedestrian always starts at t_start < 1 s
# (well below the 3 s cap), walks in, stops by t0 and never moves again.
SEED_PARAMS = {
    7: dict(x_stop=-0.10, side=1, y_side=0.55, speed=0.18, t_start=0.50,
            dx_sign=1),
    19: dict(x_stop=0.10, side=-1, y_side=0.58, speed=0.16, t_start=0.60,
             dx_sign=-1),
    42: dict(x_stop=0.00, side=1, y_side=0.52, speed=0.17, t_start=0.40,
             dx_sign=1),
}
TARGET_CENTER_GAP = 1.65  # vehicle centre -> blocker centre at t0


def rect(x, y, length, width, yaw=0.0):
    return dict(shape=dict(type='rectangle', length=float(length),
                           width=float(width)),
                pose=dict(x=float(x), y=float(y), yaw=float(yaw)))


def corridor_map():
    obstacles = [
        rect(0, ROOM_H / 2 - OUTER_T / 2, ROOM_W, OUTER_T),
        rect(0, -ROOM_H / 2 + OUTER_T / 2, ROOM_W, OUTER_T),
        rect(-ROOM_W / 2 + OUTER_T / 2, 0, ROOM_H, OUTER_T, math.pi / 2),
        rect(ROOM_W / 2 - OUTER_T / 2, 0, ROOM_H, OUTER_T, math.pi / 2),
    ]
    wall_center = AISLE_HALF_CLEAR + WALL_T / 2.0
    for y in (-wall_center, wall_center):
        obstacles.append(rect(0, y, ROOM_W, WALL_T))
    return dict(world=dict(width=ROOM_W, height=ROOM_H), obstacles=obstacles)


def stationary(name, x, y, radius):
    return dict(name=name, radius=float(radius),
                bounds=[x - .01, x + .01, y - .01, y + .01],
                max_speed=0.12, height=0.6,
                keyframes=[[0.0, float(x), float(y)],
                           [220.0, float(x), float(y)]])


def mover(name, radius, keyframes, speed, height=0.6):
    xs = [k[1] for k in keyframes]
    ys = [k[2] for k in keyframes]
    return dict(name=name, radius=float(radius), height=float(height),
                bounds=[min(xs) - .02, max(xs) + .02,
                        min(ys) - .02, max(ys) + .02],
                max_speed=float(speed),
                keyframes=[[float(t), float(x), float(y)]
                           for t, x, y in keyframes])


def move_time(a, b, speed):
    return 1.875 * math.dist(a, b) / speed


def check_segments(points, speed):
    for a, b in zip(points, points[1:]):
        if b[0] <= a[0]:
            raise ValueError('keyframe times must advance')
        distance = math.dist(a[1:], b[1:])
        if distance <= 1e-9:
            continue
        need = move_time(a[1:], b[1:], speed)
        if abs((b[0] - a[0]) - need) > 1e-6:
            raise ValueError('segment time mismatch %.6f vs %.6f' %
                             (b[0] - a[0], need))


def quintic(keyframes, t):
    times = [k[0] for k in keyframes]
    if t <= times[0]:
        return keyframes[0][1], keyframes[0][2]
    if t >= times[-1]:
        return keyframes[-1][1], keyframes[-1][2]
    import bisect
    i = max(0, min(len(times) - 2, bisect.bisect_right(times, t) - 1))
    a, b = keyframes[i], keyframes[i + 1]
    u = (t - a[0]) / (b[0] - a[0])
    f = u * u * u * (10 + u * (-15 + 6 * u))
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


def point_rect_distance(px, py, item):
    pose, shape = item['pose'], item['shape']
    c = math.cos(-pose.get('yaw', 0.0))
    s = math.sin(-pose.get('yaw', 0.0))
    dx, dy = px - pose['x'], py - pose['y']
    lx, ly = c * dx - s * dy, s * dx + c * dy
    qx = abs(lx) - shape['length'] / 2.0
    qy = abs(ly) - shape['width'] / 2.0
    return math.hypot(max(qx, 0), max(qy, 0)) + min(max(qx, qy), 0)


def wall_clearance(x, y, radius, map_data):
    return min(point_rect_distance(x, y, item) - radius
               for item in map_data['obstacles'])


def nominal_vehicle_x(t, speed=0.15, accel=0.2):
    t_acc = speed / accel
    if t <= t_acc:
        return START_X + 0.5 * accel * t * t
    return START_X + 0.5 * accel * t_acc * t_acc + speed * (t - t_acc)


def time_to_nominal_x(target_x):
    # inverse of nominal_vehicle_x for target beyond acceleration distance
    t_acc = 0.15 / 0.2
    x_acc = START_X + 0.5 * 0.2 * t_acc * t_acc
    if target_x <= x_acc:
        return math.sqrt(max(0.0, 2.0 * (target_x - START_X) / 0.2))
    return t_acc + (target_x - x_acc) / 0.15


def chairs_for_seed(seed, x_stop):
    # Side chairs kept well away from the blocker zone so bypass is clear on
    # both sides; small seed perturbations.
    rng_shift = {7: 0.0, 19: 0.12, 42: -0.10}[seed]
    return [
        dict(x=-2.35 + rng_shift, y=1.05, radius=0.18),
        dict(x=-2.15 - rng_shift, y=-1.02, radius=0.20),
        dict(x=1.55 - rng_shift, y=1.02, radius=0.19),
        dict(x=1.82 + rng_shift, y=-1.05, radius=0.17),
    ]


def validate_scene(name, scene, map_data, meta, objects):
    errors = []
    chairs = [o for o in objects if o['name'].startswith('chair')]
    blocker = [o for o in objects if o['name'] == 'blocker'][0]
    static = chairs
    # Initial and goal vehicle poses must be clear of map walls and chairs.
    for label, pose in (('initial', scene['initial_pose']),
                        ('goal', [scene['default_goal'][0],
                                  scene['default_goal'][1], 0.0])):
        px, py = pose[0], pose[1]
        gap_wall = min(point_rect_distance(px, py, item) for item in
                       map_data['obstacles'])
        # conservative vehicle bounding radius at axis-aligned pose
        need = 0.5 * math.hypot(ROBOT['length'], ROBOT['width'])
        if gap_wall - need < 0.01:
            errors.append('%s pose wall margin too small: %.3f' %
                          (label, gap_wall - need))
        for obj in static:
            cx, cy = obj['keyframes'][0][1:]
            gap = math.hypot(px - cx, py - cy) - obj['radius'] - need
            if gap < 0.02:
                errors.append('%s pose near %s: %.3f' % (label, obj['name'], gap))
    for obj in static:
        x, y = obj['keyframes'][0][1:]
        gap = wall_clearance(x, y, obj['radius'], map_data)
        if gap < 0.06:
            errors.append('%s wall clearance %.3f < 0.06' % (obj['name'], gap))
        for other in static:
            if other is obj:
                continue
            d = math.hypot(x - other['keyframes'][0][1],
                           y - other['keyframes'][0][2])
            if d < obj['radius'] + other['radius'] + 0.10:
                errors.append('%s overlaps/near %s' % (obj['name'], other['name']))
    # Blocker start truly off path, inside corridor and not overlapping static.
    start = blocker['keyframes'][0]
    stop = meta['blocker_stop_position']
    if abs(start[2]) < 0.45:
        errors.append('blocker starts too close to path centre: y=%.3f' % start[2])
    if math.hypot(start[1] - stop[0], start[2] - stop[1]) > 1.2:
        errors.append('blocker starts too far from stop point')
    if wall_clearance(start[1], start[2], blocker['radius'], map_data) < 0.08:
        errors.append('blocker start too close to wall')
    for obj in static:
        cx, cy = obj['keyframes'][0][1:]
        d = math.hypot(start[1] - cx, start[2] - cy)
        if d < blocker['radius'] + obj['radius'] + 0.12:
            errors.append('blocker start near %s' % obj['name'])
    # Sample blocker trajectory: wall/static clearance and final static hold.
    max_t = max(k[0] for k in blocker['keyframes'])
    min_wall = min_static = float('inf')
    t = 0.0
    final_positions = set()
    while t <= max_t:
        px, py = quintic(blocker['keyframes'], t)
        wc = wall_clearance(px, py, blocker['radius'], map_data)
        min_wall = min(min_wall, wc)
        if wc < 0.06:
            errors.append('blocker wall clearance %.3f at t=%.2f' % (wc, t))
            break
        for obj in static:
            cx, cy = obj['keyframes'][0][1:]
            d = math.hypot(px - cx, py - cy)
            gap = d - blocker['radius'] - obj['radius']
            min_static = min(min_static, gap)
            if gap < 0.06:
                errors.append('blocker hits %s at t=%.2f gap=%.3f' %
                              (obj['name'], t, gap))
                break
        if t >= meta['blocker_t0'] - 1e-6:
            final_positions.add((round(px, 4), round(py, 4)))
        t += 0.05
    if len(final_positions) != 1:
        errors.append('blocker not stationary after t0: %d positions' %
                      len(final_positions))
    if abs(meta['blocker_t0'] - (max_t - 1e-6)) < 0:
        errors.append('blocker holds only at end?')
    # Stop point exactly on original path (y=0) and in front of goal.
    if abs(stop[1]) > 1e-9:
        errors.append('blocker stop not on path y=0')
    # Bypass lanes both sides at stop x, 1.2 m long along x; check static
    # obstacle and wall clearances with vehicle half width 0.18 + 0.10.
    bypass = {}
    for label, lane_y in (('left_plus_y', 0.65), ('right_minus_y', -0.65)):
        lane_clear_static = float('inf')
        lane_clear_wall = float('inf')
        for k in range(25):
            px = stop[0] - 0.60 + 1.20 * k / 24.0
            lane_clear_wall = min(
                lane_clear_wall,
                wall_clearance(px, lane_y, ROBOT['width'] / 2.0, map_data))
            for obj in static:
                cx, cy = obj['keyframes'][0][1:]
                lane_clear_static = min(
                    lane_clear_static,
                    math.hypot(px - cx, lane_y - cy) - obj['radius'] -
                    ROBOT['width'] / 2.0)
        blocker_clear = (abs(lane_y) - blocker['radius'] -
                         ROBOT['width'] / 2.0)
        bypass[label] = dict(lane_y=lane_y,
                             wall_clearance_m=lane_clear_wall,
                             static_clearance_m=lane_clear_static,
                             blocker_clearance_m=blocker_clear)
        if (lane_clear_wall < 0.10 or lane_clear_static < 0.10 or
                blocker_clear < 0.10):
            errors.append('bypass %s insufficient: %s' %
                          (label, bypass[label]))
    # Global straight path must be clear of static chairs.
    for obj in static:
        cx, cy = obj['keyframes'][0][1:]
        if abs(cy) - obj['radius'] < ROBOT['width'] / 2.0 + 0.10:
            errors.append('static %s intrudes straight path' % obj['name'])
    return dict(name=name, passed=not errors, errors=errors,
                min_wall_clearance_m=min_wall,
                min_static_clearance_m=min_static,
                blocker_start=[start[1], start[2]],
                blocker_stop=stop, blocker_t0=meta['blocker_t0'],
                bypass=bypass,
                blocker_start_distance_to_stop_m=math.hypot(
                    start[1] - stop[0], start[2] - stop[1]))


def build_seed(seed, config_path):
    p = SEED_PARAMS[seed]
    x_stop = p['x_stop']
    target_x = x_stop - TARGET_CENTER_GAP
    t0 = time_to_nominal_x(target_x)
    t_start = p['t_start']
    speed = p['speed']
    y_side = p['y_side'] * p['side']
    distance = speed * (t0 - t_start) / 1.875
    if distance <= abs(y_side) + 1e-6:
        raise ValueError('seed %s walking distance %.3f <= side offset %.3f' %
                         (seed, distance, abs(y_side)))
    dx = math.sqrt(distance * distance - y_side * y_side)
    x_start = x_stop + p['dx_sign'] * dx
    frames = [
        [0.0, x_start, y_side],
        [t_start, x_start, y_side],
        [t0, x_stop, 0.0],
        [140.0, x_stop, 0.0],
    ]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    blocker = mover('blocker', 0.18, frames, speed)
    chairs = chairs_for_seed(seed, x_stop)
    objects = [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
               for i, c in enumerate(chairs)] + [blocker]
    name = 'BLOCK_hold_s%02d' % seed
    meta = dict(
        group='BLOCK', kind='block_hold', seed=int(seed),
        speed_label_mps=float(speed), phase='p15',
        nominal_speed_mps=0.15, room_m=[ROOM_W, ROOM_H],
        aisle_clear_m=2 * AISLE_HALF_CLEAR,
        robot_source=str(config_path),
        robot=copy.deepcopy(ROBOT),
        blocker_radius=0.18,
        blocker_stop_position=[x_stop, 0.0],
        blocker_start_position=[x_start, y_side],
        blocker_start_time_s=t_start,
        blocker_t0=round(t0, 6),
        blocker_walk_speed_mps=speed,
        blocker_walk_distance_m=distance,
        blocker_side='plus_y' if p['side'] > 0 else 'minus_y',
        target_vehicle_center_gap_m=TARGET_CENTER_GAP,
        target_vehicle_center_x_at_t0=target_x,
        furniture=[dict(name='chair_%d' % i, x=c['x'], y=c['y'],
                        radius=c['radius']) for i, c in enumerate(chairs)],
        dynamic_interaction=True,
        scenario_note=('scripted pedestrian starts off path, walks to road '
                       'center, stops permanently at t0; truth only used by '
                       'simulator/sensor, planner sees scans'))
    validation = dict(require_motion=True, expect_arrival=True,
                      seconds=135.0)
    scene = dict(
        map_file='map_%s.yaml' % name,
        initial_pose=[START_X, 0.0, 0.0],
        default_goal=[GOAL_X, 0.0],
        resolution=0.05, safety_margin=0.14, update_rate=50.0,
        command_timeout=0.5,
        sensor=copy.deepcopy(SENSOR),
        dual_ackermann_global_planner=copy.deepcopy(GLOBAL),
        dynamic_obstacles=dict(seed=int(seed), objects=objects),
        validation=validation,
        replay_name='BLOCK 动态人走到路中永久堵路 · seed %d' % seed,
        test_metadata=meta)
    map_data = corridor_map()
    check = validate_scene(name, scene, map_data, meta, objects)
    if not check['passed']:
        raise ValueError('geometry check failed for %s: %s' %
                         (name, '; '.join(check['errors'])))
    return name, scene, map_data, check, meta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    args = parser.parse_args()
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    manifest = []
    geometry = []
    for seed in SEEDS:
        name, scene, map_data, check, meta = build_seed(seed, args.config)
        map_path = root / scene['map_file']
        map_path.write_text(yaml.safe_dump(map_data, sort_keys=False))
        scenario_path = root / ('scenario_%s.yaml' % name)
        scenario_path.write_text(yaml.safe_dump(scene, sort_keys=False,
                                                allow_unicode=True))
        entry = copy.deepcopy(meta)
        entry.update(
            name=name, scenario=str(scenario_path), map=str(map_path),
            map_sha256=hashlib.sha256(map_path.read_bytes()).hexdigest(),
            scenario_sha256=hashlib.sha256(scenario_path.read_bytes()).hexdigest(),
            geometry_check=check)
        manifest.append(entry)
        geometry.append(check)
    (root / 'manifest.json').write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    (root / 'geometry_report.json').write_text(
        json.dumps(dict(phase='block_hold', cases=geometry), indent=2,
                   ensure_ascii=False) + '\n')
    print('WROTE', len(manifest), 'block-hold scenarios to', root)
    for item in manifest:
        print(item['name'], 't0=%.3f' % item['blocker_t0'],
              'start=', item['blocker_start_position'],
              'stop=', item['blocker_stop_position'],
              'walk=%.3f' % item['blocker_walk_distance_m'],
              'bypass=', item['geometry_check']['bypass'])


if __name__ == '__main__':
    main()
