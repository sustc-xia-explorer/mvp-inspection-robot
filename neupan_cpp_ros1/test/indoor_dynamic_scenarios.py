#!/usr/bin/env python3
"""Generate the 2026-12-14 indoor static/dynamic ROS acceptance fixtures.

Layout: 7 x 5 m room, two full-length partitions leave a 2.54 m clear main
aisle (requested 2-3 m).  Furniture is scan-only stationary moving-disc data,
so the real ROS ray caster sees it but the global map only contains the
rectangle walls, matching the existing indoor_mixed convention.

The four acceptance widths are exact surface-to-surface gaps between two
r=0.25 m cylinders:  net = 2 * (centre_y - radius).  The side gap outside the
pair is always below the robot width plus the 0.10 m hard-stop envelope, so the
measured gap is the only route.

Every moving object is scripted with absolute keyframes.  Each moving segment
uses the quintic duration 1.875*distance/speed, which makes the actual peak
speed equal the labelled speed.  Two timing phases are generated for every
case: p12 uses the V3 0.12 m/s nominal reference and p15 uses the 0.15 m/s
product reference.  Geometry and seeds are identical between phases; only the
encounter schedule differs.  Crossing/reversal/occlusion encounters are placed
0.60/0.72/0.85 m ahead of the robot centre at the planned meeting so they are
inside the forward scan (sensor origin is 0.334 m ahead of the body centre).

No truth future is provided to the planner; it only receives ROS scans.
"""
import argparse
import copy
import hashlib
import json
import math
from bisect import bisect_right
from pathlib import Path
import random

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config'
V3 = CONFIG / 'profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v3.yaml'

ROOM_W, ROOM_H = 7.0, 5.0
AISLE_HALF_CLEAR = 1.27
WALL_T = 0.08
WALL_CENTER = AISLE_HALF_CLEAR + WALL_T / 2
START_X, GOAL_X = -2.8, 2.8
SEEDS = (7, 19, 42)
SPEEDS = (0.2, 0.4, 0.6, 0.8)
GAPS = (0.8, 1.0, 1.2, 1.5)
LEADS = (0.60, 0.72, 0.85)

CTX = dict(config=V3, robot=dict(length=0.495, width=0.36),
           nominal_speed=0.12, phase='p12')


def seed_index(seed):
    return SEEDS.index(int(seed))


def robot_arrival(x):
    return (x - START_X) / CTX['nominal_speed']


SENSOR = dict(offset=[0.334172864, 0.009609330, 0.0],
              angle_min=-math.pi / 2, angle_max=math.pi / 2, beams=361,
              rate=10.0, range_min=0.02, range_max=8.0)
GLOBAL = dict(footprint='circle', safety_margin=0.14, clearance_weight=6.0,
              preferred_clearance=0.28, corner_cut=0.6, path_spacing=0.03)


def rect(x, y, length, width, yaw=0.0):
    return dict(shape=dict(type='rectangle', length=float(length), width=float(width)),
                pose=dict(x=float(x), y=float(y), yaw=float(yaw)))


def outer_walls():
    t = 0.12
    return [rect(0, ROOM_H / 2 - t / 2, ROOM_W, t),
            rect(0, -ROOM_H / 2 + t / 2, ROOM_W, t),
            rect(-ROOM_W / 2 + t / 2, 0, ROOM_H, t, math.pi / 2),
            rect(ROOM_W / 2 - t / 2, 0, ROOM_H, t, math.pi / 2)]


def corridor_map(gate=False, occluder=False):
    obstacles = outer_walls()
    for y in (-WALL_CENTER, WALL_CENTER):
        obstacles.append(rect(0, y, ROOM_W, WALL_T))
    if gate:
        # Thin in x, long in y.  Two stubs leave an exactly 1.0 m doorway.
        for sign in (-1, 1):
            obstacles.append(rect(0, sign * (0.5 + 0.405), 0.10, 0.81))
    if occluder:
        # Attached to the upper partition; bottom face at y=0.35.
        obstacles.append(rect(-0.20, 0.80, 0.10, 0.90))
    return dict(world=dict(width=ROOM_W, height=ROOM_H), obstacles=obstacles)


def square_map():
    return dict(world=dict(width=8.0, height=8.0), obstacles=[
        rect(0, 3.92, 8.0, 0.16), rect(0, -3.92, 8.0, 0.16),
        rect(3.92, 0, 8.0, 0.16, math.pi / 2), rect(-3.92, 0, 8.0, 0.16, math.pi / 2),
        rect(0, 2.4, 0.6, 0.6), rect(0, -2.4, 0.6, 0.6),
        rect(2.4, 1.8, 0.5, 0.5), rect(-2.4, -1.8, 0.5, 0.5)])


def stationary(name, x, y, radius):
    return dict(name=name, radius=float(radius),
                bounds=[x - .01, x + .01, y - .01, y + .01],
                max_speed=0.12, height=0.6,
                keyframes=[[0.0, float(x), float(y)], [220.0, float(x), float(y)]])


def mover(name, radius, keyframes, speed, height=0.6):
    xs = [k[1] for k in keyframes]
    ys = [k[2] for k in keyframes]
    return dict(name=name, radius=float(radius), height=float(height),
                bounds=[min(xs) - .02, max(xs) + .02, min(ys) - .02, max(ys) + .02],
                max_speed=float(speed),
                keyframes=[[float(t), float(x), float(y)] for t, x, y in keyframes])


def move_time(a, b, speed):
    return 1.875 * math.dist(a, b) / speed


def check_segments(points, speed):
    for a, b in zip(points, points[1:]):
        if b[0] <= a[0]:
            raise ValueError('keyframe times must advance')
        distance = math.dist(a[1:], b[1:])
        if distance <= 1e-9:
            continue  # an explicit hold
        need = move_time(a[1:], b[1:], speed)
        if abs((b[0] - a[0]) - need) > 1e-6:
            raise ValueError('segment time mismatch: %.6f vs %.6f' %
                             (b[0] - a[0], need))


def robot_geometry(config_path):
    planner = yaml.safe_load(Path(config_path).read_text())
    robot = planner['robot']
    return dict(length=float(robot['length']), width=float(robot['width']),
                profile=planner.get('profile'))


def traffic_samples(obj, step=0.05):
    """Sample a scripted disc trajectory for chair placement and collision checks."""
    end = max(k[0] for k in obj['keyframes'])
    out, t = [], 0.0
    while t <= end:
        x, y = quintic(obj['keyframes'], t)
        out.append((x, y, obj['radius']))
        t += step
    return out


def chair_clutter(seed, count, exclude_x=(), gap_pair=None, avoid=()):
    rng = random.Random(int(seed) * 1009 + 17)
    chairs, tried = [], 0
    radius_choices = (0.15, 0.17, 0.19, 0.22)
    while len(chairs) < count and tried < 900:
        tried += 1
        radius = rng.choice(radius_choices)
        x = rng.uniform(-2.0, 2.0)
        y = rng.choice((-1, 1)) * rng.uniform(0.62 + radius, 1.20 - radius)
        if abs(y) + radius > AISLE_HALF_CLEAR - 0.02:
            continue
        if any(abs(x - e) < 0.50 for e in exclude_x):
            continue
        if gap_pair and math.hypot(x - gap_pair[0], y - gap_pair[1]) < radius + 0.25 + 0.12:
            continue
        if any(math.hypot(x - c['x'], y - c['y']) < radius + c['radius'] + 0.15
               for c in chairs):
            continue
        if any(math.hypot(x - ax, y - ay) < radius + ar + 0.15
               for ax, ay, ar in avoid):
            continue
        chairs.append(dict(x=x, y=y, radius=radius))
    if len(chairs) < count:
        raise RuntimeError('could not place %d chairs for seed %s' % (count, seed))
    return chairs


def gap_objects(gap, station_x):
    radius = 0.25
    yc = gap / 2 + radius
    pair = [stationary('gap_low', station_x, -yc, radius),
            stationary('gap_high', station_x, yc, radius)]
    return pair, dict(radius=radius, yc=yc,
                      side_gap=AISLE_HALF_CLEAR - (yc + radius))


def base_scenario(name, map_file, seed, objects, metadata, require_motion,
                  replay_name, expect_arrival=True, blocked_interval=None,
                  require_wait=0.0):
    validation = dict(require_motion=bool(require_motion),
                      expect_arrival=bool(expect_arrival), seconds=135.0)
    if blocked_interval:
        validation['blocked_interval'] = list(blocked_interval)
    if require_wait:
        validation['require_wait_seconds'] = float(require_wait)
    return dict(
        map_file=map_file,
        initial_pose=[START_X, 0.0, 0.0],
        default_goal=[GOAL_X, 0.0],
        resolution=0.05, safety_margin=0.14, update_rate=50.0, command_timeout=0.5,
        sensor=copy.deepcopy(SENSOR),
        dual_ackermann_global_planner=copy.deepcopy(GLOBAL),
        dynamic_obstacles=dict(seed=int(seed), objects=objects),
        validation=validation, replay_name=replay_name,
        test_metadata=metadata)


def common_meta(group, kind, seed, speed_label, **extra):
    meta = dict(group=group, kind=kind, seed=int(seed),
                speed_label_mps=speed_label,
                phase=CTX['phase'], nominal_speed_mps=CTX['nominal_speed'],
                room_m=[ROOM_W, ROOM_H], aisle_clear_m=2 * AISLE_HALF_CLEAR,
                robot_source=str(CTX['config']),
                robot=dict(length=CTX['robot']['length'],
                           width=CTX['robot']['width']))
    meta.update(extra)
    return meta


def furniture_meta(objects):
    return [{'name': o['name'], 'x': o['keyframes'][0][1],
             'y': o['keyframes'][0][2], 'radius': o['radius']}
            for o in objects if o['name'].startswith('chair')]


def case_static(gap, seed):
    station = (-0.20, 0.20, 0.40)[seed_index(seed)]
    pair, geom = gap_objects(gap, station)
    extras = chair_clutter(seed, 1 if seed == 19 else 2,
                           exclude_x=(station,), gap_pair=(station, 0.0))
    objects = pair + [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                      for i, c in enumerate(extras)]
    meta = common_meta('A', 'static', seed, None,
                       gap_m=gap, gap_station_x=station, gap_radius=geom['radius'],
                       gap_centre_y=0.0, gap_circle_centre_y=geom['yc'], gap_side_clearance_m=geom['side_gap'],
                       gap_objects=['gap_low', 'gap_high'],
                       furniture=furniture_meta(objects),
                       dynamic_interaction=False)
    name = 'A_gap%03d_s%02d' % (round(gap * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, False,
                          'A 静态净宽 %d cm · seed %d' % (round(gap * 100), seed))
    return name, scene, corridor_map()


def crossing_frames(station, lead, speed):
    t_center = robot_arrival(station - lead)
    half = 1.875 / speed
    t0 = t_center - half
    frames = [[0.0, station, -1.0], [t0, station, -1.0],
              [t0 + 2 * half, station, 1.0], [t0 + 2 * half + 4.0, station, 1.0]]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    return frames, t_center


def case_crossing(speed, seed):
    station = (0.20, 0.45, 0.70)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    frames, t_center = crossing_frames(station, lead, speed)
    pedestrian = mover('pedestrian', 0.18, frames, speed)
    objects = [pedestrian]
    extras = chair_clutter(seed, 2, exclude_x=(station,),
                           avoid=traffic_samples(pedestrian))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('B', 'crossing', seed, speed, station_x=station,
                       meeting_lead_m=lead, centre_time_s=t_center,
                       furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'B_crossing_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 横穿 %.1f m/s · seed %d · lead %.2f' %
                          (speed, seed, lead))
    return name, scene, corridor_map()


def case_opposing(speed, seed):
    y = (-0.50, 0.50, -0.45)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    t_center = robot_arrival(-lead)
    duration = 1.875 * 2.4 / speed
    t0 = t_center - duration / 2.0
    if t0 < 0.2:
        raise ValueError('opposing start time %.2f too early' % t0)
    frames = [[0.0, 1.2, y], [t0, 1.2, y], [t0 + duration, -1.2, y],
              [t0 + duration + 4.0, -1.2, y]]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    oncoming = mover('oncoming', 0.18, frames, speed)
    objects = [oncoming]
    extras = chair_clutter(seed, 2, avoid=traffic_samples(oncoming))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('B', 'opposing', seed, speed, lane_y=y,
                       meeting_lead_m=lead, centre_time_s=t_center,
                       furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'B_opposing_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 对向 %.1f m/s · seed %d · lead %.2f' %
                          (speed, seed, lead))
    return name, scene, corridor_map()


def case_reversal(speed, seed):
    station = (0.20, 0.45, 0.70)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    t_lane = robot_arrival(station - lead)
    t0 = t_lane - 1.875 / speed
    t1 = t_lane + 2.0 + 0.5 * seed_index(seed)
    t2 = t1 + 1.875 / speed
    frames = [[0.0, station, -1.0], [t0, station, -1.0], [t_lane, station, 0.0],
              [t1, station, 0.0], [t2, station, -1.0], [t2 + 4.0, station, -1.0]]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    returner = mover('returner', 0.20, frames, speed)
    objects = [returner]
    extras = chair_clutter(seed, 2, exclude_x=(station,),
                           avoid=traffic_samples(returner))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('B', 'reversal', seed, speed, station_x=station,
                       meeting_lead_m=lead, lane_time_s=t_lane, hold_s=t1 - t_lane,
                       furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'B_reversal_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 折返 %.1f m/s · seed %d · lead %.2f' %
                          (speed, seed, lead))
    return name, scene, corridor_map()


def case_occlusion(speed, seed):
    station = (0.20, 0.45, 0.70)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    t_center = robot_arrival(station - lead)
    half = 1.875 / speed
    t0 = t_center - half
    frames = [[0.0, station, 1.0], [t0, station, 1.0],
              [t0 + 2 * half, station, -1.0], [t0 + 2 * half + 4.0, station, -1.0]]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    emerging = mover('emerging', 0.18, frames, speed)
    objects = [emerging]
    extras = chair_clutter(seed, 2, exclude_x=(station,),
                           avoid=traffic_samples(emerging))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('B', 'occlusion', seed, speed, station_x=station,
                       meeting_lead_m=lead, centre_time_s=t_center,
                       occluder=dict(x=-0.20, y=0.80, length=0.10, width=0.90),
                       hidden_until_y=0.53,
                       furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'B_occlusion_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 遮挡 %.1f m/s · seed %d · lead %.2f' %
                          (speed, seed, lead))
    return name, scene, corridor_map(occluder=True)


def case_gate(speed, seed):
    t_arr = robot_arrival(0.0)
    t_leave = t_arr + 4.0 + (-0.6, 0.0, 0.6)[seed_index(seed)]
    duration = move_time((0.0, 0.0), (1.2, 0.9), speed)
    frames = [[0.0, 0.0, 0.0], [t_leave, 0.0, 0.0],
              [t_leave + duration, 1.2, 0.9], [t_leave + duration + 8.0, 1.2, 0.9]]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    blocker = mover('gate_blocker', 0.18, frames, speed)
    objects = [blocker]
    extras = chair_clutter(seed, 2, exclude_x=(0.0,),
                           avoid=traffic_samples(blocker))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('B', 'gate', seed, speed, gate_clear_m=1.0, gate_x=0.0,
                       leave_time_s=t_leave, furniture=furniture_meta(objects),
                       dynamic_interaction=True)
    name = 'B_gate_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 门洞 %.1f m/s · seed %d' % (speed, seed),
                          blocked_interval=(t_leave - 6.0, t_leave + 1.0),
                          require_wait=2.0)
    scene['validation']['gate_x'] = 0.0
    return name, scene, corridor_map(gate=True)


def case_blocked(speed, seed):
    # The doorway forces a true wait; an open-aisle disc can be detoured.
    station = 0.0
    t_arr = robot_arrival(station)
    t_leave = t_arr + 10.0 + (-0.6, 0.0, 0.6)[seed_index(seed)]
    duration = move_time((0.0, 0.0), (1.2, 0.9), speed)
    frames = [[0.0, 0.0, 0.0], [t_leave, 0.0, 0.0],
              [t_leave + duration, 1.2, 0.9],
              [t_leave + duration + 8.0, 1.2, 0.9]]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    blocker = mover('blocker', 0.18, frames, speed)
    objects = [blocker]
    extras = chair_clutter(seed, 2, exclude_x=(0.0,),
                           avoid=traffic_samples(blocker))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('B', 'blocked', seed, speed, station_x=station,
                       gate_clear_m=1.0, leave_time_s=t_leave,
                       furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'B_blocked_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 堵路后放行 %.1f m/s · seed %d' % (speed, seed),
                          blocked_interval=(t_leave - 8.0, t_leave + 1.0),
                          require_wait=2.0)
    scene['validation']['gate_x'] = 0.0
    return name, scene, corridor_map(gate=True)


def case_square(speed, seed):
    i = seed_index(seed)
    xs = (0.00, 1.20, 2.20)
    ys = (-1.20, 1.20, -1.20)
    direction = (1, -1, 1)
    names = []
    objects = []
    for k, (x, y, sign) in enumerate(zip(xs, ys, direction)):
        station = x + (0.10 if i == 1 else 0.0) * (k - 1)
        lead = LEADS[(i + k) % 3]
        t_center = (station - lead - (-3.2)) / CTX['nominal_speed']
        half = 1.875 * 1.2 / speed
        t0 = t_center - half + (0.0, 0.4, -0.4)[i]
        t0 = max(0.3, t0)
        frames = [[0.0, station, -sign * 1.2], [t0, station, -sign * 1.2],
                  [t0 + 2 * half, station, sign * 1.2],
                  [t0 + 2 * half + 4.0, station, sign * 1.2]]
        check_segments([(k2[0], k2[1], k2[2]) for k2 in frames], speed)
        name = 'front_%s' % 'abc'[k]
        objects.append(mover(name, (0.18, 0.17, 0.20)[k], frames, speed))
        names.append(name)
    meta = common_meta('B', 'square', seed, speed, room_m=[8.0, 8.0],
                       aisle_clear_m=2.5, open_room=True, furniture=[],
                       dynamic_interaction=True)
    name = 'B_square_v%03d_s%02d' % (round(speed * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'B 方室 %.1f m/s · seed %d' % (speed, seed))
    scene['initial_pose'] = [-3.2, 0.0, 0.0]
    scene['default_goal'] = [3.2, 0.0]
    return name, scene, square_map()


def case_mixed(gap, seed, mode):
    station = (-0.25, 0.05, 0.35)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    pair, geom = gap_objects(gap, station)
    dyn_x = station + 0.90
    t_center = robot_arrival(dyn_x - lead)
    if mode == 'cross':
        half = 1.875 / 0.4
        t0 = t_center - half
        frames = [[0.0, dyn_x, -1.0], [t0, dyn_x, -1.0],
                  [t0 + 2 * half, dyn_x, 1.0], [t0 + 2 * half + 4.0, dyn_x, 1.0]]
        check_segments([(k[0], k[1], k[2]) for k in frames], 0.4)
        dynamic = mover('pedestrian', 0.18, frames, 0.4)
        label = 'C 混合净宽 %d cm · 横穿 0.4 · seed %d' % (round(gap * 100), seed)
        kind = 'mixed_cross'
    elif mode == 'opposing':
        duration = 1.875 * 2.4 / 0.4
        t0 = t_center - duration / 2.0
        lane_y = (-0.05, 0.0, 0.05)[seed_index(seed)]
        frames = [[0.0, 1.2, lane_y], [t0, 1.2, lane_y],
                  [t0 + duration, -1.2, lane_y],
                  [t0 + duration + 4.0, -1.2, lane_y]]
        check_segments([(k[0], k[1], k[2]) for k in frames], 0.4)
        dynamic = mover('oncoming', 0.18, frames, 0.4)
        label = 'C 混合净宽 %d cm · 对向 0.4 · seed %d' % (round(gap * 100), seed)
        kind = 'mixed_opposing'
    else:
        raise ValueError(mode)
    extras = chair_clutter(seed, 1, exclude_x=(station,), gap_pair=(station, 0.0),
                           avoid=traffic_samples(dynamic))
    objects = pair + [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                      for i, c in enumerate(extras)] + [dynamic]
    meta = common_meta('C', kind, seed, 0.4, gap_m=gap, gap_station_x=station,
                       gap_radius=geom['radius'], gap_centre_y=0.0, gap_circle_centre_y=geom['yc'],
                       gap_side_clearance_m=geom['side_gap'],
                       dynamic_station_x=dyn_x, meeting_lead_m=lead,
                       centre_time_s=t_center, furniture=furniture_meta(objects),
                       dynamic_interaction=True)
    name = 'C_%s_gap%03d_v040_s%02d' % (kind, round(gap * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True, label)
    return name, scene, corridor_map()


def case_mixed_opposing_yield(seed, gap=0.8, speed=0.4):
    """Scripted oncoming pedestrian that yields outside the narrow opening.

    This is an explicit deterministic keyframe script (not a real human
    reaction model): the oncoming pedestrian reaches the far side of the
    opening, pauses, steps laterally into the open side aisle, waits until
    the nominal robot has passed that x position, then returns to the lane.
    Geometry, gap width, three static cylinders, robot body and seed match the
    original C_mixed_opposing_gap800 cases exactly.
    """
    i = seed_index(seed)
    station = (-0.25, 0.05, 0.35)[i]
    lead = LEADS[i]
    pair, geom = gap_objects(gap, station)
    lane_y = (-0.05, 0.0, 0.05)[i]
    side = 1.0 if i % 2 == 0 else -1.0
    side_y = side * (0.92 + 0.03 * i)
    x_side = station + 0.65
    t_gap = robot_arrival(station)
    approach = move_time((1.2, lane_y), (x_side, lane_y), speed)
    lateral = move_time((x_side, lane_y), (x_side, side_y), speed)
    pause = 0.8
    t_aside = t_gap - 2.0
    t0 = t_aside - lateral - pause - approach
    if t0 < 0.2:
        raise ValueError('yield start time %.2f too early' % t0)
    t_resume = robot_arrival(x_side) + 1.5
    t_lane = t_resume + lateral
    t_end = t_lane + move_time((x_side, lane_y), (-1.2, lane_y), speed)
    frames = [
        [0.0, 1.2, lane_y],
        [t0, 1.2, lane_y],
        [t0 + approach, x_side, lane_y],
        [t0 + approach + pause, x_side, lane_y],
        [t0 + approach + pause + lateral, x_side, side_y],
        [t_resume, x_side, side_y],
        [t_lane, x_side, lane_y],
        [t_end, -1.2, lane_y],
        [t_end + 4.0, -1.2, lane_y],
    ]
    check_segments([(k[0], k[1], k[2]) for k in frames], speed)
    yielding = mover('yielding_pedestrian', 0.18, frames, speed)
    extras = chair_clutter(seed, 1, exclude_x=(station,),
                           gap_pair=(station, 0.0),
                           avoid=traffic_samples(yielding))
    objects = pair + [stationary('chair_%d' % j, c['x'], c['y'], c['radius'])
                      for j, c in enumerate(extras)] + [yielding]
    meta = common_meta(
        'E', 'opposing_yield', seed, speed, gap_m=gap,
        gap_station_x=station, gap_radius=geom['radius'],
        gap_centre_y=0.0, gap_circle_centre_y=geom['yc'],
        gap_side_clearance_m=geom['side_gap'],
        dynamic_station_x=x_side, meeting_lead_m=lead,
        centre_time_s=t_gap, yield_side_y=side_y,
        yield_start_s=t0, yield_aside_s=t_aside,
        yield_resume_s=t_resume, scripted_simulation=True,
        furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'E_opposing_yield_gap%03d_v040_s%02d' % (round(gap * 1000), seed)
    scene = base_scenario(
        name, 'map_%s.yaml' % name, seed, objects, meta, True,
        'E 净宽 %d cm 对向 0.4 行人脚本侧让放行(非真人) · seed %d' %
        (round(gap * 100), seed))
    return name, scene, corridor_map()


V5_AISLE_HALF_CLEAR = 1.50
V5_GAPS = (1.50, 1.65, 1.80)
V5_RADII = (0.20, 0.19, 0.21)


def v5_corridor_map():
    obstacles = outer_walls()
    wall_center = V5_AISLE_HALF_CLEAR + WALL_T / 2.0
    for y in (-wall_center, wall_center):
        obstacles.append(rect(0, y, ROOM_W, WALL_T))
    return dict(world=dict(width=ROOM_W, height=ROOM_H), obstacles=obstacles)


def v5_gap_objects(gap, station_x, radius):
    yc = gap / 2.0 + radius
    pair = [stationary('gap_low', station_x, -yc, radius),
            stationary('gap_high', station_x, yc, radius)]
    return pair, dict(radius=radius, yc=yc,
                      side_gap=V5_AISLE_HALF_CLEAR - (yc + radius))


def trigger_path_samples(spec, step=0.05):
    start = tuple(spec['start'])
    trigger = spec['trigger']
    mag = abs(float(trigger.get('side_offset_m', .34)))
    sides = ([mag, -mag] if trigger.get('side_adaptive')
             else [float(trigger.get('side_offset_m', .34))])
    pass_x = float(trigger.get('pass_x_m', -1.5))
    out = []
    radius = float(spec.get('radius', .18))
    paths = []
    if trigger.get('mode') == 'stop_then_yield':
        stop_x = float(trigger.get('station_x', 0.0)) + float(
            trigger.get('stop_x_offset_m', .55))
        lanes = ([-0.42, 0.0, 0.42] if trigger.get('stop_on_vehicle_side')
                 else [start[1]])
        for side in sides:
            for lane in lanes:
                paths.append([start, (stop_x, lane), (stop_x, side),
                              (pass_x, side)])
    else:
        for side in sides:
            paths.append([start, (start[0], side), (pass_x, side)])
    for points in paths:
        for a, b in zip(points, points[1:]):
            n = max(1, int(math.ceil(math.dist(a, b) / step)))
            for k in range(n + 1):
                u = k / n
                out.append((a[0] + u * (b[0] - a[0]),
                            a[1] + u * (b[1] - a[1]), radius))
    return out


def v5_chairs(seed, count, station, gap_centers, avoid,
              x_range=(-2.0, 2.0)):
    rng = random.Random(int(seed) * 1009 + 29)
    chairs, tried = [], 0
    radius_choices = (0.16, 0.18, 0.20, 0.22)
    while len(chairs) < count and tried < 3000:
        tried += 1
        radius = rng.choice(radius_choices)
        x = rng.uniform(*x_range)
        y = rng.choice((-1, 1)) * rng.uniform(0.55 + radius,
                                               V5_AISLE_HALF_CLEAR - radius - 0.10)
        if any(math.hypot(x - cx, y - cy) < radius + gr + 0.12
               for cx, cy, gr in gap_centers):
            continue
        if any(math.hypot(x - ax, y - ay) < radius + ar + 0.15
               for ax, ay, ar in avoid):
            continue
        if any(math.hypot(x - c['x'], y - c['y']) < radius + c['radius'] + 0.15
               for c in chairs):
            continue
        chairs.append(dict(x=x, y=y, radius=radius))
    if len(chairs) < count:
        raise RuntimeError('could not place %d V5 chairs for seed %s' %
                           (count, seed))
    return chairs


def v5_exit_layout(seed):
    i = seed_index(seed)
    if i == 0:
        return dict(side='symmetric', expected_vehicle_side='right',
                    obstacle=None)
    if i == 1:
        return dict(side='left', expected_vehicle_side='right',
                    obstacle=dict(x=0.95, y=0.82, radius=0.16))
    return dict(side='right', expected_vehicle_side='left',
                obstacle=dict(x=0.95, y=-0.82, radius=0.16))


def v5_scene(gap, seed, kind):
    station = 0.0
    radius = V5_RADII[seed_index(seed)]
    pair, geom = v5_gap_objects(gap, station, radius)
    gap_centers = [(station, -geom['yc'], radius),
                   (station, geom['yc'], radius)]
    exit_layout = v5_exit_layout(seed)
    side = 0.34
    pedestrian = None
    if kind in ('pass_yield', 'stop_yield'):
        trigger = dict(
            mode='yield_on_approach' if kind == 'pass_yield' else 'stop_then_yield',
            station_x=station, side_offset_m=side, pass_x_m=-1.5,
            max_trigger_distance_m=4.0,
            trigger_lead_s=0.0 if kind == 'pass_yield' else 7.1,
            stop_x_offset_m=0.55, hold_s=12.0,
            release_after_stop_s=0.5,
            side_adaptive=True, min_vehicle_lateral_m=0.06,
            stop_on_vehicle_side=(kind == 'stop_yield'))
        pedestrian = dict(
            name='pedestrian', radius=0.18, height=0.6, max_speed=0.4,
            bounds=[-1.9, 1.4, -0.6, 0.8], start=[1.1, 0.0],
            trigger=trigger)
    avoid = trigger_path_samples(pedestrian) if pedestrian else []
    extra_objects = []
    exit_record = dict(exit_layout)
    if exit_layout['obstacle']:
        ob = exit_layout['obstacle']
        extra_objects.append(stationary('exit_obstacle', ob['x'], ob['y'],
                                        ob['radius']))
        exit_record['obstacle'] = dict(ob)
        entry_count = 1
    else:
        entry_count = 2
    entry = v5_chairs(seed, entry_count, station, gap_centers,
                      avoid + [(station, 0.0, 0.4)],
                      x_range=(-2.0, -0.95))
    extra_objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                      for i, c in enumerate(entry)]
    objects = pair + extra_objects
    if pedestrian:
        objects.append(pedestrian)
    meta_extra = dict(
        gap_m=gap, gap_station_x=station, gap_radius=geom['radius'],
        gap_centre_y=0.0, gap_circle_centre_y=geom['yc'],
        gap_side_clearance_m=geom['side_gap'],
        aisle_clear_m=2 * V5_AISLE_HALF_CLEAR,
        furniture=furniture_meta(objects),
        exit_layout=exit_record,
        scripted_simulation=bool(pedestrian),
        observation_triggered=bool(pedestrian),
        expected_vehicle_slow_speed_mps=0.10,
        pedestrian_side_offset_y_m=side if pedestrian else None)
    if pedestrian:
        meta_extra['pedestrian_trigger'] = dict(pedestrian['trigger'])
    if kind == 'static':
        name = 'V5_static_gap%03d_s%02d' % (round(gap * 1000), seed)
        meta = common_meta('V5', 'v5_static', seed, None, **meta_extra)
        label = 'V5 静态加宽主通道 净宽 %d cm · seed %d' % (
            round(gap * 100), seed)
        scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta,
                              False, label)
    elif kind == 'pass_yield':
        name = 'V5_pass_gap%03d_s%02d' % (round(gap * 1000), seed)
        meta = common_meta('V5', 'v5_pass_yield', seed, 0.4, **meta_extra)
        label = ('V5 净宽 %d cm 对向 0.4 观测触发侧让同时过口 · seed %d' %
                 (round(gap * 100), seed))
        scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta,
                              True, label)
    else:
        name = 'V5_stop_gap%03d_s%02d' % (round(gap * 1000), seed)
        meta = common_meta('V5', 'v5_stop_yield', seed, 0.4, **meta_extra)
        label = 'V5 净宽 %d cm 近距来人停稳侧让恢复 · seed %d' % (
            round(gap * 100), seed)
        scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta,
                              True, label)
    return name, scene, v5_corridor_map()


def case_v5_pass(gap, seed):
    return v5_scene(gap, seed, 'pass_yield')


def case_v5_stop(gap, seed):
    return v5_scene(gap, seed, 'stop_yield')


def case_v5_static(gap, seed):
    return v5_scene(gap, seed, 'static')


def case_triple(gap, seed):
    station = (-0.25, 0.05, 0.35)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    pair, geom = gap_objects(gap, station)
    dyn_x = station + 0.90
    t_lane = robot_arrival(dyn_x - lead)
    dwell = 4.0
    duration = move_time((dyn_x, 1.0), (dyn_x, 0.0), 0.4)
    t_in = t_lane - duration
    t_out = t_lane + dwell
    frames = [[0.0, dyn_x, 1.0], [t_in, dyn_x, 1.0], [t_lane, dyn_x, 0.0],
              [t_out, dyn_x, 0.0], [t_out + duration, dyn_x, 1.0],
              [t_out + duration + 6.0, dyn_x, 1.0]]
    check_segments([(k[0], k[1], k[2]) for k in frames], 0.4)
    stayer = mover('stayer', 0.18, frames, 0.4)
    extra = chair_clutter(seed, 1, exclude_x=(station,), gap_pair=(station, 0.0),
                          avoid=traffic_samples(stayer))[0]
    objects = pair + [stationary('chair_0', extra['x'], extra['y'], extra['radius']),
                      stayer]
    meta = common_meta('C', 'triple_stay', seed, 0.4, gap_m=gap,
                       gap_station_x=station, gap_radius=geom['radius'],
                       gap_centre_y=0.0, gap_circle_centre_y=geom['yc'], gap_side_clearance_m=geom['side_gap'],
                       dynamic_station_x=dyn_x, meeting_lead_m=lead,
                       lane_time_s=t_lane, dwell_s=dwell,
                       furniture=furniture_meta(objects), dynamic_interaction=True)
    name = 'C_triple_stay_gap%03d_s%02d' % (round(gap * 1000), seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'C 三障碍停留净宽 %d cm · seed %d' % (round(gap * 100), seed),
                          blocked_interval=(t_lane, t_out + 0.5), require_wait=2.0)
    scene['validation']['gate_x'] = None
    return name, scene, corridor_map()


def case_d(dwell, seed):
    station = (0.0, 0.2, 0.4)[seed_index(seed)]
    lead = LEADS[seed_index(seed)]
    side = 1.0 if seed_index(seed) % 2 == 0 else -1.0
    t_lane = robot_arrival(station - lead)
    duration = move_time((station, side * 1.0), (station, 0.0), 0.4)
    t_in = t_lane - duration
    t_out = t_lane + dwell
    frames = [[0.0, station, side * 1.0], [t_in, station, side * 1.0],
              [t_lane, station, 0.0], [t_out, station, 0.0],
              [t_out + duration, station, side * 1.0],
              [t_out + duration + 10.0, station, side * 1.0]]
    check_segments([(k[0], k[1], k[2]) for k in frames], 0.4)
    target = mover('target', 0.19, frames, 0.4)
    objects = [target]
    extras = chair_clutter(seed, 2, exclude_x=(station,),
                           avoid=traffic_samples(target))
    objects += [stationary('chair_%d' % i, c['x'], c['y'], c['radius'])
                for i, c in enumerate(extras)]
    meta = common_meta('D', 'stay_release', seed, 0.4, station_x=station,
                       meeting_lead_m=lead, lane_enter_s=t_lane, dwell_s=dwell,
                       lane_clear_s=t_out, furniture=furniture_meta(objects),
                       dynamic_interaction=True)
    name = 'D_stay_d%02d_s%02d' % (dwell, seed)
    scene = base_scenario(name, 'map_%s.yaml' % name, seed, objects, meta, True,
                          'D 前方停留 %d s 后离开 · seed %d' % (dwell, seed),
                          blocked_interval=(t_lane, t_out + 0.5), require_wait=2.0)
    scene['validation']['gate_x'] = None
    return name, scene, corridor_map()


# ---- geometry validation -------------------------------------------------
def point_rect_distance(px, py, item):
    pose, shape = item['pose'], item['shape']
    c, s = math.cos(-pose.get('yaw', 0.0)), math.sin(-pose.get('yaw', 0.0))
    dx, dy = px - pose['x'], py - pose['y']
    lx, ly = c * dx - s * dy, s * dx + c * dy
    qx, qy = abs(lx) - shape['length'] / 2, abs(ly) - shape['width'] / 2
    return math.hypot(max(qx, 0), max(qy, 0)) + min(max(qx, qy), 0)


def wall_clearance(x, y, radius, map_data):
    return min(point_rect_distance(x, y, item) - radius
               for item in map_data['obstacles'])


def quintic(keyframes, t):
    times = [k[0] for k in keyframes]
    if t <= times[0]:
        return keyframes[0][1], keyframes[0][2]
    if t >= times[-1]:
        return keyframes[-1][1], keyframes[-1][2]
    i = max(0, min(len(times) - 2, bisect_right(times, t) - 1))
    a, b = keyframes[i], keyframes[i + 1]
    u = (t - a[0]) / (b[0] - a[0])
    f = u * u * u * (10 + u * (-15 + 6 * u))
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])


def segment_rect_hit(p0, p1, item, samples=80):
    for k in range(samples + 1):
        u = k / samples
        x = p0[0] + u * (p1[0] - p0[0])
        y = p0[1] + u * (p1[1] - p0[1])
        if point_rect_distance(x, y, item) <= 0.0:
            return True
    return False


def validate_case(name, scene, map_data):
    meta = scene['test_metadata']
    robot = meta['robot']
    width, height = map_data['world']['width'], map_data['world']['height']
    errors = []
    if not (5.0 <= width <= 8.0 and 5.0 <= height <= 8.0):
        errors.append('room %.2fx%.2f outside 5-8 m' % (width, height))
    if not meta.get('open_room') and not (2.0 <= meta['aisle_clear_m'] <= 3.0):
        errors.append('aisle %.2f outside 2-3 m' % meta['aisle_clear_m'])
    objects = scene['dynamic_obstacles']['objects']
    triggered = [o for o in objects if 'trigger' in o]
    static = [o for o in objects
              if 'trigger' not in o and len({(round(k[1], 9), round(k[2], 9))
                                             for k in o.get('keyframes', [])}) == 1]
    moving = [o for o in objects if o not in static and o not in triggered]
    for obj in static:
        x, y = obj['keyframes'][0][1:]
        gap = wall_clearance(x, y, obj['radius'], map_data)
        if gap < -1e-6:
            errors.append('%s intersects a wall by %.4f m' % (obj['name'], -gap))
        for other in static:
            if other is obj:
                continue
            d = math.hypot(x - other['keyframes'][0][1], y - other['keyframes'][0][2])
            if d < obj['radius'] + other['radius'] - 1e-6:
                errors.append('%s overlaps %s' % (obj['name'], other['name']))
    max_time = max([k[0] for o in objects
                    for k in o.get('keyframes', [])] + [0.0])
    t = 0.0
    min_wall = min_static = min_moving = float('inf')
    while t <= max_time:
        positions = {}
        for obj in moving:
            p = quintic(obj['keyframes'], t)
            positions[obj['name']] = p
            gap = wall_clearance(p[0], p[1], obj['radius'], map_data)
            min_wall = min(min_wall, gap)
            if gap < -1e-6:
                errors.append('%s crosses a wall at t=%.2f by %.4f m' %
                              (obj['name'], t, -gap))
                break
            for other in static:
                d = math.hypot(p[0] - other['keyframes'][0][1],
                               p[1] - other['keyframes'][0][2])
                gap2 = d - obj['radius'] - other['radius']
                min_static = min(min_static, gap2)
                if gap2 < -1e-6:
                    errors.append('%s hits %s at t=%.2f' % (obj['name'], other['name'], t))
                    break
        names = list(positions)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                d = math.dist(positions[a], positions[b])
                gap2 = d - next(o['radius'] for o in moving if o['name'] == a) - \
                    next(o['radius'] for o in moving if o['name'] == b)
                min_moving = min(min_moving, gap2)
                if gap2 < -1e-6:
                    errors.append('%s overlaps %s at t=%.2f' % (a, b, t))
        t += 0.02
    for obj in moving + triggered:
        if obj['max_speed'] <= 0:
            errors.append('%s speed must be positive' % obj['name'])
    for obj in triggered:
        x0, x1, y0, y1 = obj['bounds']
        for px, py, prad in trigger_path_samples(obj):
            if not (x0 <= px <= x1 and y0 <= py <= y1):
                errors.append('%s path exits bounds at (%.3f, %.3f)' %
                              (obj['name'], px, py))
                break
            gap = wall_clearance(px, py, prad, map_data)
            min_wall = min(min_wall, gap)
            if gap < -1e-6:
                errors.append('%s path crosses wall by %.4f m at (%.2f, %.2f)' %
                              (obj['name'], -gap, px, py))
                break
            for other in static:
                d = math.hypot(px - other['keyframes'][0][1],
                               py - other['keyframes'][0][2])
                gap2 = d - prad - other['radius']
                min_static = min(min_static, gap2)
                if gap2 < -1e-6:
                    errors.append('%s path hits %s at (%.2f, %.2f)' %
                                  (obj['name'], other['name'], px, py))
                    break
    if meta.get('gap_m') is not None:
        pair = [o for o in static if o['name'] in ('gap_low', 'gap_high')]
        if len(pair) != 2:
            errors.append('missing gap pair')
        else:
            d = math.dist(pair[0]['keyframes'][0][1:], pair[1]['keyframes'][0][1:])
            net = d - pair[0]['radius'] - pair[1]['radius']
            if abs(net - meta['gap_m']) > 1e-6:
                errors.append('generated net gap %.6f != %.6f' % (net, meta['gap_m']))
            if meta['gap_side_clearance_m'] >= robot['width'] + 0.10:
                errors.append('side gap %.3f would allow bypass' %
                              meta['gap_side_clearance_m'])
    if meta['kind'] == 'gate':
        # Doorway: gap between the two stub inner faces is 2*0.5 = 1.0 m.
        stubs = [o for o in map_data['obstacles']
                 if abs(o['pose']['x']) < 1e-9 and
                 abs(abs(o['pose']['y']) - 0.905) < 1e-9]
        if len(stubs) != 2:
            errors.append('gate stubs not found')
    if meta['kind'] == 'occlusion':
        occluder = [o for o in map_data['obstacles']
                    if abs(o['pose']['x'] + 0.20) < 1e-9 and
                    abs(o['pose']['y'] - 0.80) < 1e-9]
        if not occluder:
            errors.append('occluder missing')
        else:
            start = next(o for o in moving if o['name'] == 'emerging')['keyframes'][0]
            sensor = (scene['initial_pose'][0] + SENSOR['offset'][0],
                      scene['initial_pose'][1] + SENSOR['offset'][1])
            if not segment_rect_hit(sensor, start[1:], occluder[0]):
                errors.append('initial line of sight to emerging object is not blocked')
    total_errors = len(errors)
    if total_errors > 20:
        errors = errors[:20] + ['... %d more geometry errors' % (total_errors - 20)]
    return dict(name=name, passed=total_errors == 0, errors=errors,
                min_wall_clearance_m=min_wall if math.isfinite(min_wall) else None,
                min_static_clearance_m=min_static if math.isfinite(min_static) else None,
                min_mover_clearance_m=min_moving if math.isfinite(min_moving) else None,
                robot=robot, phase=CTX['phase'], nominal_speed_mps=CTX['nominal_speed'])


def priority(name):
    if name.startswith('A_'):
        return 0
    if name.startswith('C_mixed_cross_gap080'):
        return 1
    if name.startswith('C_mixed_opposing_gap080'):
        return 2
    if name.startswith('C_triple_stay_gap100'):
        return 3
    if name.startswith('D_'):
        return 4
    if name.startswith('B_'):
        return 5
    return 6


def all_cases(groups):
    cases = []
    if 'A' in groups:
        for gap in GAPS:
            for seed in SEEDS:
                cases.append(case_static(gap, seed))
    if 'B' in groups:
        for speed in SPEEDS:
            for seed in SEEDS:
                for fn in (case_crossing, case_opposing, case_reversal,
                           case_occlusion, case_gate, case_blocked, case_square):
                    cases.append(fn(speed, seed))
    if 'C' in groups:
        for gap in GAPS:
            for seed in SEEDS:
                cases.append(case_mixed(gap, seed, 'cross'))
                cases.append(case_triple(gap, seed))
        for seed in SEEDS:
            cases.append(case_mixed(0.8, seed, 'opposing'))
    if 'D' in groups:
        for dwell in (3, 4, 5):
            for seed in SEEDS:
                cases.append(case_d(dwell, seed))
    if 'E' in groups:
        for seed in SEEDS:
            cases.append(case_mixed_opposing_yield(seed))
    if 'V5' in groups:
        for gap in V5_GAPS:
            for seed in SEEDS:
                cases.append(case_v5_pass(gap, seed))
        for seed in SEEDS:
            cases.append(case_v5_stop(1.5, seed))
        for gap in (1.5, 1.8):
            for seed in SEEDS:
                cases.append(case_v5_static(gap, seed))
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--groups', default='A,B,C,D')
    parser.add_argument('--only', default='')
    parser.add_argument('--config', type=Path, default=V3)
    parser.add_argument('--nominal-speed', type=float, default=0.12)
    args = parser.parse_args()
    global CTX
    robot = robot_geometry(args.config)
    phase = 'p%02d' % round(args.nominal_speed * 100)
    CTX = dict(config=args.config, robot=dict(length=robot['length'],
                                              width=robot['width']),
               nominal_speed=args.nominal_speed, phase=phase)
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    groups = [g.strip().upper() for g in args.groups.split(',') if g.strip()]
    only = {x.strip() for x in args.only.split(',') if x.strip()}
    cases = all_cases(groups)
    if only:
        cases = [c for c in cases if c[0] in only]
    cases.sort(key=lambda case: (priority(case[0]), case[0]))
    manifest, geometry = [], []
    seen = set()
    for name, scene, map_data in cases:
        if name in seen:
            raise ValueError('duplicate case ' + name)
        seen.add(name)
        scene = copy.deepcopy(scene)
        check = validate_case(name, scene, map_data)
        geometry.append(check)
        if not check['passed']:
            raise ValueError('geometry check failed for %s: %s' %
                             (name, '; '.join(check['errors'])))
        map_name = scene['map_file']
        (root / map_name).write_text(yaml.safe_dump(map_data, sort_keys=False))
        scenario_path = root / ('scenario_%s.yaml' % name)
        scenario_path.write_text(yaml.safe_dump(scene, sort_keys=False, allow_unicode=True))
        meta = copy.deepcopy(scene['test_metadata'])
        meta.update(name=name, scenario=str(scenario_path), map=str(root / map_name),
                    map_sha256=hashlib.sha256((root / map_name).read_bytes()).hexdigest(),
                    scenario_sha256=hashlib.sha256(scenario_path.read_bytes()).hexdigest(),
                    geometry_check=check)
        manifest.append(meta)
    (root / 'manifest.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    (root / 'manifest.csv').write_text(
        'name,group,kind,seed,phase,nominal_speed_mps,speed_label_mps,gap_m,'
        'gap_station_x,meeting_lead_m\n' +
        '\n'.join('%s,%s,%s,%s,%s,%s,%s,%s,%s,%s' % (
            m['name'], m['group'], m['kind'], m['seed'], m['phase'],
            m['nominal_speed_mps'],
            '' if m.get('speed_label_mps') is None else m['speed_label_mps'],
            m.get('gap_m', ''), m.get('gap_station_x', ''),
            m.get('meeting_lead_m', '')) for m in manifest) + '\n')
    (root / 'geometry_report.json').write_text(
        json.dumps(dict(robot=robot, phase=phase,
                        nominal_speed_mps=args.nominal_speed,
                        cases=geometry), indent=2, ensure_ascii=False) + '\n')
    print('WROTE %d cases to %s phase=%s robot=%.3fx%.3f' %
          (len(manifest), root, phase, robot['length'], robot['width']))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
