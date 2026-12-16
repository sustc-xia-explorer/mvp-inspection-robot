#!/usr/bin/env python3
"""Analyze phase-1 block-hold baseline runs (3 seeds).

Detects t0 from truth trajectory (blocker stops permanently on original path),
evaluates whether/ when an effective local-route detour around the blocker is
selected (geometry: crosses blocker x, lateral offset and clearance margins,
extends past blocker; sustained >=0.3 s), and measures actual execution, stops,
clearance, bypass/arrival and failures.  Does not modify any algorithm/config.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def point_rect_distance(px, py, item):
    pose, shape = item['pose'], item['shape']
    c = math.cos(-pose.get('yaw', 0.0))
    s = math.sin(-pose.get('yaw', 0.0))
    dx, dy = px - pose['x'], py - pose['y']
    lx, ly = c * dx - s * dy, s * dx + c * dy
    qx = abs(lx) - shape['length'] / 2.0
    qy = abs(ly) - shape['width'] / 2.0
    return math.hypot(max(qx, 0), max(qy, 0)) + min(max(qx, qy), 0)


def rect_circle_clearance(vx, vy, yaw, length, width, px, py, radius):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - vx, py - vy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = abs(lx) - length / 2.0
    qy = abs(ly) - width / 2.0
    return (math.hypot(max(qx, 0.0), max(qy, 0.0)) +
            min(max(qx, qy), 0.0) - radius)


def seg_point_dist(a, b, p):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(ax - px, ay - py)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def interp_traj(rows, t):
    ts = [r['t'] for r in rows]
    if t <= ts[0]:
        return rows[0]
    if t >= ts[-1]:
        return rows[-1]
    i = bisect.bisect_right(ts, t) - 1
    a, b = rows[i], rows[i + 1]
    u = (t - a['t']) / max(b['t'] - a['t'], 1e-9)
    return dict(t=t, x=a['x'] + u * (b['x'] - a['x']),
                y=a['y'] + u * (b['y'] - a['y']),
                yaw=a['yaw'] + u * (b['yaw'] - a['yaw']),
                v=a['v'] + u * (b['v'] - a['v']))


def interp_track(track, t):
    ts = track['t']
    if t <= ts[0]:
        return track['x'][0], track['y'][0], track['vx'][0], track['vy'][0]
    if t >= ts[-1]:
        return track['x'][-1], track['y'][-1], track['vx'][-1], track['vy'][-1]
    i = bisect.bisect_right(ts, t) - 1
    u = (t - ts[i]) / max(ts[i + 1] - ts[i], 1e-9)
    return (track['x'][i] + u * (track['x'][i + 1] - track['x'][i]),
            track['y'][i] + u * (track['y'][i + 1] - track['y'][i]),
            track['vx'][i] + u * (track['vx'][i + 1] - track['vx'][i]),
            track['vy'][i] + u * (track['vy'][i + 1] - track['vy'][i]))


def merge_true(flags, times, min_gap=0.15, min_len=0.0):
    out, start, last = [], None, None
    for flag, t in zip(flags, times):
        if flag:
            if start is None:
                start = t
            last = t
        elif start is not None:
            out.append([start, last])
            start = last = None
    if start is not None:
        out.append([start, last])
    merged = []
    for a, b in out:
        if merged and a - merged[-1][1] <= min_gap:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    return [[a, b] for a, b in merged if b - a >= min_len]


def evaluate_route(points, x_stop, blocker_radius, map_data, chairs,
                   robot, blocker_clear_margin=0.10):
    if not points or len(points) < 2:
        return dict(effective=False, reason='empty')
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    minx, maxx = min(xs), max(xs)
    if not (minx <= x_stop <= maxx):
        return dict(effective=False, reason='does_not_cover_blocker_x',
                    lateral_offset_m=None)
    y_at = None
    for a, b in zip(points, points[1:]):
        x1, y1 = a
        x2, y2 = b
        if (x1 - x_stop) * (x2 - x_stop) <= 0 and abs(x2 - x1) > 1e-9:
            u = (x_stop - x1) / (x2 - x1)
            y_at = y1 + u * (y2 - y1)
            break
    if y_at is None:
        nearest = min(points, key=lambda p: abs(p[0] - x_stop))
        y_at = nearest[1]
    lateral = abs(y_at)
    min_d_blocker = min(seg_point_dist(a, b, (x_stop, 0.0))
                        for a, b in zip(points, points[1:]))
    half_w = robot['width'] / 2.0
    vradius = 0.5 * math.hypot(robot['length'], robot['width'])
    blocker_clear = min_d_blocker - blocker_radius - half_w
    min_wall = float('inf')
    for px, py in points:
        min_wall = min(min_wall, min(
            point_rect_distance(px, py, item) for item in map_data['obstacles']))
    wall_clear = min_wall - vradius
    chair_clear = float('inf')
    for px, py in points:
        for chair in chairs:
            chair_clear = min(chair_clear,
                              math.hypot(px - chair['x'], py - chair['y']) -
                              chair['radius'] - vradius)
    extends_past = maxx >= x_stop + 0.20
    effective = (lateral >= 0.46 and blocker_clear >= blocker_clear_margin and
                 wall_clear >= 0.08 and chair_clear >= 0.08 and extends_past)
    return dict(
        effective=bool(effective),
        reason='ok' if effective else 'insufficient',
        lateral_offset_m=lateral, y_at_blocker_x=y_at,
        min_distance_to_blocker_center_m=min_d_blocker,
        blocker_clearance_m=blocker_clear,
        wall_clearance_m=wall_clear,
        chair_clearance_m=chair_clear,
        extends_past_blocker=bool(extends_past),
        max_x=maxx)


def analyze_run(run_dir, batch):
    scenario_path = run_dir / 'scenario_snapshot.yaml'
    scenario = yaml.safe_load(scenario_path.read_text())
    meta = scenario.get('test_metadata', {})
    robot = meta.get('robot', {})
    length = float(robot.get('length', 0.495))
    width = float(robot.get('width', 0.36))
    robot = dict(length=length, width=width)
    verification = json.loads((run_dir / 'verification.json').read_text())
    metrics_path = run_dir / 'metrics.json'
    metrics = json.loads(metrics_path.read_text()) if metrics_path.is_file() else {}
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    goal = summary['goals'][0]
    t0_goal = float(goal['wall_seconds'])
    rowsl = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0_goal)
    if not rowsl:
        raise RuntimeError('no trajectory rows')
    rows = rowsl
    times = [r['t'] for r in rows]
    map_path = run_dir / 'world/map.yaml'
    if not map_path.is_file():
        map_path = Path(scenario['map_file'])
    map_data = yaml.safe_load(map_path.read_text())
    # Static chairs are stationary discs in dynamic objects.
    chairs = []
    for obj in scenario['dynamic_obstacles']['objects']:
        frames = obj.get('keyframes', [])
        if frames and len({(round(k[1], 9), round(k[2], 9))
                           for k in frames}) == 1 and obj['name'] != 'blocker':
            chairs.append(dict(x=frames[0][1], y=frames[0][2],
                               radius=obj.get('radius', 0.18)))
    blocker_spec = [o for o in scenario['dynamic_obstacles']['objects']
                    if o['name'] == 'blocker'][0]
    x_stop, y_stop = meta.get('blocker_stop_position', [0.0, 0.0])
    blocker_radius = float(blocker_spec.get('radius', 0.18))
    t0_key = float(meta.get('blocker_t0', 0.0))
    # Truth track for blocker.
    track = dict(t=[], x=[], y=[], vx=[], vy=[])
    with (run_dir / 'world/dynamic_obstacles.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['name'] != 'blocker':
                continue
            track['t'].append(float(row['time']))
            track['x'].append(float(row['x']))
            track['y'].append(float(row['y']))
            track['vx'].append(float(row['vx']))
            track['vy'].append(float(row['vy']))
    if not track['t']:
        raise RuntimeError('no blocker truth rows')
    final_x, final_y = track['x'][-1], track['y'][-1]
    # Detect first sample of the permanent final stationary tail near endpoint.
    idx = len(track['t']) - 1
    while idx > 0:
        k = idx - 1
        speed = math.hypot(track['vx'][k], track['vy'][k])
        if speed < 1e-5 and math.hypot(track['x'][k] - final_x,
                                       track['y'][k] - final_y) < 1e-3:
            idx = k
        else:
            break
    t0_truth_tail = track['t'][idx]
    last_moving = None
    for k in range(len(track['t'])):
        if math.hypot(track['vx'][k], track['vy'][k]) > 1e-4:
            last_moving = track['t'][k]
    t0 = t0_truth_tail
    blocker_stationary_end = track['t'][-1] - t0
    truth_stop = [final_x, final_y]
    # Vehicle at t0.
    veh_t0 = interp_traj(rows, t0)
    front_x = veh_t0['x'] + (length / 2.0) * math.cos(veh_t0['yaw'])
    front_y = veh_t0['y'] + (length / 2.0) * math.sin(veh_t0['yaw'])
    vec_t0 = dict(
        x=veh_t0['x'], y=veh_t0['y'], yaw=veh_t0['yaw'], v=veh_t0['v'],
        center_to_blocker_m=math.hypot(veh_t0['x'] - x_stop,
                                       veh_t0['y'] - y_stop),
        center_longitudinal_gap_m=x_stop - veh_t0['x'],
        front_to_blocker_center_m=math.hypot(front_x - x_stop,
                                             front_y - y_stop),
        front_to_blocker_surface_m=math.hypot(front_x - x_stop,
                                              front_y - y_stop) -
        blocker_radius)
    # Stop intervals (applied_v < 0.01).
    stopped = [abs(r['v']) < 0.01 for r in rows]
    stop_runs = merge_true(stopped, times, min_gap=0.15, min_len=0.20)
    arrive_t = metrics.get('arrival_time_s')
    stop_records = []
    for a, b in stop_runs:
        stop_records.append(dict(
            start=a, end=b, duration=b - a,
            crosses_t0=bool(a <= t0 <= b),
            initial=bool(a <= 0.06),
            final=bool(arrive_t is not None and a >= arrive_t - 0.5),
            after_t0=bool(a >= t0 - 0.05)))
    interaction_stops = [s for s in stop_records
                         if not s['initial'] and not s['final']]
    longest_stop = max(interaction_stops, key=lambda s: s['duration'],
                       default=None)
    longest_stop_all = max(stop_records, key=lambda s: s['duration'],
                           default=None)
    total_stop_interaction = sum(s['duration'] for s in interaction_stops)
    total_stop_all = sum(s['duration'] for s in stop_records)
    stop_cross_t0 = any(s['crosses_t0'] for s in interaction_stops)
    # Stop recovery to v >= 0.05 (first after interaction stop end).
    stop_recovery = None
    if longest_stop is not None and longest_stop['duration'] >= 0.25:
        for r in rows:
            if r['t'] > longest_stop['end'] and r['v'] >= 0.05:
                stop_recovery = dict(
                    time=r['t'],
                    after_stop_end_s=r['t'] - longest_stop['end'],
                    after_t0_s=r['t'] - t0)
                break
    # Local-route effective detour evaluation.
    replay = json.loads((run_dir / 'replay.json').read_text())
    routes = replay.get('routes', [])
    offset = rows[0]['stamp'] / 1e9 - rows[0]['t'] if rows[0]['stamp'] is not None else t0_goal
    route_entries = []
    for stamp_ns, points in routes:
        t_route = stamp_ns / 1e9 - offset
        info = evaluate_route(points, x_stop, blocker_radius, map_data, chairs,
                              robot)
        info['time'] = t_route
        info['n_points'] = len(points)
        route_entries.append(info)
    route_times = [r['time'] for r in route_entries]
    sample_effective = []
    for row in rows:
        t = row['t']
        idx_r = bisect.bisect_right(route_times, t) - 1
        if idx_r < 0:
            sample_effective.append(False)
        else:
            sample_effective.append(bool(route_entries[idx_r]['effective']))
    eff_intervals = merge_true(sample_effective, times, min_gap=0.20,
                               min_len=0.30)
    selection_time = eff_intervals[0][0] if eff_intervals else None
    pre_selected = (selection_time is not None and
                    selection_time < t0 - 0.05)
    selection_after_t0 = (selection_time is not None and
                          selection_time >= t0 - 0.05)
    effective_route_count = sum(1 for e in route_entries if e['effective'])
    pre_t0_routes = [e for e in route_entries if e['time'] < t0 - 0.05]
    pre_t0_max_lateral = max(
        [abs(e.get('lateral_offset_m') or 0.0) for e in pre_t0_routes],
        default=None)
    route_detail = [dict(
        time=round(e['time'], 3), effective=e['effective'],
        lateral_offset_m=(None if e.get('lateral_offset_m') is None
                          else round(e['lateral_offset_m'], 4)),
        y_at_blocker_x=(None if e.get('y_at_blocker_x') is None
                        else round(e['y_at_blocker_x'], 4)),
        blocker_clearance_m=(None if e.get('blocker_clearance_m') is None
                             else round(e['blocker_clearance_m'], 4)),
        wall_clearance_m=(None if e.get('wall_clearance_m') is None
                          else round(e['wall_clearance_m'], 4)),
        chair_clearance_m=(None if e.get('chair_clearance_m') is None
                           else round(e['chair_clearance_m'], 4)),
        extends_past_blocker=e.get('extends_past_blocker'),
        n_points=e['n_points']) for e in route_entries]
    # Actual execution of the selected effective detour: relative to vehicle
    # state at detour selection, sustained lateral progress >=0.03 m toward the
    # selected side OR heading change >=0.05 rad toward that side.  This avoids
    # treating the small pre-existing lane offset (partial route) as execution.
    exec_intervals = []
    exec_time = None
    detour_side = None
    base = None
    eff_example = next((e for e in route_entries if e['effective']), None)
    if selection_time is not None and eff_example is not None:
        detour_side = 1.0 if (eff_example.get('y_at_blocker_x') or 0.0) >= 0 else -1.0
        base = interp_traj(rows, selection_time)
        flags = []
        for row in rows:
            if row['t'] < selection_time - 1e-9:
                flags.append(False)
            else:
                py = (row['y'] - base['y']) * detour_side
                pw = (row['yaw'] - base['yaw']) * detour_side
                flags.append(py >= 0.03 or pw >= 0.05)
        exec_intervals = merge_true(flags, times, min_gap=0.10, min_len=0.20)
        exec_time = exec_intervals[0][0] if exec_intervals else None
    execution = dict(
        definition=('sustained lateral progress >=0.03 m toward selected detour '
                    'side or heading change >=0.05 rad relative to state at '
                    'effective route selection'),
        detour_side=detour_side,
        base_at_selection=(None if base is None else dict(
            t=base['t'], x=base['x'], y=base['y'], yaw=base['yaw'],
            v=base['v'])),
        execution_time_s=exec_time,
        t0_to_execution_s=(None if exec_time is None else exec_time - t0),
        deviation_intervals=exec_intervals)
    # Passing / bypass outcome.
    max_x = max(r['x'] for r in rows)
    crossing = None
    for a, b in zip(rows, rows[1:]):
        if (a['x'] - x_stop) * (b['x'] - x_stop) <= 0 and \
                abs(b['x'] - a['x']) > 1e-9 and b['t'] >= t0 - 0.05:
            u = (x_stop - a['x']) / (b['x'] - a['x'])
            crossing = dict(time=a['t'] + u * (b['t'] - a['t']),
                            x=x_stop, y=a['y'] + u * (b['y'] - a['y']))
            break
    passed_blocker = bool(crossing is not None and max_x >= x_stop + 0.40)
    # Min clearance to blocker using truth aligned rectangle-circle.
    min_blocker_clear = float('inf')
    min_blocker_t = None
    min_total_clear = float('inf')
    for row in rows:
        bx, by, _, _ = interp_track(track, row['t'])
        c = rect_circle_clearance(row['x'], row['y'], row['yaw'], length,
                                  width, bx, by, blocker_radius)
        if c < min_blocker_clear:
            min_blocker_clear = c
            min_blocker_t = row['t']
        if row['clearance'] < min_total_clear:
            min_total_clear = row['clearance']
    arrived = bool(verification.get('arrived_signal'))
    success = bool(verification.get('success'))
    collisions = verification.get('world', {}).get('collision_count')
    bypass_and_arrived = bool(success and arrived and collisions == 0 and
                              passed_blocker and crossing is not None and
                              abs(crossing['y']) >= 0.36)
    # Diagnostics summary.
    diagnostics = json.loads((run_dir / 'diagnostics.json').read_text())
    states, reasons, strategies, phases = {}, {}, {}, {}
    solved_false = 0
    blocked_frames = 0
    for d in diagnostics:
        st = str(d.get('avoidance_state', '') or '')
        if st:
            states[st] = states.get(st, 0) + 1
        rsn = str(d.get('stop_reason', '') or '')
        if rsn and rsn not in ('clear', '-', 'missing'):
            reasons[rsn] = reasons.get(rsn, 0) + 1
        sg = str(d.get('local_avoidance_strategy', '') or '')
        if sg:
            strategies[sg] = strategies.get(sg, 0) + 1
        ph = str(d.get('motion_phase', '') or '')
        if ph:
            phases[ph] = phases.get(ph, 0) + 1
        if str(d.get('solved', '')).lower() == 'false':
            solved_false += 1
        if str(d.get('local_avoidance_blocked', '')).lower() == 'true':
            blocked_frames += 1
    failure_reasons = []
    if not success:
        failure_reasons.append('user_success_false')
    if not arrived:
        failure_reasons.append('not_arrived')
    if collisions not in (0, 0.0):
        failure_reasons.append('collision_count=%s' % collisions)
    if not bypass_and_arrived:
        failure_reasons.append('bypass_and_arrived_false')
    if selection_time is None:
        failure_reasons.append('no_effective_detour_route_selected')
    if longest_stop is not None and longest_stop['duration'] > 3.0:
        failure_reasons.append('stop_over_3s:%.2f' % longest_stop['duration'])
    if metrics.get('timed_out'):
        failure_reasons.append('timed_out')
    return dict(
        batch=batch, name=run_dir.name, seed=meta.get('seed'),
        raw_dir=str(run_dir), success=success, arrived=arrived,
        passed=verification.get('passed'),
        pipeline_passed=verification.get('pipeline_passed'),
        collision_count=collisions, min_clearance_m=min_total_clear,
        min_clearance_to_blocker_m=min_blocker_clear,
        min_clearance_to_blocker_t=min_blocker_t,
        arrival_time_s=arrive_t, qp_failures=verification.get('qp_failures'),
        deadline_misses_100ms=verification.get('deadline_misses'),
        planner_p99_ms=metrics.get('planner_p99_ms',
                                   verification.get('planner_p95_ms')),
        planner_max_ms=metrics.get('planner_max_ms',
                                   verification.get('planner_max_ms')),
        bag_ok=verification.get('bag_required_ok'),
        t0_keyframe_s=t0_key,
        t0_truth_tail_s=t0_truth_tail,
        t0_last_moving_sample_s=last_moving,
        t0_detect_delta_s=t0_truth_tail - t0_key,
        blocker_truth_stop=truth_stop,
        blocker_truth_stationary_to_end_s=blocker_stationary_end,
        vehicle_at_t0=vec_t0,
        stop_records=stop_records,
        longest_stop_interaction_s=(None if longest_stop is None
                                    else longest_stop['duration']),
        longest_stop_interaction_crosses_t0=stop_cross_t0,
        longest_stop_all_s=(None if longest_stop_all is None
                            else longest_stop_all['duration']),
        total_stop_interaction_s=total_stop_interaction,
        total_stop_all_s=total_stop_all,
        stop_recovery_after_stop=stop_recovery,
        effective_route_intervals=eff_intervals,
        detour_selection_time_s=selection_time,
        detour_selected_pre_t0=bool(pre_selected),
        detour_selected_after_t0=bool(selection_after_t0),
        t0_to_detour_selection_s=(None if selection_time is None
                                  else selection_time - t0),
        effective_route_message_count=effective_route_count,
        route_message_count=len(route_entries),
        pre_t0_route_max_lateral_m=pre_t0_max_lateral,
        route_entries_summary=route_detail,
        route_start_effective=(route_entries[0] if route_entries else None),
        example_effective_route=next(
            (e for e in route_entries if e['effective']), None),
        execution=execution,
        crossing=crossing, passed_blocker=passed_blocker,
        bypass_and_arrived=bypass_and_arrived,
        diagnostic_summary=dict(
            states=states, stop_reasons=reasons, strategies=strategies,
            motion_phases=phases, blocked_frames=blocked_frames,
            solved_false=solved_false),
        failure_reasons=failure_reasons)


def fmt(v, d=3):
    if v is None:
        return 'N/A'
    if isinstance(v, bool):
        return '是' if v else '否'
    if isinstance(v, float):
        return ('%.' + str(d) + 'f') % v
    return str(v)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    runs = args.batch / 'runs'
    results = []
    for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
        if not (run_dir / 'verification.json').is_file():
            continue
        try:
            results.append(analyze_run(run_dir, args.batch.name))
        except Exception as exc:
            results.append(dict(name=run_dir.name, raw_dir=str(run_dir),
                                error='%s: %s' % (type(exc).__name__, exc)))
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / 'block_hold_analysis.json').write_text(
        json.dumps(results, indent=2, ensure_ascii=False) + '\n')
    fields = ['name', 'seed', 'success', 'arrived', 'passed', 'pipeline_passed',
              'collision_count', 'min_clearance_m',
              'min_clearance_to_blocker_m', 'arrival_time_s', 'qp_failures',
              'deadline_misses_100ms', 'planner_max_ms', 'bag_ok',
              't0_keyframe_s', 't0_truth_tail_s', 't0_detect_delta_s',
              'vehicle_at_t0', 'longest_stop_interaction_s',
              'longest_stop_interaction_crosses_t0', 'longest_stop_all_s',
              'total_stop_interaction_s', 'total_stop_all_s',
              'stop_recovery_after_stop', 'detour_selection_time_s',
              'detour_selected_pre_t0', 'detour_selected_after_t0',
              't0_to_detour_selection_s', 'effective_route_intervals',
              'effective_route_message_count', 'route_message_count',
              'pre_t0_route_max_lateral_m', 'route_entries_summary',
              'route_start_effective', 'example_effective_route', 'execution',
              'crossing', 'passed_blocker', 'bypass_and_arrived',
              'diagnostic_summary', 'failure_reasons', 'raw_dir']
    flat = []
    for r in results:
        if 'error' in r:
            flat.append(dict(name=r['name'], raw_dir=r.get('raw_dir'),
                             error=r['error']))
            continue
        row = {}
        for k in fields:
            v = r.get(k)
            if isinstance(v, (dict, list)):
                v = json.dumps(v, ensure_ascii=False)
            row[k] = v
        flat.append(row)
    keys = []
    for row in flat:
        for k in row:
            if k not in keys:
                keys.append(k)
    with (out / 'block_hold_analysis.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(flat)
    lines = ['# BLOCK hold 阶段 1 基线分析（V5S mc012，3 seed）', '',
             '判定：t0 为真值阻挡者停止并持续静止开始（dynamic_obstacles.csv 相对目标生效）；'
             '有效绕行路线须实际局部路线跨越堵点 x、横偏≥0.46 m、对人净余≥0.10 m、'
             '墙/椅余量≥0.08 m、延伸过堵点且持续≥0.30 s（不以 active 代替，'
             '并列出 t0 前非有效部分偏移路线以区分先选/后选）；'
             '停车 |applied_v|<0.01（表内为交互停车，首尾停车见 JSON stop_records）；'
             '执行=相对有效路线选出时刻车态，持续侧向推进≥0.03 m 或航向变化≥0.05 rad '
             '（不把 t0 前已有的小幅车道/部分偏移误算为执行）。', '',
             '| case | seed | 到达无碰撞 | 碰撞 | 最小净距 m | 到人净距 m | 到达 s | t0 真值/key s | t0 车距 前-表面 m | 有效路线选择(t0→s / 先选) | 持续路线区间 | t0前路线最大横偏 m | 执行 t0→s | 最长停车 s(跨t0) | 停车>3s | 停车后恢复 v≥.05 s | 过堵点 y m | 绕过并到达 | QP | >100ms | 失败/异常 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in results:
        if 'error' in r:
            lines.append('| %s | | | | | | | | | | | | | | | | | | | ERROR %s |' % (
                r['name'], r['error']))
            continue
        vt = r['vehicle_at_t0']
        sel = r['t0_to_detour_selection_s']
        sel_txt = 'N/A' if sel is None else '%+.2f s (%s)' % (
            sel, 't0 前先选' if r['detour_selected_pre_t0'] else 't0 后')
        exec_s = r['execution'].get('t0_to_execution_s')
        rec = r.get('stop_recovery_after_stop')
        rec_txt = ('N/A' if not rec else '%.2f (t0后%.2f)' % (
            rec['after_stop_end_s'], rec['after_t0_s']))
        cross = r.get('crossing')
        cells = [
            r['name'], r['seed'], fmt(r['success']), r['collision_count'],
            fmt(r['min_clearance_m']), fmt(r['min_clearance_to_blocker_m']),
            fmt(r['arrival_time_s'], 1),
            '%s/%s' % (fmt(r['t0_truth_tail_s'], 2),
                       fmt(r['t0_keyframe_s'], 2)),
            fmt(vt['front_to_blocker_surface_m'], 2),
            sel_txt, fmt(r['effective_route_intervals']),
            fmt(r.get('pre_t0_route_max_lateral_m'), 3),
            'N/A' if exec_s is None else '%+.2f' % exec_s,
            '%s (%s)' % (fmt(r['longest_stop_interaction_s'], 2),
                         '跨t0' if r['longest_stop_interaction_crosses_t0']
                         else '非跨t0'),
            ('是' if (r['longest_stop_interaction_s'] or 0) > 3.0 else '否'),
            rec_txt,
            'N/A' if not cross else '%.2f' % cross['y'],
            fmt(r['bypass_and_arrived']), r['qp_failures'],
            r['deadline_misses_100ms'],
            '; '.join(r['failure_reasons'])]
        lines.append('| ' + ' | '.join(str(c) for c in cells) + ' |')
    (out / 'block_hold_summary.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'runs', len(results))


if __name__ == '__main__':
    main()
