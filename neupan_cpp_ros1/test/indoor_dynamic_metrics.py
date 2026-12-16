#!/usr/bin/env python3
"""Compute the 2026-12-14 indoor acceptance metrics from real ROS run data.

Definitions used here (also written to the report):
  * collision: true rectangular footprint intersects any obstacle surface
    (true_clearance <= 0) or the simulator latches a collision.
  * success: /neupan_arrive=true within the run and no collision.  This is the
    user's success definition; `passed` additionally requires the configured
    0.10 m hard-stop clearance, zero QP failures and the full ROS pipeline.
  * stop: |applied_v| < 0.01 m/s and |applied_w| < 0.02 rad/s for >=0.4 s.
  * wait: a stop whose interval overlaps truth path occupancy by a moving
    obstacle, a local_avoidance_blocked/waiting diagnostic, or the scenario's
    declared blocked interval.
  * occupancy: a moving disc whose surface is within
    radius + robot_width/2 + 0.10 m of the fixed global path within 3 m ahead
    of the robot's path projection.
  * recovery: from the last truth-occupancy sample to the first later sample
    with applied_v >= 0.05 m/s and |heading - path tangent| <= 10 deg.
    Unrecovered events are reported as null, never filled with zero.
  * unmotivated standstill: >=5 s stopped with QP solved for >=80% of samples
    and not classified as wait.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sys

import yaml

WRAP = lambda a: math.atan2(math.sin(a), math.cos(a))


def fnum(value, default=None):
    try:
        out = float(value)
        return out if math.isfinite(out) else default
    except (TypeError, ValueError):
        return default


def percentile(values, fraction):
    if not values:
        return None
    data = sorted(values)
    return data[min(len(data) - 1, math.ceil(fraction * len(data)) - 1)]


def load_trajectory(path, t0):
    rows = []
    with path.open() as stream:
        for raw in csv.DictReader(stream):
            wall = fnum(raw.get('wall_seconds'))
            if wall is None or wall + 1e-9 < t0:
                continue
            rows.append(dict(
                wall=wall, t=wall - t0,
                x=fnum(raw['x']), y=fnum(raw['y']), yaw=fnum(raw['yaw']),
                v=fnum(raw.get('applied_v'), 0.0), w=fnum(raw.get('applied_w'), 0.0),
                raw_v=fnum(raw.get('raw_v'), 0.0), raw_w=fnum(raw.get('raw_w'), 0.0),
                clearance=fnum(raw.get('true_clearance'), float('inf')),
                arrived=raw.get('arrived') == 'True', collision=raw.get('collision') == 'True',
                solved=raw.get('solved') == 'true', status=raw.get('solver_status'),
                ms=fnum(raw.get('planner_ms')), phase=raw.get('motion_phase', ''),
                stamp=fnum(raw.get('ros_stamp_ns')),
                acceleration=fnum(raw.get('acceleration'), 0.0),
                angular_acceleration=fnum(raw.get('angular_acceleration'), 0.0),
                dt=fnum(raw.get('dt'), 0.02)))
    return rows


def load_movers(path, scenario):
    tracks = {}
    if path.is_file():
        with path.open() as stream:
            for row in csv.DictReader(stream):
                name = row['name']
                tracks.setdefault(name, dict(t=[], x=[], y=[], vx=[], vy=[], radius=0.0))
                item = tracks[name]
                item['t'].append(float(row['time']))
                item['x'].append(float(row['x']))
                item['y'].append(float(row['y']))
                item['vx'].append(float(row['vx']))
                item['vy'].append(float(row['vy']))
                item['radius'] = float(row['radius'])
    specs = {}
    for obj in (scenario.get('dynamic_obstacles') or {}).get('objects', []):
        frames = obj.get('keyframes', [])
        static = bool(frames) and len({(round(k[1], 9), round(k[2], 9)) for k in frames}) == 1
        specs[obj['name']] = dict(radius=float(obj.get('radius', 0.18)), static=static)
    for name, item in tracks.items():
        item['static'] = specs.get(name, {}).get('static', False)
        item['radius'] = specs.get(name, {}).get('radius', item['radius'])
    return tracks


def sample_track(item, t):
    times = item['t']
    if not times:
        return None
    if t <= times[0]:
        i = 0
        u = 0.0
    elif t >= times[-1]:
        i = len(times) - 2 if len(times) > 1 else 0
        u = 1.0 if len(times) > 1 else 0.0
    else:
        i = bisect.bisect_right(times, t) - 1
        span = times[i + 1] - times[i]
        u = (t - times[i]) / span if span > 1e-12 else 0.0
    if len(times) == 1:
        return item['x'][0], item['y'][0]
    return (item['x'][i] + u * (item['x'][i + 1] - item['x'][i]),
            item['y'][i] + u * (item['y'][i + 1] - item['y'][i]))


def densify(points, spacing=0.05):
    out = []
    if not points:
        return out
    out.append(tuple(points[0]))
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        n = max(1, math.ceil(length / spacing))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    cumulative = [0.0]
    for a, b in zip(out, out[1:]):
        cumulative.append(cumulative[-1] + math.dist(a, b))
    return list(zip(out, cumulative))


def path_project(dense, x, y):
    best = (float('inf'), 0.0, (dense[0][0][0], dense[0][0][1]))
    for (px, py), s in dense:
        d = math.hypot(x - px, y - py)
        if d < best[0]:
            best = (d, s, (px, py))
    return best


def path_tangent(dense, s):
    if len(dense) < 2:
        return 0.0
    lo, hi = dense[0], dense[-1]
    i = 0
    while i + 1 < len(dense) and dense[i + 1][1] < s:
        i += 1
    j = min(i + 1, len(dense) - 1)
    a, b = dense[i][0], dense[j][0]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def path_ahead(dense, s0, lookahead):
    return [(p, s) for p, s in dense if s0 - 0.10 <= s <= s0 + lookahead]


def merge_intervals(flags, times, min_gap=0.15):
    intervals = []
    start = None
    last = None
    for flag, t in zip(flags, times):
        if flag:
            if start is None:
                start = t
            last = t
        elif start is not None:
            intervals.append([start, last])
            start, last = None, None
    if start is not None:
        intervals.append([start, last])
    merged = []
    for a, b in intervals:
        if merged and a - merged[-1][1] <= min_gap:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    return merged


def heading_ok(row, dense):
    _, s, _ = path_project(dense, row['x'], row['y'])
    tangent = path_tangent(dense, s)
    return abs(WRAP(row['yaw'] - tangent)) <= math.radians(10.0), WRAP(row['yaw'] - tangent)


def analyze(run):
    out = Path(run)
    world = out / 'world'
    summary = json.loads((world / 'summary.json').read_text())
    scenario = yaml.safe_load((world / 'scenario.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    validation = scenario.get('validation', {})
    goals = summary.get('goals') or []
    goal = goals[0] if goals else {}
    t0 = float(goal.get('wall_seconds', 0.0))
    rows = load_trajectory(world / 'trajectory.csv', t0)
    if not rows:
        raise RuntimeError('no trajectory rows after goal activation')
    times = [r['t'] for r in rows]
    path_points = json.loads((world / 'goal_001_path.json').read_text())
    dense = densify(path_points)
    global_length = dense[-1][1] if dense else 0.0
    tracks = load_movers(world / 'dynamic_obstacles.csv', scenario)
    moving = {n: t for n, t in tracks.items() if not t['static']}
    static = {n: t for n, t in tracks.items() if t['static']}
    robot_width = float(meta.get('robot', {}).get('width', 0.36))
    occupancy_buffer = 0.10
    lookahead = 3.0

    projected = [path_project(dense, r['x'], r['y']) for r in rows]
    occupancy_names = [[] for _ in rows]
    occupancy_flags = []
    for i, row in enumerate(rows):
        s0 = projected[i][1]
        ahead = path_ahead(dense, s0, lookahead)
        names = []
        for name, item in moving.items():
            pos = sample_track(item, row['t'])
            if pos is None:
                continue
            limit = item['radius'] + robot_width / 2.0 + occupancy_buffer
            for (px, py), s in ahead:
                if math.hypot(pos[0] - px, pos[1] - py) <= limit:
                    names.append(name)
                    break
        occupancy_names[i] = names
        occupancy_flags.append(bool(names))
    occupancy_intervals = merge_intervals(occupancy_flags, times, min_gap=0.25)

    # Line-speed stop: the review explicitly requires no angular-velocity
    # condition for the standstill mask.
    stopped_v = [abs(r['v']) < 0.01 for r in rows]
    stop_intervals = merge_intervals(stopped_v, times, min_gap=0.15)
    stop_intervals = [[a, b] for a, b in stop_intervals if b - a >= 0.4]

    arrive_t = float(goal.get('arrived_wall_seconds', 0.0)) - t0 if goal.get('status') == 'arrived' else None
    diagnostics = json.loads((out / 'diagnostics.json').read_text())
    # dynamic_obstacles.csv time starts at goal activation; trajectory t is
    # wall_seconds - goal.wall_seconds.  Diagnostics carry absolute ROS time;
    # align them through the first trajectory ROS stamp.
    if rows and rows[0]['stamp'] is not None:
        diag_time = [float(d['time']) - rows[0]['stamp'] / 1e9 + rows[0]['t']
                     for d in diagnostics]
    else:
        diag_time = [float(d['time']) - t0 for d in diagnostics]
    diag_pairs = sorted(zip(diag_time, diagnostics), key=lambda item: item[0])
    diag_ts = [x[0] for x in diag_pairs]

    def diag_at(t, tolerance=0.25):
        if not diag_ts:
            return None
        i = bisect.bisect_left(diag_ts, t)
        choices = []
        if i < len(diag_ts):
            choices.append(diag_pairs[i])
        if i > 0:
            choices.append(diag_pairs[i - 1])
        best = min(choices, key=lambda item: abs(item[0] - t))
        return best[1] if abs(best[0] - t) <= tolerance else None

    blocked_interval = validation.get('blocked_interval')
    wait_flags, wait_sources = [], []
    for i, row in enumerate(rows):
        source = []
        if occupancy_flags[i]:
            source.append('truth_occupancy')
        if blocked_interval and blocked_interval[0] <= row['t'] <= blocked_interval[1]:
            source.append('declared_interval')
        diag = diag_at(row['t'])
        if diag:
            if diag.get('local_avoidance_blocked') == 'true':
                source.append('local_avoidance_blocked')
            if diag.get('avoidance_state') in ('waiting', 'recovering'):
                source.append('avoidance_state')
            reason = str(diag.get('stop_reason', '')).lower()
            if 'wait' in reason:
                source.append('stop_reason')
        if row['phase'] in ('local_avoidance_waiting', 'proximity_stop_wait',
                            'local_avoidance_recovering'):
            source.append('motion_phase')
        wait_flags.append(bool(source))
        wait_sources.append(source)
    # Waiting time is time actually stopped while a wait source is active.
    # Truth path occupancy alone can last tens of seconds while the robot is
    # still driving towards it, so it must not be reported as waiting.
    wait_context_intervals = merge_intervals(wait_flags, times, min_gap=0.2)
    wait_stopped_flags = [wait_flags[i] and stopped_v[i]
                          for i in range(len(rows))]
    wait_intervals = merge_intervals(wait_stopped_flags, times, min_gap=0.2)
    wait_total = sum(b - a for a, b in wait_intervals)
    wait_max = max([b - a for a, b in wait_intervals], default=0.0)
    wait_context_total = sum(b - a for a, b in wait_context_intervals)
    wait_context_max = max([b - a for a, b in wait_context_intervals], default=0.0)
    wait_stop_count = sum(
        1 for a, b in stop_intervals
        if any(a - 0.1 <= r['t'] <= b + 0.1 and wait_flags[i]
               for i, r in enumerate(rows)))

    # Per-time unmotivated standstill mask: not waiting, QP solved, line speed
    # below 0.01 m/s, for >=5 s.  A declared dwell cannot exempt other times.
    unmotivated_mask = []
    for i, row in enumerate(rows):
        if arrive_t is not None and row['t'] >= arrive_t - 0.3:
            unmotivated_mask.append(False)
        else:
            unmotivated_mask.append(bool(row['solved'] and abs(row['v']) < 0.01
                                         and not wait_flags[i]))
    unmotivated = [[a, b, b - a] for a, b in
                   merge_intervals(unmotivated_mask, times, min_gap=0.1) if b - a >= 5.0]

    # Post-clear stalls are measured from truth occupancy end only.  Controller
    # waiting after truth clear is deliberately included, not exempted.
    post_clear = []
    for start, end in occupancy_intervals:
        resume_t = None
        for row in rows:
            if row['t'] >= end - 1e-9 and row['v'] >= 0.05:
                resume_t = row['t']
                break
        stop_s = (resume_t - end) if resume_t is not None else (times[-1] - end)
        post_clear.append(dict(clear_t=end, resume_t=resume_t,
                               stop_s=max(0.0, stop_s), ge5=stop_s >= 5.0,
                               open_at_end=resume_t is None))

    # Every truth occupancy interval is listed.  Stopped events drive the
    # recovery P90/max; no-stop and open-at-end events are kept separately.
    recovery_events = []
    for start, end in occupancy_intervals:
        inside = [r for r in rows if start <= r['t'] <= end]
        stop_runs = merge_intervals([abs(r['v']) < 0.01 for r in inside],
                                    [r['t'] for r in inside], min_gap=0.15)
        had_stop = any(b - a >= 0.2 for a, b in stop_runs)
        stop_duration = max([b - a for a, b in stop_runs], default=0.0)
        names = sorted({n for i, r in enumerate(rows) if start <= r['t'] <= end
                        for n in occupancy_names[i]})
        open_at_end = end >= times[-1] - 0.2
        rec = None
        heading_at = None
        for row in rows:
            if row['t'] < end - 1e-9:
                continue
            ok, herr = heading_ok(row, dense)
            if row['v'] >= 0.05 and ok:
                rec = row['t'] - end
                heading_at = herr
                break
        recovery_events.append(dict(start=start, end=end, names=names,
                                    had_stop=had_stop,
                                    stop_duration=stop_duration,
                                    open_at_end=open_at_end,
                                    recovery_s=rec, recovered=rec is not None,
                                    heading_error_deg=None if heading_at is None else
                                    math.degrees(heading_at)))

    recovery_values = [e['recovery_s'] for e in recovery_events
                       if e['had_stop'] and e['recovery_s'] is not None]
    recovery_values_all = [e['recovery_s'] for e in recovery_events
                           if e['recovery_s'] is not None]

    # Interaction: first time a moving obstacle comes within 1.2 m of the robot
    # centre.  It must still be ahead of the robot's path projection.
    first_near = None
    min_dyn = None
    for i, row in enumerate(rows):
        s0 = projected[i][1]
        for name, item in moving.items():
            pos = sample_track(item, row['t'])
            if pos is None:
                continue
            d = math.hypot(pos[0] - row['x'], pos[1] - row['y'])
            if min_dyn is None or d < min_dyn['distance_m']:
                s_obs = path_project(dense, pos[0], pos[1])[1]
                min_dyn = dict(name=name, distance_m=d, time_s=row['t'],
                               ahead_m=s_obs - s0)
            if first_near is None and d < 1.2:
                s_obs = path_project(dense, pos[0], pos[1])[1]
                first_near = dict(name=name, time_s=row['t'], distance_m=d,
                                  ahead_m=s_obs - s0, before_pass=s_obs - s0 >= -0.1)
    peaks = {}
    for name, item in tracks.items():
        peak = max((math.hypot(vx, vy) for vx, vy in zip(item['vx'], item['vy'])), default=0.0)
        disp = max((math.hypot(x - item['x'][0], y - item['y'][0])
                    for x, y in zip(item['x'], item['y'])), default=0.0)
        peaks[name] = dict(observed_peak_mps=peak, displacement_m=disp,
                           static=item['static'],
                           sampled_messages=len(item['t']))

    actual_length = sum(math.dist((a['x'], a['y']), (b['x'], b['y']))
                        for a, b in zip(rows, rows[1:]))
    cross = [math.hypot(r['x'] - projected[i][2][0], r['y'] - projected[i][2][1])
             for i, r in enumerate(rows)]
    heading_errors = [math.degrees(heading_ok(r, dense)[1]) for r in rows]
    sign_runs, last_sign = [], 0
    for r in rows:
        if abs(r['w']) < 0.05:
            continue
        sign = 1 if r['w'] > 0 else -1
        if last_sign and sign != last_sign:
            sign_runs.append(r['t'])
        last_sign = sign
    heading_sign_changes, last_h = 0, 0
    for err in heading_errors:
        if abs(err) < math.radians(5.0):
            continue
        sign = 1 if err > 0 else -1
        if last_h and sign != last_h:
            heading_sign_changes += 1
        last_h = sign
    jerk_lin = jerk_ang = 0.0
    jerk_lin_spikes = jerk_ang_spikes = 0
    for prev, row in zip(rows, rows[1:]):
        dt = max(1e-6, row['t'] - prev['t'])
        jl = abs(row['acceleration'] - prev['acceleration']) / dt
        ja = abs(row['angular_acceleration'] - prev['angular_acceleration']) / dt
        jerk_lin, jerk_ang = max(jerk_lin, jl), max(jerk_ang, ja)
        jerk_lin_spikes += jl > 0.6 * 1.05
        jerk_ang_spikes += ja > 1.5 * 1.05

    solved_ms = [d['planner_ms'] for d in diagnostics if d.get('solved') == 'true']
    solved_ms = [float(x) for x in solved_ms if fnum(x) is not None]
    qp_failures = sum(1 for d in diagnostics
                      if d.get('solved') != 'true' and d.get('solver_status') != '-1')
    deadline_misses = sum(ms > 100.0 for ms in solved_ms)

    gap = meta.get('gap_m')
    gap_station = meta.get('gap_station_x')
    gap_band = [r for r in rows if gap is not None and gap_station is not None and
                abs(r['x'] - gap_station) <= 0.10]
    gap_inside = min((abs(r['y'] - meta.get('gap_centre_y', 0.0)) for r in gap_band),
                     default=None)
    gap_min_clearance = min((r['clearance'] for r in gap_band), default=None)
    crossed = bool(rows and min(r['x'] for r in rows) < gap_station < max(r['x'] for r in rows)) \
        if gap_station is not None else None
    gap_pass = None
    if gap is not None:
        gap_pass = bool(crossed and gap_band and gap_inside is not None and
                        gap_inside <= gap / 2.0 - 0.01 and gap_min_clearance is not None and
                        gap_min_clearance > 0.0)

    traj_min = min((r['clearance'] for r in rows), default=None)
    summary_min = summary.get('min_true_clearance')
    candidates = [x for x in (traj_min, summary_min) if x is not None]
    min_clearance = min(candidates) if candidates else None
    collision = bool(summary.get('collision_count', 0) or
                     (min_clearance is not None and min_clearance <= 0.0))
    high_risk = bool(min_clearance is not None and 0.0 < min_clearance < 0.03)
    arrived = bool(summary.get('arrived'))
    arrive_signal = arrived
    run_cap = float(validation.get('seconds', 135.0))
    duration = times[-1] if times else 0.0
    timed_out = bool(not arrived and duration >= run_cap - 1.0)
    success = bool(arrive_signal and arrived and not collision and not timed_out)
    speed_label = meta.get('speed_label_mps')
    moving_peaks = [p['observed_peak_mps'] for p in peaks.values() if not p['static']]
    interaction = first_near is not None
    before_pass = bool(interaction and first_near['before_pass'])
    jerk_nonzero_rows = sum(
        1 for r in rows if abs(r['acceleration']) > 1e-9 or
        abs(r['angular_acceleration']) > 1e-9)
    result = dict(
        name=meta.get('name', out.name), group=meta.get('group'), kind=meta.get('kind'),
        seed=meta.get('seed', summary.get('dynamic_seed')), profile=meta.get('profile'),
        success=success, passed=None, collision=collision, high_risk=high_risk,
        arrived=arrived, arrive_signal=arrive_signal, timed_out=timed_out,
        run_cap_s=run_cap,
        arrival_time_s=None if arrive_t is None else max(0.0, arrive_t),
        min_clearance_m=min_clearance,
        trajectory_min_clearance_m=traj_min,
        summary_min_clearance_m=summary_min,
        final_goal_error_m=goal.get('goal_error'),
        duration_s=duration,
        path_length_m=actual_length, global_path_length_m=global_length,
        path_length_ratio=None if global_length <= 1e-9 else actual_length / global_length,
        max_cross_track_m=max(cross, default=None),
        max_heading_error_deg=max((abs(x) for x in heading_errors), default=None),
        stop_count=len(stop_intervals), stop_intervals=stop_intervals,
        stopped_total_s=sum(b - a for a, b in stop_intervals),
        wait_count=len(wait_intervals), wait_stop_count=wait_stop_count,
        wait_total_s=wait_total, wait_max_s=wait_max,
        wait_intervals=wait_intervals,
        wait_context_total_s=wait_context_total,
        wait_context_max_s=wait_context_max,
        path_occupied_total_s=sum(b - a for a, b in occupancy_intervals),
        path_occupied_max_s=max([b - a for a, b in occupancy_intervals],
                                default=0.0),
        unmotivated_standstills=unmotivated,
        unmotivated_max_s=max([x[2] for x in unmotivated], default=0.0),
        post_clear_stalls=post_clear,
        post_clear_max_s=max([x['stop_s'] for x in post_clear], default=0.0),
        post_clear_ge5_count=sum(x['ge5'] for x in post_clear),
        recovery_events=recovery_events,
        recovery_count=len(recovery_events),
        recovery_stopped_count=len(recovery_values),
        recovery_no_stop_count=sum(not e['had_stop'] for e in recovery_events),
        recovery_open_at_end_count=sum(e['open_at_end'] for e in recovery_events),
        recovery_p90_s=percentile(recovery_values, .90),
        recovery_p90_all_s=percentile(recovery_values_all, .90),
        recovery_max_s=max(recovery_values, default=None),
        recovery_max_all_s=max(recovery_values_all, default=None),
        unrecovered_count=sum(not e['recovered'] for e in recovery_events),
        recovery_over_2s=sum(v > 2.0 for v in recovery_values),
        recovery_over_4s=sum(v > 4.0 for v in recovery_values),
        dynamic_interaction=interaction,
        interaction_before_pass=before_pass,
        first_near=first_near, min_dynamic_distance=min_dyn,
        dynamic_peaks=peaks, speed_label_mps=speed_label,
        observed_peak_mps=max(moving_peaks, default=None),
        peak_ratio=None if not moving_peaks or not speed_label else
        max(moving_peaks) / speed_label,
        gap_m=gap, gap_station_x=gap_station, gap_pass=gap_pass,
        gap_min_clearance_m=gap_min_clearance, gap_inside_half_width_m=gap_inside,
        planner_p95_ms=percentile(solved_ms, .95),
        planner_p99_ms=percentile(solved_ms, .99),
        planner_max_ms=max(solved_ms, default=None),
        planner_mean_ms=sum(solved_ms) / len(solved_ms) if solved_ms else None,
        planner_samples=len(solved_ms), deadline_misses_100ms=deadline_misses,
        qp_failures=qp_failures,
        angular_reversals=len(sign_runs), heading_sign_changes_5deg=heading_sign_changes,
        max_linear_acceleration=max((r['acceleration'] for r in rows), default=None),
        max_angular_acceleration=max((r['angular_acceleration'] for r in rows), default=None),
        jerk_nonzero_rows=jerk_nonzero_rows,
        max_linear_jerk=jerk_lin, max_angular_jerk=jerk_ang,
        linear_jerk_spikes=jerk_lin_spikes, angular_jerk_spikes=jerk_ang_spikes,
    )
    verification_path = out / 'verification.json'
    if verification_path.is_file():
        verification = json.loads(verification_path.read_text())
        result['passed'] = verification.get('passed')
        result['pipeline_passed'] = verification.get('pipeline_passed')
        result['profile'] = verification.get('profile')
        result['node_sha256'] = verification.get('node_sha256')
        result['tf_checks'] = verification.get('tf_checks')
        result['bag'] = verification.get('bag')
        result['arrive_signal'] = bool(verification.get('arrived_signal', arrived))
        result['success'] = bool(result['arrive_signal'] and arrived and not collision
                                 and not timed_out)
    (out / 'metrics.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, help='one completed run directory')
    parser.add_argument('--root', type=Path, help='directory containing completed runs')
    parser.add_argument('--output', type=Path, help='aggregate json')
    args = parser.parse_args()
    if args.run:
        print(json.dumps(analyze(args.run.resolve()), indent=2, ensure_ascii=False))
        return 0
    if not args.root:
        parser.error('give --run or --root')
    runs = sorted(p for p in args.root.resolve().rglob('verification.json')
                  if (p.parent / 'world/summary.json').is_file())
    results, errors = [], []
    for verification in runs:
        try:
            results.append(analyze(verification.parent))
        except Exception as exc:  # keep every failure as evidence
            errors.append(dict(run=str(verification.parent), error='%s: %s' %
                               (type(exc).__name__, exc)))
    results.sort(key=lambda r: (str(r.get('group')), str(r.get('kind')), r.get('name') or ''))
    output = args.output or (args.root / 'matrix_metrics.json')
    recovery_events = [event for result in results
                       for event in result.get('recovery_events', [])]
    recovery = [event['recovery_s'] for event in recovery_events
                if event.get('had_stop') and event.get('recovery_s') is not None]
    recovery_all = [event['recovery_s'] for event in recovery_events
                    if event.get('recovery_s') is not None]
    summary = dict(
        runs=len(results), errors=len(errors),
        success=sum(bool(r.get('success')) for r in results),
        passed=sum(bool(r.get('passed')) for r in results),
        collisions=sum(bool(r.get('collision')) for r in results),
        high_risk=sum(bool(r.get('high_risk')) for r in results),
        timed_out=sum(bool(r.get('timed_out')) for r in results),
        unrecovered_events=sum(int(r.get('unrecovered_count') or 0) for r in results),
        unmotivated_cases=sum(bool(r.get('unmotivated_standstills')) for r in results),
        post_clear_ge5_cases=sum(int(r.get('post_clear_ge5_count') or 0) for r in results),
        recovery_events=sum(int(r.get('recovery_stopped_count') or 0) for r in results),
        recovery_open_at_end_events=sum(
            bool(event.get('open_at_end')) for event in recovery_events),
        recovery_no_recovery_events=sum(
            (not event.get('recovered')) for event in recovery_events),
        post_clear_no_start_events=sum(
            1 for result in results for item in result.get('post_clear_stalls', [])
            if item.get('resume_t') is None),
        recovery_p90_s=percentile(recovery, .90),
        recovery_max_s=max(recovery, default=None),
        recovery_p90_all_s=percentile(recovery_all, .90),
        qp_failures=sum(int(r.get('qp_failures') or 0) for r in results),
        deadline_misses_100ms=sum(int(r.get('deadline_misses_100ms') or 0)
                                  for r in results),
        max_planner_p99_ms=max((r.get('planner_p99_ms') or 0) for r in results),
        max_planner_max_ms=max((r.get('planner_max_ms') or 0) for r in results),
    )
    output.write_text(json.dumps(dict(summary=summary, runs=results, errors=errors),
                                 indent=2, ensure_ascii=False) + '\n')
    with (output.with_suffix('.csv')).open('w', newline='') as stream:
        fields = ['name', 'group', 'kind', 'seed', 'profile', 'success', 'passed',
                  'collision', 'high_risk', 'arrived', 'arrive_signal', 'timed_out',
                  'arrival_time_s', 'min_clearance_m', 'path_length_ratio',
                  'max_cross_track_m', 'stop_count', 'wait_count', 'wait_total_s',
                  'wait_max_s', 'wait_context_total_s', 'wait_context_max_s',
                  'path_occupied_total_s', 'path_occupied_max_s',
                  'recovery_count', 'recovery_stopped_count',
                  'recovery_p90_s', 'recovery_max_s', 'recovery_open_at_end_count',
                  'unrecovered_count', 'post_clear_max_s', 'unmotivated_max_s',
                  'dynamic_interaction', 'interaction_before_pass',
                  'observed_peak_mps', 'peak_ratio', 'gap_m', 'gap_pass',
                  'gap_min_clearance_m', 'planner_p99_ms', 'planner_max_ms',
                  'qp_failures', 'deadline_misses_100ms']
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(results)
    print('ANALYZED', len(results), 'runs, errors', len(errors), '->', output)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
