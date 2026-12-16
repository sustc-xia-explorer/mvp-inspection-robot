#!/usr/bin/env python3
"""Opposing-scene analysis (old V5S vs OPP-A / OPP-B) under one strict rule.

Main interval = first applied_v >= 0.10 to last applied_v >= 0.10 before
arrival, inclusive of every intermediate sample (no dropping waits/brakes).
Start and end segments are reported separately.  Reports raw/applied minima,
<0.10 time/points, <0.01 stop intervals, diagnostics reasons, clearances,
arrival/collision, QP, planner P99/max, stalls, path offsets, encounter
pose/speed, true opposing encounter evidence, TF/bag.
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

THRESH = 0.10
STOP = 0.01


def mask_time(t, mask):
    if len(t) < 2:
        return 0.0
    dt = np.diff(t)
    return float(np.sum(dt[mask[:-1] & mask[1:]]))


def intervals_from_mask(mask, t, min_gap=0.10, min_len=0.0):
    out, start, last = [], None, None
    for flag, time in zip(mask, t):
        if flag:
            if start is None:
                start = time
            last = time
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


def max_cont(mask, t):
    return max([b - a for a, b in intervals_from_mask(mask, t)], default=0.0)


def rect_circle_clearance(vx, vy, yaw, length, width, px, py, radius):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - vx, py - vy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = abs(lx) - length / 2.0
    qy = abs(ly) - width / 2.0
    return (math.hypot(max(qx, 0.0), max(qy, 0.0)) +
            min(max(qx, qy), 0.0) - radius)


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
                v=a['v'] + u * (b['v'] - a['v']),
                raw_v=a['raw_v'] + u * (b['raw_v'] - a['raw_v']))


def interp_track(track, t):
    ts = track['t']
    if t <= ts[0]:
        return (track['x'][0], track['y'][0], track['vx'][0], track['vy'][0])
    if t >= ts[-1]:
        return (track['x'][-1], track['y'][-1], track['vx'][-1],
                track['vy'][-1])
    i = bisect.bisect_right(ts, t) - 1
    u = (t - ts[i]) / max(ts[i + 1] - ts[i], 1e-9)
    return (track['x'][i] + u * (track['x'][i + 1] - track['x'][i]),
            track['y'][i] + u * (track['y'][i + 1] - track['y'][i]),
            track['vx'][i] + u * (track['vx'][i + 1] - track['vx'][i]),
            track['vy'][i] + u * (track['vy'][i + 1] - track['vy'][i]))


def analyze_run(run_dir, label):
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    robot = meta.get('robot', {})
    length = float(robot.get('length', 0.495))
    width = float(robot.get('width', 0.36))
    verification = json.loads((run_dir / 'verification.json').read_text())
    metrics_path = run_dir / 'metrics.json'
    metrics = json.loads(metrics_path.read_text()) if metrics_path.is_file() else {}
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    goal = summary['goals'][0]
    t0_goal = float(goal['wall_seconds'])
    rows = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0_goal)
    if not rows:
        raise RuntimeError('no trajectory rows')
    arrival = metrics.get('arrival_time_s')
    if arrival is None and goal.get('status') == 'arrived':
        arrival = float(goal.get('arrived_wall_seconds', 0.0)) - t0_goal
    t = np.array([r['t'] for r in rows])
    raw = np.array([r['raw_v'] for r in rows])
    app = np.array([r['v'] for r in rows])
    # Main interval: first >=0.10 to last >=0.10 before arrival, inclusive.
    before_arr = [i for i, r in enumerate(rows)
                  if arrival is None or r['t'] <= arrival + 1e-6]
    above = [i for i in before_arr if app[i] >= THRESH - 1e-9]
    if above:
        i_first, i_last = above[0], above[-1]
        main_mask = np.zeros(len(rows), dtype=bool)
        main_mask[i_first:i_last + 1] = True
        main_start, main_end = float(t[i_first]), float(t[i_last])
    else:
        i_first = i_last = None
        main_mask = np.zeros(len(rows), dtype=bool)
        main_start = main_end = None
    main_raw_min = float(np.min(raw[main_mask])) if above else None
    main_app_min = float(np.min(app[main_mask])) if above else None
    main_raw_mean = float(np.mean(raw[main_mask])) if above else None
    main_app_mean = float(np.mean(app[main_mask])) if above else None
    below_app = main_mask & (app < THRESH - 1e-9)
    below_raw = main_mask & (raw < THRESH - 1e-9)
    below010_app = main_mask & (app < STOP)
    stop_runs = intervals_from_mask(below010_app, t, min_gap=0.15, min_len=0.05) \
        if above else []
    stop_count = len(stop_runs)
    stop_total = sum(b - a for a, b in stop_runs)
    stop_longest = max([b - a for a, b in stop_runs], default=0.0)
    # Low-speed (<0.10) intervals in main, with diagnostics reasons.
    low_runs = intervals_from_mask(below_app, t, min_gap=0.10, min_len=0.05) \
        if above else []
    diagnostics = json.loads((run_dir / 'diagnostics.json').read_text())
    if rows[0]['stamp'] is not None:
        offset = rows[0]['stamp'] / 1e9 - rows[0]['t']
        diag_t = [float(d.get('time', 0.0)) - offset for d in diagnostics]
    else:
        diag_t = [float(d.get('time', 0.0)) for d in diagnostics]
    diag_pairs = sorted(zip(diag_t, diagnostics), key=lambda x: x[0])

    def diag_range(a, b):
        return [d for dt, d in diag_pairs if a - 0.15 <= dt <= b + 0.15]

    def reason_counts(a, b):
        out = dict(motion_phase={}, avoidance_state={}, strategy={},
                   stop_reason={}, local_avoidance_reason={},
                   blocked_frames=0, solved_false=0)
        for d in diag_range(a, b):
            for src, key in ((d, 'motion_phase'), (d, 'avoidance_state'),
                             (d, 'local_avoidance_strategy'),
                             (d, 'stop_reason'), (d, 'local_avoidance_reason')):
                v = str(src.get(key, '') or '')
                if v and v not in ('clear', '-', 'missing'):
                    key2 = 'strategy' if key == 'local_avoidance_strategy' else key
                    out[key2][v] = out[key2].get(v, 0) + 1
            if str(d.get('local_avoidance_blocked', '')).lower() == 'true':
                out['blocked_frames'] += 1
            if str(d.get('solved', '')).lower() == 'false':
                out['solved_false'] += 1
        return out

    low_events = []
    for a, b in low_runs:
        if a == main_start and b == main_end and not below_app.any():
            continue
        mask = (t >= a - 1e-9) & (t <= b + 1e-9)
        if a == b and not np.any(below_app & mask):
            # single-point low sample: check if point itself below
            idx = np.where((t >= a - 1e-9) & (t <= b + 1e-9))[0]
            if len(idx) == 0 or not np.any(below_app[idx]):
                continue
        entry = dict(start=round(float(a), 3), end=round(float(b), 3),
                     duration_s=round(float(b - a), 3),
                     applied_min=round(float(np.min(app[mask])), 5)
                     if np.any(mask) else None,
                     applied_mean=round(float(np.mean(app[mask])), 5)
                     if np.any(mask) else None,
                     raw_min=round(float(np.min(raw[mask])), 5)
                     if np.any(mask) else None,
                     stop=bool(b - a >= 0.05 and
                               float(np.max(app[mask])) < STOP + 1e-9)
                     if np.any(mask) else False,
                     reasons=reason_counts(a, b))
        low_events.append(entry)
    # Start / end segments separately.
    if above:
        start_mask = np.zeros(len(rows), dtype=bool)
        start_mask[:i_first + 1] = True
        end_mask = np.zeros(len(rows), dtype=bool)
        end_mask[i_last:] = True
        first_move = next((r['t'] for r in rows if r['v'] > STOP), None)
        start_info = dict(
            end_s=round(float(t[i_first]), 3),
            initial_standstill_s=round(float(first_move or 0.0), 3),
            applied_min=round(float(np.min(app[start_mask])), 5),
            raw_min=round(float(np.min(raw[start_mask])), 5),
            below_010_s=round(mask_time(t, start_mask & (app < THRESH - 1e-9)), 3),
            below_010_count=int(np.sum(start_mask & (app < THRESH - 1e-9))))
        end_info = dict(
            start_s=round(float(t[i_last]), 3),
            end_s=round(float(t[-1]), 3),
            duration_s=round(float(t[-1] - t[i_last]), 3),
            applied_min=round(float(np.min(app[end_mask])), 5),
            raw_min=round(float(np.min(raw[end_mask])), 5),
            below_010_s=round(mask_time(t, end_mask & (app < THRESH - 1e-9)), 3),
            below_010_count=int(np.sum(end_mask & (app < THRESH - 1e-9))),
            final_stop_s=round(max_cont(end_mask & (app < STOP), t), 3))
    else:
        start_info = end_info = None
    # Truth track for oncoming moving object (non-static).
    tracks = {}
    with (run_dir / 'world/dynamic_obstacles.csv').open() as stream:
        for row in csv.DictReader(stream):
            item = tracks.setdefault(row['name'], dict(
                t=[], x=[], y=[], vx=[], vy=[], radius=float(row['radius'])))
            item['t'].append(float(row['time']))
            item['x'].append(float(row['x']))
            item['y'].append(float(row['y']))
            item['vx'].append(float(row['vx']))
            item['vy'].append(float(row['vy']))
    oncoming_name = None
    for name, tr in tracks.items():
        if len({(round(x, 3), round(y, 3)) for x, y in zip(tr['x'], tr['y'])}) > 1:
            oncoming_name = name
            break
    if oncoming_name is None:
        oncoming_name = 'oncoming' if 'oncoming' in tracks else None
    oncoming = tracks.get(oncoming_name) if oncoming_name else None
    # Clearance to oncoming and encounter metrics.
    min_to_oncoming = float('inf')
    min_to_oncoming_t = None
    min_total_clear = None
    closest = None
    if oncoming is not None:
        rad = oncoming['radius']
        min_total_clear = float('inf')
        closest_d = float('inf')
        for row in rows:
            ox, oy, ovx, ovy = interp_track(oncoming, row['t'])
            c = rect_circle_clearance(row['x'], row['y'], row['yaw'], length,
                                      width, ox, oy, rad)
            if c < min_to_oncoming:
                min_to_oncoming = c
                min_to_oncoming_t = row['t']
            d = math.hypot(row['x'] - ox, row['y'] - oy)
            if d < closest_d:
                closest_d = d
                vt = interp_traj(rows, row['t'])
                closest = dict(
                    time_s=round(row['t'], 3),
                    vehicle=dict(x=round(vt['x'], 4), y=round(vt['y'], 4),
                                 yaw=round(vt['yaw'], 4),
                                 applied_v=round(vt['v'], 4),
                                 raw_v=round(vt['raw_v'], 4)),
                    oncoming=dict(x=round(ox, 4), y=round(oy, 4),
                                  vx=round(ovx, 4), vy=round(ovy, 4),
                                  speed=round(math.hypot(ovx, ovy), 4)),
                    center_distance_m=round(d, 4),
                    rectangle_circle_clearance_m=round(c, 4))
            if row['clearance'] < min_total_clear:
                min_total_clear = row['clearance']
        # True opposing check using truth movement.
        on_x0, on_x1 = oncoming['x'][0], oncoming['x'][-1]
        on_moved_neg = on_x1 < on_x0 - 0.5
        veh_moved_pos = max(r['x'] for r in rows) - min(r['x'] for r in rows) > 1.0
        true_encounter = bool(on_moved_neg and veh_moved_pos and closest and
                              closest['center_distance_m'] <= 1.5)
        oncoming_info = dict(
            name=oncoming_name, start_x=round(on_x0, 3),
            end_x=round(on_x1, 3), moved_negative_x=on_moved_neg,
            vehicle_moved_positive_x=veh_moved_pos,
            closest=closest,
            observed_peak_mps=metrics.get('observed_peak_mps'),
            dynamic_interaction=metrics.get('dynamic_interaction'),
            interaction_before_pass=metrics.get('interaction_before_pass'),
            true_opposing_encounter=true_encounter)
    else:
        oncoming_info = None
    if min_total_clear is None:
        min_total_clear = metrics.get('min_clearance_m',
                                      verification.get('world', {}).get(
                                          'min_true_clearance'))
    tf = verification.get('tf_checks') or {}
    bag = verification.get('bag') or {}
    topics = bag.get('topics') or {}
    required_topics = ['/neupan_dynamic_sim/scan',
                       '/neupan_dynamic_sim/obstacle_cloud',
                       '/neupan_dynamic_sim/confirmed_obstacles',
                       '/neupan_dynamic_sim/diagnostics',
                       '/neupan_dynamic_sim/cmd_vel',
                       '/neupan_dynamic_sim/applied_cmd_vel',
                       '/neupan_dynamic_sim/local_route',
                       '/neupan_dynamic_sim/neupan_plan',
                       '/neupan_dynamic_sim/initial_path',
                       '/neupan_dynamic_sim/vehicle',
                       '/neupan_dynamic_sim/footprint',
                       '/neupan_dynamic_sim/avoidance_status',
                       '/neupan_dynamic_sim/dynamic_prediction', '/tf']
    missing_topics = [x for x in required_topics
                      if (topics.get(x) or {}).get('messages', 0) <= 0]
    success = bool(verification.get('success'))
    arrived = bool(verification.get('arrived_signal'))
    collisions = verification.get('world', {}).get('collision_count')
    qp = verification.get('qp_failures')
    minc = metrics.get('min_clearance_m', min_total_clear)
    feedback_ge_010 = bool(main_app_min is not None and
                           main_app_min >= THRESH - 1e-9)
    no_stop_main = bool(stop_count == 0)
    arrival_no_collision = bool(success and arrived and collisions == 0)
    clearance_ge_010 = bool(minc is not None and minc >= THRESH - 1e-9)
    raw_ge_010 = bool(main_raw_min is not None and
                      main_raw_min >= THRESH - 1e-9)
    unmot = metrics.get('unmotivated_standstills') or []
    unmot_max = max([x[2] for x in unmot], default=0.0)
    pass_a = bool(feedback_ge_010 and arrival_no_collision and clearance_ge_010)
    failure_notes = []
    if not feedback_ge_010:
        failure_notes.append('main_feedback_below_0.10')
    if stop_count > 0:
        failure_notes.append('stops_in_main:%d' % stop_count)
    if not arrival_no_collision:
        failure_notes.append('not_arrived_or_collision')
    if not clearance_ge_010:
        failure_notes.append('min_clearance_lt_0.10')
    if not raw_ge_010:
        failure_notes.append('main_raw_below_0.10')
    if qp not in (0, 0.0):
        failure_notes.append('qp_failures=%s' % qp)
    if unmot:
        failure_notes.append('unmotivated_stall:%.2fs' % unmot_max)
    return dict(
        version=label, name=run_dir.name, group=meta.get('group'),
        kind=meta.get('kind'), seed=meta.get('seed'),
        speed_label_mps=meta.get('speed_label_mps'),
        pass_a=pass_a, feedback_ge_010_main=feedback_ge_010,
        raw_ge_010_main=raw_ge_010, no_stop_main=no_stop_main,
        arrival_no_collision=arrival_no_collision,
        clearance_ge_010=clearance_ge_010,
        success=success, arrived=arrived, passed=verification.get('passed'),
        pipeline_passed=verification.get('pipeline_passed'),
        collision_count=collisions,
        min_clearance_m=minc,
        min_clearance_to_oncoming_m=min_to_oncoming
        if math.isfinite(min_to_oncoming) else None,
        min_clearance_to_oncoming_t=min_to_oncoming_t,
        arrival_time_s=arrival,
        main_start_s=main_start, main_end_s=main_end,
        main_duration_s=(None if main_start is None else main_end - main_start),
        main_raw_min=main_raw_min, main_raw_mean=main_raw_mean,
        main_applied_min=main_app_min, main_applied_mean=main_app_mean,
        main_below_010_applied_s=(round(mask_time(t, below_app), 3)
                                  if above else None),
        main_below_010_applied_count=int(np.sum(below_app)),
        main_below_010_raw_s=(round(mask_time(t, below_raw), 3)
                              if above else None),
        main_below_010_raw_count=int(np.sum(below_raw)),
        main_below_010_applied_max_continuous_s=(round(max_cont(below_app, t), 3)
                                                 if above else None),
        main_stop_count=stop_count,
        main_stop_longest_s=round(stop_longest, 3),
        main_stop_total_s=round(stop_total, 3),
        main_stop_intervals=[dict(start=round(a, 3), end=round(b, 3),
                                  duration_s=round(b - a, 3),
                                  reasons=reason_counts(a, b))
                             for a, b in stop_runs],
        main_low_speed_events=low_events,
        start_segment=start_info, end_segment=end_info,
        qp_failures=qp,
        planner_p99_ms=metrics.get('planner_p99_ms',
                                   verification.get('planner_p95_ms')),
        planner_max_ms=metrics.get('planner_max_ms',
                                   verification.get('planner_max_ms')),
        deadline_misses_100ms=metrics.get('deadline_misses_100ms',
                                          verification.get('deadline_misses')),
        unmotivated_count=len(unmot), unmotivated_max_s=round(unmot_max, 3),
        max_cross_track_m=metrics.get('max_cross_track_m'),
        max_heading_error_deg=metrics.get('max_heading_error_deg'),
        max_abs_y_m=float(max(abs(r['y']) for r in rows)),
        path_length_ratio=metrics.get('path_length_ratio'),
        oncoming=oncoming_info,
        tf_laser_ratio=tf.get('laser_ratio'),
        tf_base_ratio=tf.get('base_ratio'),
        scan_hz=verification.get('scan_hz'),
        matched_cloud_scan=verification.get('matched_cloud_scan_timestamps'),
        matched_scan_confirmed=verification.get('matched_scan_confirmed_timestamps'),
        bag_required_ok=verification.get('bag_required_ok'),
        bag_missing_topics=';'.join(missing_topics),
        bag_size_mb=round(bag.get('size', 0) / 1e6, 2) if bag.get('size') else None,
        raw_dir=str(run_dir),
        failure_notes=';'.join(failure_notes))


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
    parser.add_argument('--input', action='append', required=True,
                        help='LABEL=directory containing runs/')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    all_rows = []
    for spec in args.input:
        label, path = spec.split('=', 1)
        base = Path(path).resolve()
        runs = base / 'runs'
        if not runs.is_dir():
            # allow passing the runs dir directly
            runs = base
            base = base.parent
        count = 0
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            if not run_dir.name.startswith('B_opposing_'):
                continue
            if not (run_dir / 'verification.json').is_file():
                continue
            row = analyze_run(run_dir, label)
            all_rows.append(row)
            count += 1
        print('ANALYZED', label, count, 'runs from', base)
    # Long-form CSV/JSON.
    (out / 'opposing_all_cases.json').write_text(
        json.dumps(all_rows, indent=2, ensure_ascii=False) + '\n')
    flat = []
    for r in all_rows:
        row = {}
        for k, v in r.items():
            if isinstance(v, (dict, list)):
                row[k] = json.dumps(v, ensure_ascii=False)
            else:
                row[k] = v
        flat.append(row)
    keys = []
    for row in flat:
        for k in row:
            if k not in keys:
                keys.append(k)
    with (out / 'opposing_all_cases.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(flat)
    # Per-version CSV.
    labels = []
    for r in all_rows:
        if r['version'] not in labels:
            labels.append(r['version'])
    for label in labels:
        rows = [r for r in all_rows if r['version'] == label]
        out_rows = [row for row in flat if row['version'] == label]
        with (out / ('opposing_%s_analysis.csv' % label)).open(
                'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(out_rows)
    # Comparison table old vs A (and B if present): pair by speed+seed/name.
    by_version = {label: {r['name']: r for r in all_rows
                          if r['version'] == label} for label in labels}
    names = sorted({r['name'] for r in all_rows})
    comp_fields = ['name', 'speed_label_mps', 'seed']
    for label in labels:
        comp_fields += ['%s_pass' % label, '%s_success' % label,
                        '%s_min_clearance' % label,
                        '%s_main_applied_min' % label,
                        '%s_main_below010_s' % label,
                        '%s_stops' % label,
                        '%s_max_stop_s' % label,
                        '%s_arrival' % label,
                        '%s_notes' % label]
    comp_rows = []
    for name in names:
        row = dict(name=name)
        sample = next((r for r in all_rows if r['name'] == name), {})
        row['speed_label_mps'] = sample.get('speed_label_mps')
        row['seed'] = sample.get('seed')
        for label in labels:
            r = by_version.get(label, {}).get(name)
            if r is None:
                continue
            row['%s_pass' % label] = r['pass_a']
            row['%s_success' % label] = r['success']
            row['%s_min_clearance' % label] = r['min_clearance_m']
            row['%s_main_applied_min' % label] = r['main_applied_min']
            row['%s_main_below010_s' % label] = r['main_below_010_applied_s']
            row['%s_stops' % label] = r['main_stop_count']
            row['%s_max_stop_s' % label] = r['main_stop_longest_s']
            row['%s_arrival' % label] = r['arrival_time_s']
            row['%s_notes' % label] = r['failure_notes']
        comp_rows.append(row)
    with (out / 'opposing_compare.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=comp_fields)
        writer.writeheader()
        writer.writerows(comp_rows)
    # Markdown summary.
    lines = ['# OPPOSING 分析汇总（前进途中 applied_v>=0.10 首末区间全包含）', '',
             '判据：主区间 = 首次 applied_v>=0.10 至到达前最后一次 >=0.10，中间等待/刹车/重新起步不得截掉；'
             '通过需主区间反馈始终 >=0.10（无 <0.10 点/时长，无 <0.01 停车）、到达无碰撞、真实最小净距>=0.10；'
             'raw 最小、起终点段、QP、卡死、净距、相遇与 TF/bag 单列。', '']
    for label in labels:
        rows = [r for r in all_rows if r['version'] == label]
        passed = sum(1 for r in rows if r['pass_a'])
        lines += ['## %s（%d 例，通过 %d，未通过 %d）' % (
            label, len(rows), passed, len(rows) - passed), '',
            '| case | 速度/seed | 通过 | 到达无碰撞 | 碰撞 | 最小净距 m | 到人净距 m | 到达 s | 主区间 raw min | 主区间 applied min | <0.10 applied 时长/点数 | <0.10 raw 时长/点数 | 停车次数 | 最长停车 s | 总停车 s | 起/终点段 applied min | QP | P99/max ms | >100ms | 卡死 s | 最大横偏 m | \|y\|max m | 路径比 | TF laser/base | bag | 失败/说明 |',
            '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
        for r in rows:
            on = r.get('oncoming') or {}
            lines.append('| %s | %s/%s | %s | %s | %s | %s | %s | %s | %s | %s | %s/%s | %s/%s | %d | %s | %s | %s/%s | %s | %s/%s | %s | %s | %s | %s | %s | %s/%s | %s | %s |' % (
                r['name'], fmt(r['speed_label_mps'], 1), r['seed'],
                fmt(r['pass_a']), fmt(r['arrival_no_collision']),
                r['collision_count'], fmt(r['min_clearance_m'], 4),
                fmt(r['min_clearance_to_oncoming_m'], 4),
                fmt(r['arrival_time_s'], 1),
                fmt(r['main_raw_min'], 4), fmt(r['main_applied_min'], 4),
                fmt(r['main_below_010_applied_s'], 2),
                r['main_below_010_applied_count'],
                fmt(r['main_below_010_raw_s'], 2),
                r['main_below_010_raw_count'],
                r['main_stop_count'], fmt(r['main_stop_longest_s'], 2),
                fmt(r['main_stop_total_s'], 2),
                fmt((r['start_segment'] or {}).get('applied_min'), 4),
                fmt((r['end_segment'] or {}).get('applied_min'), 4),
                r['qp_failures'], fmt(r['planner_p99_ms'], 1),
                fmt(r['planner_max_ms'], 1), r['deadline_misses_100ms'],
                fmt(r['unmotivated_max_s'], 2),
                fmt(r['max_cross_track_m'], 3),
                fmt(r['max_abs_y_m'], 3),
                fmt(r['path_length_ratio'], 3),
                fmt(r['tf_laser_ratio'], 4), fmt(r['tf_base_ratio'], 4),
                ('是' if r['bag_required_ok'] and not r['bag_missing_topics']
                 else '否'),
                r['failure_notes']))
        lines += ['', '### %s 逐例停车/低速原因与相遇' % label, '',
                  '| case | 低速/停车事件 | 对向真相遇 | 相遇时刻 s | 相遇车 pose/v | 行人 pose/v | 中心距 m | 净距 m | interaction_before_pass |',
                  '|---|---|---|---|---|---|---|---|---|']
        for r in rows:
            ev = []
            for e in r['main_low_speed_events']:
                rs = e['reasons']
                parts = []
                for k in ('motion_phase', 'avoidance_state', 'strategy',
                          'stop_reason', 'local_avoidance_reason'):
                    if rs.get(k):
                        parts.append('%s=%s' % (
                            k, ','.join('%s:%d' % (a, b) for a, b in
                                        rs[k].items())))
                ev.append('%.2f-%.2f s(applied min %.3f, raw min %.3f%s): %s' % (
                    e['start'], e['end'], e['applied_min'] or 0,
                    e['raw_min'] or 0,
                    ', 含<0.01停车' if e.get('stop') else '',
                    '; '.join(parts) or '无诊断记录'))
            cl = (r.get('oncoming') or {}).get('closest') or {}
            vp = cl.get('vehicle') or {}
            op = cl.get('oncoming') or {}
            lines.append('| %s | %s | %s | %s | (%s,%s,yaw%s) v=%s raw=%s | (%s,%s) vx=%s vy=%s spd=%s | %s | %s | %s |' % (
                r['name'], '<br>'.join(ev) if ev else '无',
                fmt((r.get('oncoming') or {}).get('true_opposing_encounter')),
                fmt(cl.get('time_s'), 2), fmt(vp.get('x'), 2),
                fmt(vp.get('y'), 2), fmt(vp.get('yaw'), 3),
                fmt(vp.get('applied_v'), 3), fmt(vp.get('raw_v'), 3),
                fmt(op.get('x'), 2), fmt(op.get('y'), 2),
                fmt(op.get('vx'), 3), fmt(op.get('vy'), 3),
                fmt(op.get('speed'), 3),
                fmt(cl.get('center_distance_m'), 3),
                fmt(cl.get('rectangle_circle_clearance_m'), 3),
                fmt((r.get('oncoming') or {}).get('interaction_before_pass'))))
        lines.append('')
    (out / 'opposing_analysis.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'rows', len(all_rows), 'versions', labels)


if __name__ == '__main__':
    main()
